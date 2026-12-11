// Copyright 2026 Khalil Estell and the libhal contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

module;

// std::lock_guard comes from <mutex>: libc++ built without threads, as on
// bare-metal targets, leaves it out of the std module. That build of <mutex>
// has no std::scoped_lock either, so this file uses std::lock_guard.
#include <mutex>

module hal.actuator;

import std;

import hal;
import hal.util;

import :rmd_drc;

namespace hal::actuator {
namespace {
/// CAN ID of motor 0. Motor N sends and receives on this plus N.
constexpr hal::u32 base_id = 0x140;
/// The highest motor ID. Motors use CAN IDs 0x141 to 0x160.
constexpr hal::u32 highest_motor_id = 32;

/// Command bytes that have no enum, since only this file sends them.
enum class command : hal::byte
{
  speed = 0xA2,
  position_2 = 0xA4,
};

/**
 * @brief A value at the output shaft in the protocol's steps at the motor
 * shaft: `p_value * gear_ratio() / Divisor`, rounded to the nearest step and
 * clamped to `T`
 *
 * @tparam T - the protocol field's type
 * @tparam Divisor - micro units per protocol step
 */
template<std::integral T, hal::i64 Divisor>
T to_motor_steps(hal::i64 p_value, rmd_drc const& p_drc)
{
  // Clamping to 2^47 first keeps the product in 64 bits, since the gear ratio
  // is under 2^16. Every field saturates well before 2^47 micro units.
  constexpr hal::i64 limit = 140'737'488'355'328;
  auto const product = std::clamp(p_value, -limit, limit) * p_drc.gear_ratio();
  auto const steps = hal::divide<hal::rounding::round, hal::i64>(
    { .num = product, .den = Divisor });
  return static_cast<T>(std::clamp<hal::i64>(
    steps, std::numeric_limits<T>::min(), std::numeric_limits<T>::max()));
}

/**
 * @brief Protocol steps at the motor shaft as micro units at the output
 * shaft: `p_steps * MicrosPerStep / gear_ratio()`, rounded as `Mode` says
 *
 * Saturates at the limits of `hal::i64`, which only a multi-turn angle can
 * reach.
 *
 * @tparam Mode - how to round
 * @tparam MicrosPerStep - micro units per protocol step
 */
template<hal::rounding Mode, hal::i64 MicrosPerStep>
hal::i64 to_output_units(hal::i64 p_steps, rmd_drc const& p_drc)
{
  constexpr hal::i64 limit =
    std::numeric_limits<hal::i64>::max() / MicrosPerStep;
  auto const micros = std::clamp(p_steps, -limit, limit) * MicrosPerStep;
  return hal::divide<Mode, hal::i64>(
    { .num = micros, .den = p_drc.gear_ratio() });
}

/// Little-endian 16-bit field starting at a payload index
constexpr hal::u16 u16_at(std::array<hal::byte, 8> const& p_payload,
                          std::size_t p_index)
{
  return static_cast<hal::u16>(hal::u32{ p_payload[p_index] } |
                               (hal::u32{ p_payload[p_index + 1] } << 8U));
}

/// The first byte the motor answers a command with. It echoes the command,
/// except that clearing the error flags answers like reading status 1.
constexpr hal::byte reply_to(hal::byte p_command)
{
  if (p_command == hal::value(rmd_drc::system::clear_error_flags)) {
    return hal::value(rmd_drc::read::status_1);
  }
  return p_command;
}
}  // namespace

rmd_drc::rmd_drc(hal::ref<hal::can_transceiver> p_transceiver,
                 hal::ref<hal::can_interrupt> p_interrupt,
                 hal::can_mask_filter& p_filter,
                 hal::ref<hal::steady_clock> p_clock,
                 hal::ref<hal::basic_lock> p_lock,
                 settings const& p_settings)
  : m_transceiver(p_transceiver)
  , m_clock(p_clock)
  , m_lock(p_lock)
  , m_reply_timeout(p_settings.reply_timeout)
  , m_id(base_id + p_settings.id)
  , m_gear_ratio(p_settings.gear_ratio)
  , m_subscription(p_interrupt->on_receive(
      *this,
      hal::can_receive_filter{ .id = m_id, .mask = 0x1FFF'FFFF }))
{
  if ((p_settings.id == 0) or (p_settings.id > highest_motor_id)) {
    throw hal::argument_out_of_domain(this);
  }
  if (p_settings.gear_ratio == 0) {
    throw hal::argument_out_of_domain(this);
  }
  // Motor IDs fit in 11 bits, so all 11 bits of the mask compare.
  constexpr hal::u16 every_bit = 0x7FF;
  p_filter.allow(
    hal::can_mask{ .id = static_cast<hal::u16>(m_id), .mask = every_bit });

  system_control(system::off);
  system_control(system::running);
}

void rmd_drc::velocity(hal::microdegrees_per_second p_speed)
{
  // The protocol counts 0.01 degrees per second at the motor shaft.
  constexpr hal::i64 microdegrees_per_step = 10'000;
  auto const speed = to_motor_steps<hal::i32, microdegrees_per_step>(
    p_speed.numerical_value_in(p_speed.unit), *this);
  auto const bits = static_cast<hal::u32>(speed);

  std::lock_guard const hold(*m_lock);
  send({
    hal::value(command::speed),
    0x00,
    0x00,
    0x00,
    static_cast<hal::byte>(bits >> 0U),
    static_cast<hal::byte>(bits >> 8U),
    static_cast<hal::byte>(bits >> 16U),
    static_cast<hal::byte>(bits >> 24U),
  });
}

void rmd_drc::position(hal::microdegrees p_position,
                       hal::microdegrees_per_second p_max_speed)
{
  // Positions count 0.01 degrees at the motor shaft.
  constexpr hal::i64 microdegrees_per_step = 10'000;
  // The speed limit counts whole degrees per second.
  constexpr hal::i64 microdegrees_per_second_per_step = 1'000'000;
  auto const position = to_motor_steps<hal::i32, microdegrees_per_step>(
    p_position.numerical_value_in(p_position.unit), *this);
  // In 64 bits the input clamp keeps this far from the limits, so the
  // absolute value can't overflow.
  auto const max_speed =
    to_motor_steps<hal::i64, microdegrees_per_second_per_step>(
      p_max_speed.numerical_value_in(p_max_speed.unit), *this);
  auto const max_speed_bits = static_cast<hal::u16>(std::min<hal::i64>(
    std::abs(max_speed), std::numeric_limits<hal::u16>::max()));
  auto const position_bits = static_cast<hal::u32>(position);

  std::lock_guard const hold(*m_lock);
  send({
    hal::value(command::position_2),
    0x00,
    static_cast<hal::byte>(max_speed_bits >> 0U),
    static_cast<hal::byte>(max_speed_bits >> 8U),
    static_cast<hal::byte>(position_bits >> 0U),
    static_cast<hal::byte>(position_bits >> 8U),
    static_cast<hal::byte>(position_bits >> 16U),
    static_cast<hal::byte>(position_bits >> 24U),
  });
}

void rmd_drc::request(read p_read)
{
  std::lock_guard const hold(*m_lock);
  send({ hal::value(p_read), 0, 0, 0, 0, 0, 0, 0 });
  wait_for_reply();
}

void rmd_drc::system_control(system p_command)
{
  std::lock_guard const hold(*m_lock);
  send({ hal::value(p_command), 0, 0, 0, 0, 0, 0, 0 });
  wait_for_reply();
}

rmd_drc::feedback_t rmd_drc::feedback() const
{
  while (true) {
    hal::u32 const before = m_sequence;
    std::atomic_signal_fence(std::memory_order_seq_cst);
    feedback_t const copy = m_feedback;
    std::atomic_signal_fence(std::memory_order_seq_cst);
    if (((before & 1U) == 0) and (before == m_sequence)) {
      return copy;
    }
  }
}

void rmd_drc::send(std::array<hal::byte, 8> const& p_payload)
{
  wait_for_reply();

  // Mark the command in flight before sending it, so a reply that arrives
  // right away is recognized.
  m_deadline = hal::future_deadline(*m_clock, m_reply_timeout);
  m_awaited_reply = reply_to(p_payload[0]);
  try {
    m_transceiver->send(hal::can_message{
      .id = m_id,
      .length = 8,
      .payload = p_payload,
    });
  } catch (...) {
    m_awaited_reply = 0;
    throw;
  }
}

void rmd_drc::wait_for_reply()
{
  if (m_awaited_reply == 0) {
    return;
  }

  // The receive interrupt stays armed for the driver's whole lifetime, and
  // notify() does nothing once this scope ends, so there is nothing to
  // disarm.
  hal::notifier::scope operation(m_notifier, hal::notifier::no_disarm{});
  auto const frequency = static_cast<hal::u64>(
    m_clock->frequency().numerical_value_in(mp_units::si::hertz));
  constexpr hal::u64 nanoseconds_per_second = 1'000'000'000;

  while (m_awaited_reply != 0) {
    auto const now = m_clock->uptime();
    if (now >= m_deadline) {
      m_awaited_reply = 0;
      throw hal::timed_out(this);
    }
    // Sleep for the rest of the time, rounded up. Waking for any other
    // reason just goes around the loop again.
    auto const ticks = m_deadline - now;
    auto const nanoseconds =
      ((ticks / frequency) * nanoseconds_per_second) +
      ((((ticks % frequency) * nanoseconds_per_second) + frequency - 1) /
       frequency);
    (void)operation.block_for(hal::time_duration(nanoseconds));
  }
}

rmd_drc::velocity_servo::velocity_servo(
  hal::ref<rmd_drc> p_drc,
  hal::velocity_servo::settings const& p_settings)
  : m_drc(p_drc)
  , m_velocity(p_settings.velocity)
{
  driver_configure(p_settings);
}

void rmd_drc::velocity_servo::driver_enable(bool p_state)
{
  m_drc->system_control(p_state ? system::running : system::off);
}

void rmd_drc::velocity_servo::driver_position(
  hal::microdegrees p_target_position)
{
  m_drc->position(p_target_position, m_velocity);
}

hal::basic_servo::position_range_t
rmd_drc::velocity_servo::driver_position_range()
{
  // Positions are signed 32-bit, 0.01 degree steps at the motor shaft.
  // Rounding toward the middle keeps both ends inside the protocol's range.
  constexpr hal::i64 microdegrees_per_step = 10'000;
  return {
    .min = { to_output_units<hal::rounding::ceil, microdegrees_per_step>(
               std::numeric_limits<hal::i32>::min(), *m_drc),
             hal::microdegrees::unit },
    .max = { to_output_units<hal::rounding::floor, microdegrees_per_step>(
               std::numeric_limits<hal::i32>::max(), *m_drc),
             hal::microdegrees::unit },
  };
}

hal::microdegrees rmd_drc::velocity_servo::driver_position()
{
  constexpr hal::i64 microdegrees_per_step = 10'000;
  m_drc->request(read::multi_turn_angle);
  return { to_output_units<hal::rounding::round, microdegrees_per_step>(
             m_drc->feedback().multi_turn_angle, *m_drc),
           hal::microdegrees::unit };
}

bool rmd_drc::velocity_servo::driver_is_moving()
{
  m_drc->request(read::status_2);
  return m_drc->feedback().speed != 0;
}

void rmd_drc::velocity_servo::driver_configure(
  hal::velocity_servo::settings const& p_settings)
{
  auto const velocity = p_settings.velocity;
  auto const max = driver_velocity_range().max;
  if ((velocity > max) or (velocity < -max)) {
    throw hal::operation_not_supported(this);
  }
  m_velocity = velocity;
}

hal::velocity_servo::status_t rmd_drc::velocity_servo::driver_status()
{
  // The motor reports whole degrees per second at the motor shaft.
  constexpr hal::i64 microdegrees_per_second_per_step = 1'000'000;
  m_drc->request(read::status_2);
  return { .velocity = { to_output_units<hal::rounding::round,
                                         microdegrees_per_second_per_step>(
                           m_drc->feedback().speed, *m_drc),
                         hal::microdegrees_per_second::unit } };
}

hal::velocity_servo::range_t rmd_drc::velocity_servo::driver_velocity_range()
{
  // The speed limit of a position move is an unsigned 16-bit dps value at
  // the motor shaft. Rounding down keeps it inside that limit.
  constexpr hal::i64 microdegrees_per_second_per_step = 1'000'000;
  return { .max = { to_output_units<hal::rounding::floor,
                                    microdegrees_per_second_per_step>(
                      std::numeric_limits<hal::u16>::max(), *m_drc),
                    hal::microdegrees_per_second::unit } };
}

namespace {
/// Speeds past 2^47 micro units saturate every speed command, and the clamp
/// keeps `max speed * power` in 64 bits.
hal::i64 speed_magnitude(hal::microdegrees_per_second p_speed)
{
  constexpr hal::i64 limit = 140'737'488'355'328;
  auto const value = p_speed.numerical_value_in(p_speed.unit);
  return (value < 0) ? std::min(limit, -std::max(value, -limit))
                     : std::min(limit, value);
}
}  // namespace

rmd_drc::motor::motor(hal::ref<rmd_drc> p_drc,
                      hal::microdegrees_per_second p_max_speed)
  : m_drc(p_drc)
  , m_max_speed(speed_magnitude(p_max_speed))
{
}

void rmd_drc::motor::driver_power(hal::spercent16 p_power)
{
  auto const speed = hal::divide<hal::rounding::round, hal::i64>(
    { .num = m_max_speed * p_power.value(), .den = hal::spercent16::full });
  m_drc->velocity({ speed, hal::microdegrees_per_second::unit });
}

rmd_drc::rotation_sensor::rotation_sensor(hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::i64 rmd_drc::rotation_sensor::driver_read()
{
  m_drc->request(read::multi_turn_angle);
  return m_drc->feedback().multi_turn_angle;
}

hal::rotation_scale rmd_drc::rotation_sensor::driver_scale()
{
  // 36,000 steps of 0.01 degrees per turn of the motor shaft. The gear ratio
  // is at least 1 and under 2^16, so this fits in 32 bits.
  constexpr hal::u32 steps_per_revolution = 36'000;
  return { .counts = steps_per_revolution * m_drc->gear_ratio(),
           .revolutions = 1 };
}

rmd_drc::temperature_sensor::temperature_sensor(hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::nanokelvin rmd_drc::temperature_sensor::driver_read()
{
  m_drc->request(read::status_1);
  constexpr hal::i64 nanokelvin_per_celsius = 1'000'000'000;
  constexpr hal::i64 nanokelvin_at_zero_celsius = 273'150'000'000;
  hal::i64 const celsius = m_drc->feedback().temperature;
  return mp_units::delta<mp_units::si::nano<mp_units::si::kelvin>>(
    (celsius * nanokelvin_per_celsius) + nanokelvin_at_zero_celsius);
}

rmd_drc::angular_velocity_sensor::angular_velocity_sensor(
  hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::microdegrees_per_second rmd_drc::angular_velocity_sensor::driver_read()
{
  // The motor reports whole degrees per second at the motor shaft.
  constexpr hal::i64 microdegrees_per_second_per_step = 1'000'000;
  m_drc->request(read::status_2);
  return {
    to_output_units<hal::rounding::round, microdegrees_per_second_per_step>(
      m_drc->feedback().speed, *m_drc),
    hal::microdegrees_per_second::unit
  };
}

rmd_drc::current_sensor::current_sensor(hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::microamperes rmd_drc::current_sensor::driver_read()
{
  m_drc->request(read::status_2);
  // -2,048 to 2,048 is -33 A to 33 A: one step is 33,000,000 / 2,048 µA,
  // which is 515,625 / 32. Dividing by 32 is a shift, not a library call.
  constexpr hal::i64 numerator = 515'625;
  constexpr hal::i64 denominator = 32;
  hal::i64 const scaled = m_drc->feedback().torque_current * numerator;
  // Round half away from zero
  auto const half = (scaled < 0) ? -(denominator / 2) : (denominator / 2);
  return { (scaled + half) / denominator, hal::microamperes::unit };
}

rmd_drc::volt_sensor::volt_sensor(hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::microvolts rmd_drc::volt_sensor::driver_read()
{
  m_drc->request(read::status_1);
  constexpr hal::i64 microvolts_per_step = 100'000;
  return { m_drc->feedback().volts * microvolts_per_step,
           hal::microvolts::unit };
}

void rmd_drc::callback(hal::can_message const& p_message) noexcept
{
  if (p_message.extended or p_message.remote_request or
      (p_message.length != 8) or (p_message.id != m_id)) {
    return;
  }

  auto const& data = p_message.payload;
  auto const reply = data[0];

  m_sequence = m_sequence + 1;
  std::atomic_signal_fence(std::memory_order_seq_cst);
  switch (reply) {
    case hal::value(read::status_1): {
      m_feedback.temperature = static_cast<hal::i8>(data[1]);
      m_feedback.volts = u16_at(data, 3);
      m_feedback.error_state = data[7];
      break;
    }
    case hal::value(read::multi_turn_angle): {
      // A signed 56-bit value in bytes 1 to 7. Flipping its sign bit, then
      // subtracting that bit's weight, extends the sign to 64 bits.
      constexpr hal::u64 sign_bit = hal::u64{ 1 } << 55U;
      hal::u64 raw = 0;
      for (std::size_t i = 7; i >= 1; i--) {
        raw = (raw << 8U) | data[i];
      }
      m_feedback.multi_turn_angle =
        static_cast<hal::i64>(raw ^ sign_bit) - static_cast<hal::i64>(sign_bit);
      break;
    }
    case hal::value(read::status_2):
    case hal::value(command::speed):
    case hal::value(command::position_2): {
      m_feedback.temperature = static_cast<hal::i8>(data[1]);
      m_feedback.torque_current = static_cast<hal::i16>(u16_at(data, 2));
      m_feedback.speed = static_cast<hal::i16>(u16_at(data, 4));
      m_feedback.encoder = u16_at(data, 6);
      break;
    }
    default: {
      // The system commands echo themselves without data.
      break;
    }
  }
  m_feedback.replies = m_feedback.replies + 1;
  std::atomic_signal_fence(std::memory_order_seq_cst);
  m_sequence = m_sequence + 1;

  if (reply == m_awaited_reply) {
    m_awaited_reply = 0;
    m_notifier.notify();
  }
}
}  // namespace hal::actuator
