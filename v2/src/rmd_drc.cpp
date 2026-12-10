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

/// Convert to the integer type, rounding to the nearest whole number, and
/// saturating at the type's limits. NaN becomes zero.
template<std::integral T>
T saturate(float p_value)
{
  constexpr auto lowest = static_cast<float>(std::numeric_limits<T>::min());
  // For 32-bit types this rounds up to 2^31 or 2^32, one past the largest
  // value, so the comparison below uses >=.
  constexpr auto highest = static_cast<float>(std::numeric_limits<T>::max());
  if (std::isnan(p_value)) {
    return 0;
  }
  if (p_value <= lowest) {
    return std::numeric_limits<T>::min();
  }
  if (p_value >= highest) {
    return std::numeric_limits<T>::max();
  }
  return static_cast<T>(std::round(p_value));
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
                 hal::ref<hal::steady_clock> p_clock,
                 hal::ref<hal::basic_lock> p_lock,
                 settings const& p_settings)
  : m_transceiver(p_transceiver)
  , m_clock(p_clock)
  , m_lock(p_lock)
  , m_reply_timeout(p_settings.reply_timeout)
  , m_gear_ratio(p_settings.gear_ratio)
  , m_id(base_id + p_settings.id)
  , m_subscription(p_interrupt->on_receive(
      *this,
      hal::can_receive_filter{ .id = m_id, .mask = 0x1FFF'FFFF }))
{
  if ((p_settings.id == 0) or (p_settings.id > highest_motor_id)) {
    throw hal::argument_out_of_domain(this);
  }
  // Also rejects NaN, which compares false to everything.
  if (not(p_settings.gear_ratio > 0.0f) or std::isinf(p_settings.gear_ratio)) {
    throw hal::argument_out_of_domain(this);
  }

  system_control(system::off);
  system_control(system::running);
}

void rmd_drc::velocity(hal::rpm p_speed)
{
  // The protocol counts 0.01 degrees per second at the motor shaft: one rpm
  // is 360 / 60 = 6 degrees per second, which is 600 steps.
  constexpr float steps_per_rpm = 600.0f;
  auto const speed = saturate<hal::i32>(
    p_speed.numerical_value_in(p_speed.unit) * m_gear_ratio * steps_per_rpm);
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

namespace {
/// Positions count 0.01 degrees: 36,000 steps per turn of the motor shaft.
constexpr float steps_per_revolution = 36'000.0f;
/// Speeds in whole degrees per second: 6 per rpm
constexpr float degrees_per_second_per_rpm = 6.0f;
constexpr auto revolutions_per_minute =
  mp_units::angular::revolution / mp_units::si::minute;
}  // namespace

void rmd_drc::position(hal::revolutions p_position, hal::rpm p_max_speed)
{
  auto const position =
    saturate<hal::i32>(p_position.numerical_value_in(p_position.unit) *
                       m_gear_ratio * steps_per_revolution);
  auto const max_speed = saturate<hal::u16>(
    std::abs(p_max_speed.numerical_value_in(p_max_speed.unit)) * m_gear_ratio *
    degrees_per_second_per_rpm);
  auto const position_bits = static_cast<hal::u32>(position);

  std::lock_guard const hold(*m_lock);
  send({
    hal::value(command::position_2),
    0x00,
    static_cast<hal::byte>(max_speed >> 0U),
    static_cast<hal::byte>(max_speed >> 8U),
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
  hal::revolutions p_target_position)
{
  m_drc->position(p_target_position, m_velocity);
}

hal::basic_servo::position_range_t
rmd_drc::velocity_servo::driver_position_range()
{
  // Positions are signed 32-bit steps at the motor shaft.
  auto const steps_per_output_turn = steps_per_revolution * m_drc->gear_ratio();
  constexpr auto lowest =
    static_cast<float>(std::numeric_limits<hal::i32>::min());
  constexpr auto highest =
    static_cast<float>(std::numeric_limits<hal::i32>::max());
  return {
    .min = (lowest / steps_per_output_turn) * mp_units::angular::revolution,
    .max = (highest / steps_per_output_turn) * mp_units::angular::revolution,
  };
}

hal::revolutions rmd_drc::velocity_servo::driver_position()
{
  m_drc->request(read::multi_turn_angle);
  auto const steps = static_cast<float>(m_drc->feedback().multi_turn_angle);
  return (steps / (steps_per_revolution * m_drc->gear_ratio())) *
         mp_units::angular::revolution;
}

bool rmd_drc::velocity_servo::driver_is_moving()
{
  m_drc->request(read::status_2);
  return m_drc->feedback().speed != 0;
}

void rmd_drc::velocity_servo::driver_configure(
  hal::velocity_servo::settings const& p_settings)
{
  auto const speed =
    std::abs(p_settings.velocity.numerical_value_in(revolutions_per_minute));
  auto const max =
    driver_velocity_range().max.numerical_value_in(revolutions_per_minute);
  // Also rejects NaN, which compares false to everything.
  if (not(speed <= max)) {
    throw hal::operation_not_supported(this);
  }
  m_velocity = p_settings.velocity;
}

hal::velocity_servo::status_t rmd_drc::velocity_servo::driver_status()
{
  m_drc->request(read::status_2);
  auto const degrees_per_second = static_cast<float>(m_drc->feedback().speed);
  return { .velocity = (degrees_per_second /
                        (degrees_per_second_per_rpm * m_drc->gear_ratio())) *
                       revolutions_per_minute };
}

hal::velocity_servo::range_t rmd_drc::velocity_servo::driver_velocity_range()
{
  // The speed limit of a position move is an unsigned 16-bit dps value at
  // the motor shaft.
  constexpr auto highest =
    static_cast<float>(std::numeric_limits<hal::u16>::max());
  return { .max =
             (highest / (degrees_per_second_per_rpm * m_drc->gear_ratio())) *
             revolutions_per_minute };
}

rmd_drc::motor::motor(hal::ref<rmd_drc> p_drc, hal::rpm p_max_speed)
  : m_drc(p_drc)
  , m_max_speed(p_max_speed)
{
  if (std::isnan(p_max_speed.numerical_value_in(p_max_speed.unit))) {
    throw hal::argument_out_of_domain(this);
  }
  if (p_max_speed.numerical_value_in(p_max_speed.unit) < 0.0f) {
    m_max_speed = -p_max_speed;
  }
}

void rmd_drc::motor::driver_power(hal::spercent16 p_power)
{
  // The most negative value is past -100%, and counts as -100%.
  constexpr auto full = hal::spercent16::full;
  auto const value = std::max(p_power.value(), static_cast<hal::i16>(-full));
  auto const fraction = static_cast<float>(value) / static_cast<float>(full);
  m_drc->velocity(fraction * m_max_speed);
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
  // At least one count, so a tiny gear ratio can't make a zero divisor.
  auto const counts = std::max(
    saturate<hal::u32>(steps_per_revolution * m_drc->gear_ratio()), 1U);
  return { .counts = counts, .revolutions = 1 };
}

rmd_drc::temperature_sensor::temperature_sensor(hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::kelvin rmd_drc::temperature_sensor::driver_read()
{
  m_drc->request(read::status_1);
  constexpr float kelvin_at_zero_celsius = 273.15f;
  auto const celsius = static_cast<float>(m_drc->feedback().temperature);
  return mp_units::delta<mp_units::si::kelvin>(celsius +
                                               kelvin_at_zero_celsius);
}

rmd_drc::angular_velocity_sensor::angular_velocity_sensor(
  hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
  , m_microdegrees_per_step(
      saturate<hal::i32>(1'000'000.0f / p_drc->gear_ratio()))
{
}

hal::microdegrees_per_second rmd_drc::angular_velocity_sensor::driver_read()
{
  m_drc->request(read::status_2);
  hal::i64 const degrees_per_second = m_drc->feedback().speed;
  return { degrees_per_second * m_microdegrees_per_step,
           hal::microdegrees_per_second::unit };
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
