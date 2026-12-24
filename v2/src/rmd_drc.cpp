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

namespace hal::actuator::inline v2 {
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

// Units of the protocol's steps
constexpr auto degree = mp_units::angular::degree;
constexpr auto centidegree = mp_units::si::centi<degree>;
constexpr auto second = mp_units::si::second;

// The protocol's steps at the motor shaft
/// Positions and multi-turn angles count 0.01 degrees
constexpr hal::microdegrees angle_step = 1 * centidegree;
/// Speed commands count 0.01 degrees per second
constexpr hal::microdegrees_per_second speed_command_step =
  1 * centidegree / second;
/// Reported speeds and the speed limit of a position move count whole
/// degrees per second
constexpr hal::microdegrees_per_second speed_step = 1 * degree / second;

/**
 * @brief A value at the output shaft in the protocol's steps at the motor
 * shaft: `p_value * gear_ratio() / Step`, rounded to the nearest step and
 * clamped to `T`
 *
 * @tparam T - the protocol field's type
 * @tparam Step - one protocol step, in the same micro unit as `p_value`
 */
template<std::integral T, auto Step>
T to_motor_steps(hal::i64 p_value, rmd_drc const& p_drc)
{
  constexpr hal::i64 divisor = Step.numerical_value_in(Step.unit);
  // Clamping to 2^47 first keeps the product in 64 bits, since the gear ratio
  // is under 2^16. Every field saturates well before 2^47 micro units.
  constexpr auto limit = static_cast<hal::i64>(hal::u64{ 1 } << 47U);
  auto const product = std::clamp(p_value, -limit, limit) * p_drc.gear_ratio();
  auto const steps = hal::divide<hal::rounding::round, divisor>(product);
  return static_cast<T>(std::clamp<hal::i64>(
    steps, std::numeric_limits<T>::min(), std::numeric_limits<T>::max()));
}

/// A value the motor reports and the gear ratio to scale it by
struct motor_value
{
  /// The value in protocol steps at the motor shaft
  hal::i64 steps;
  /// Turns of the motor shaft per turn of the output shaft
  hal::u16 gear_ratio;
};

/**
 * @brief Protocol steps at the motor shaft as micro units at the output
 * shaft: `steps * Step / gear_ratio`, rounded as `Mode` says
 *
 * Saturates at the limits of `hal::i64`, which only a multi-turn angle can
 * reach.
 *
 * @tparam Mode - how to round
 * @tparam Step - one protocol step, in the micro unit to return
 */
template<hal::rounding Mode, auto Step>
hal::i64 to_output_units(motor_value p_value)
{
  constexpr hal::i64 micros_per_step = Step.numerical_value_in(Step.unit);
  constexpr hal::i64 limit =
    std::numeric_limits<hal::i64>::max() / micros_per_step;
  auto const micros =
    std::clamp(p_value.steps, -limit, limit) * micros_per_step;
  return hal::divide<Mode, hal::i64>(
    { .num = micros, .den = p_value.gear_ratio });
}

/// Little-endian 16-bit field starting at an index of a reply's bytes
constexpr hal::u16 u16_at(rmd_drc::feedback_t::reply_bytes const& p_bytes,
                          std::size_t p_index)
{
  return static_cast<hal::u16>(hal::u32{ p_bytes[p_index] } |
                               (hal::u32{ p_bytes[p_index + 1] } << 8U));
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
  , m_feedback{ .gear_ratio = p_settings.gear_ratio }
  , m_reply_timeout(p_settings.reply_timeout)
  , m_id(base_id + p_settings.id)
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
  auto const speed = to_motor_steps<hal::i32, speed_command_step>(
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
  auto const position = to_motor_steps<hal::i32, angle_step>(
    p_position.numerical_value_in(p_position.unit), *this);
  // In 64 bits the input clamp keeps this far from the limits, so the
  // absolute value can't overflow.
  auto const max_speed = to_motor_steps<hal::i64, speed_step>(
    p_max_speed.numerical_value_in(p_max_speed.unit), *this);
  auto const max_speed_magnitude = std::abs(max_speed);
  constexpr hal::i64 max_speed_limit = std::numeric_limits<hal::u16>::max();
  auto const max_speed_bits =
    static_cast<hal::u16>(std::min(max_speed_magnitude, max_speed_limit));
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
  // The callback can run on another core. If the caller has just seen a reply
  // arrive, this makes sure that its data is seen too.
  std::atomic_thread_fence(std::memory_order_acquire);
  while (true) {
    hal::u32 const before = m_sequence;
    std::atomic_thread_fence(std::memory_order_seq_cst);
    feedback_t const copy = m_feedback;
    std::atomic_thread_fence(std::memory_order_seq_cst);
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
  constexpr auto nanoseconds_per_second = static_cast<hal::u64>(
    std::chrono::nanoseconds(std::chrono::seconds(1)).count());

  while (m_awaited_reply != 0) {
    auto const now = m_clock->uptime();
    if (now >= m_deadline) {
      m_awaited_reply = 0;
      throw hal::timed_out(this);
    }
    // Sleep for the rest of the time, rounded up to a whole nanosecond.
    // Waking for any other reason just goes around the loop again.
    auto const ticks = m_deadline - now;
    auto const whole_seconds = ticks / frequency;
    auto const leftover_ticks = ticks % frequency;
    // Adding frequency - 1 before dividing rounds up.
    auto const leftover_nanoseconds =
      ((leftover_ticks * nanoseconds_per_second) + (frequency - 1)) / frequency;
    auto const nanoseconds =
      (whole_seconds * nanoseconds_per_second) + leftover_nanoseconds;
    std::ignore = operation.block_for(hal::time_duration(nanoseconds));
  }
}

rmd_drc::velocity_servo::velocity_servo(
  hal::ref<rmd_drc> p_drc,
  hal::velocity_servo::settings const& p_settings)
  : m_drc(p_drc)
  , m_velocity(p_settings.velocity)
{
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
  return {
    .min = { to_output_units<hal::rounding::ceil, angle_step>(
               { .steps = std::numeric_limits<hal::i32>::min(),
                 .gear_ratio = m_drc->gear_ratio() }),
             hal::microdegrees::unit },
    .max = { to_output_units<hal::rounding::floor, angle_step>(
               { .steps = std::numeric_limits<hal::i32>::max(),
                 .gear_ratio = m_drc->gear_ratio() }),
             hal::microdegrees::unit },
  };
}

hal::microdegrees rmd_drc::velocity_servo::driver_position()
{
  m_drc->request(read::multi_turn_angle);
  return m_drc->feedback().multi_turn_angle();
}

bool rmd_drc::velocity_servo::driver_is_moving()
{
  m_drc->request(read::status_2);
  return m_drc->feedback().raw_speed() != 0;
}

void rmd_drc::velocity_servo::driver_configure(
  hal::velocity_servo::settings const& p_settings)
{
  // A speed above the range saturates when the position command is built.
  m_velocity = p_settings.velocity;
}

hal::velocity_servo::status_t rmd_drc::velocity_servo::driver_status()
{
  m_drc->request(read::status_2);
  return { .velocity = m_drc->feedback().speed() };
}

hal::velocity_servo::range_t rmd_drc::velocity_servo::driver_velocity_range()
{
  // The speed limit of a position move is an unsigned 16-bit dps value at
  // the motor shaft. Rounding down keeps it inside that limit.
  return { .max = { to_output_units<hal::rounding::floor, speed_step>(
                      { .steps = std::numeric_limits<hal::u16>::max(),
                        .gear_ratio = m_drc->gear_ratio() }),
                    hal::microdegrees_per_second::unit } };
}

namespace {
/// Speeds past 2^47 micro units saturate every speed command, and the clamp
/// keeps `max speed * power` in 64 bits.
hal::i64 speed_magnitude(hal::microdegrees_per_second p_speed)
{
  constexpr auto limit = static_cast<hal::i64>(hal::u64{ 1 } << 47U);
  auto const value = p_speed.numerical_value_in(p_speed.unit);
  // Clamping first keeps the absolute value from overflowing.
  auto const clamped = std::clamp(value, -limit, limit);
  return std::abs(clamped);
}

/// A velocity_motor's top speed: `p_max_velocity`'s magnitude, capped at the
/// fastest speed command. Commands are signed 32-bit, 0.01 dps steps at the
/// motor shaft, and rounding down keeps the cap inside them.
hal::microdegrees_per_second top_velocity(
  hal::microdegrees_per_second p_max_velocity,
  hal::u16 p_gear_ratio)
{
  auto const command_limit =
    to_output_units<hal::rounding::floor, speed_command_step>(
      { .steps = std::numeric_limits<hal::i32>::max(),
        .gear_ratio = p_gear_ratio });
  return { std::min(speed_magnitude(p_max_velocity), command_limit),
           hal::microdegrees_per_second::unit };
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
  auto const speed = hal::divide<hal::rounding::round, hal::spercent16::full>(
    m_max_speed * p_power.value());
  m_drc->velocity({ speed, hal::microdegrees_per_second::unit });
}

rmd_drc::velocity_motor::velocity_motor(
  hal::ref<rmd_drc> p_drc,
  hal::microdegrees_per_second p_max_velocity)
  : m_drc(p_drc)
  , m_max_velocity(top_velocity(p_max_velocity, p_drc->gear_ratio()))
{
}

void rmd_drc::velocity_motor::driver_enable(bool p_state)
{
  m_drc->system_control(p_state ? system::running : system::off);
}

void rmd_drc::velocity_motor::driver_velocity(
  hal::microdegrees_per_second p_velocity)
{
  m_drc->velocity(std::clamp(p_velocity, -m_max_velocity, m_max_velocity));
}

hal::velocity_motor::status_t rmd_drc::velocity_motor::driver_status()
{
  m_drc->request(read::status_2);
  return { .velocity = m_drc->feedback().speed() };
}

hal::velocity_motor::range_t rmd_drc::velocity_motor::driver_velocity_range()
{
  return { .max = m_max_velocity };
}

hal::i64 rmd_drc::feedback_t::raw_multi_turn_angle() const
{
  // A signed 56-bit value in all 7 bytes, least significant first. Placing
  // it in the top 56 bits, then shifting right by 8, copies its sign bit
  // into the top byte.
  hal::u64 raw = 0;
  for (auto const byte : multi_turn_angle_reply | std::views::reverse) {
    raw = (raw << 8U) | byte;
  }
  auto const top = static_cast<hal::i64>(raw << 8U);
  // C++20 defines a right shift of a negative value as arithmetic, which is
  // the sign extension wanted here.
  // NOLINTNEXTLINE(bugprone-signed-bitwise)
  return top >> 8U;
}

hal::microdegrees rmd_drc::feedback_t::multi_turn_angle() const
{
  return { to_output_units<hal::rounding::round, angle_step>(
             { .steps = raw_multi_turn_angle(), .gear_ratio = gear_ratio }),
           hal::microdegrees::unit };
}

hal::i16 rmd_drc::feedback_t::raw_speed() const
{
  return static_cast<hal::i16>(u16_at(status_2_reply, 3));
}

hal::microdegrees_per_second rmd_drc::feedback_t::speed() const
{
  return { to_output_units<hal::rounding::round, speed_step>(
             { .steps = raw_speed(), .gear_ratio = gear_ratio }),
           hal::microdegrees_per_second::unit };
}

hal::i16 rmd_drc::feedback_t::raw_torque_current() const
{
  return static_cast<hal::i16>(u16_at(status_2_reply, 1));
}

hal::microamperes rmd_drc::feedback_t::torque_current() const
{
  // -2,048 to 2,048 is -33 A to 33 A.
  constexpr hal::i64 full_scale_steps = 2'048;
  constexpr hal::microamperes full_scale = 33 * mp_units::si::ampere;
  constexpr auto full_scale_microamperes =
    full_scale.numerical_value_in(full_scale.unit);
  return { hal::divide<hal::rounding::round, full_scale_steps>(
             raw_torque_current() * full_scale_microamperes),
           hal::microamperes::unit };
}

hal::u16 rmd_drc::feedback_t::raw_voltage() const
{
  return u16_at(status_1_reply, 2);
}

hal::microvolts rmd_drc::feedback_t::voltage() const
{
  // The voltage counts 0.1 V.
  constexpr auto decivolt = mp_units::si::deci<mp_units::si::volt>;
  constexpr hal::microvolts step = 1 * decivolt;
  return raw_voltage() * step;
}

hal::i8 rmd_drc::feedback_t::raw_temperature() const
{
  // Both status replies start with the temperature.
  auto const& latest = (latest_status == 1) ? status_1_reply : status_2_reply;
  return static_cast<hal::i8>(latest[0]);
}

hal::nanokelvin rmd_drc::feedback_t::temperature() const
{
  // Worked out at compile time, so reading costs one multiply and one add.
  using namespace mp_units::si::unit_symbols;
  constexpr hal::nanokelvin one_degree = mp_units::delta<deg_C>(1);
  return hal::zero_celsius + (raw_temperature() * one_degree);
}

hal::u16 rmd_drc::feedback_t::encoder() const
{
  return u16_at(status_2_reply, 5);
}

hal::u8 rmd_drc::feedback_t::error_state() const
{
  return status_1_reply[6];
}

bool rmd_drc::feedback_t::low_voltage() const
{
  return (error_state() & 0b0000'0001U) != 0;
}

bool rmd_drc::feedback_t::over_temperature() const
{
  return (error_state() & 0b0000'1000U) != 0;
}

rmd_drc::rotation_sensor::rotation_sensor(hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::i64 rmd_drc::rotation_sensor::driver_read()
{
  m_drc->request(read::multi_turn_angle);
  return m_drc->feedback().raw_multi_turn_angle();
}

hal::rotation_scale rmd_drc::rotation_sensor::driver_scale()
{
  // A turn of the motor shaft is 36,000 angle steps. The gear ratio is at
  // least 1 and under 2^16, so the product fits in 32 bits.
  constexpr hal::microdegrees turn = 1 * mp_units::angular::revolution;
  constexpr auto steps_per_revolution =
    static_cast<hal::u32>(turn.numerical_value_in(turn.unit) /
                          angle_step.numerical_value_in(angle_step.unit));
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
  return m_drc->feedback().temperature();
}

rmd_drc::angular_velocity_sensor::angular_velocity_sensor(
  hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::microdegrees_per_second rmd_drc::angular_velocity_sensor::driver_read()
{
  m_drc->request(read::status_2);
  return m_drc->feedback().speed();
}

rmd_drc::current_sensor::current_sensor(hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::microamperes rmd_drc::current_sensor::driver_read()
{
  m_drc->request(read::status_2);
  return m_drc->feedback().torque_current();
}

rmd_drc::volt_sensor::volt_sensor(hal::ref<rmd_drc> p_drc)
  : m_drc(p_drc)
{
}

hal::microvolts rmd_drc::volt_sensor::driver_read()
{
  m_drc->request(read::status_1);
  return m_drc->feedback().voltage();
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
  std::atomic_thread_fence(std::memory_order_seq_cst);
  // Only copy here. feedback_t decodes the fields when they're read.
  auto const copy_to = [&data](feedback_t::reply_bytes& p_bytes) {
    std::ranges::copy(std::span(data).subspan<1>(), p_bytes.begin());
  };
  switch (reply) {
    case hal::value(read::multi_turn_angle): {
      copy_to(m_feedback.multi_turn_angle_reply);
      break;
    }
    case hal::value(read::status_1): {
      copy_to(m_feedback.status_1_reply);
      m_feedback.latest_status = 1;
      break;
    }
    case hal::value(read::status_2):
    case hal::value(command::speed):
    case hal::value(command::position_2): {
      copy_to(m_feedback.status_2_reply);
      m_feedback.latest_status = 2;
      break;
    }
    default: {
      // The system commands echo themselves without data.
      break;
    }
  }
  m_feedback.replies = m_feedback.replies + 1;
  std::atomic_thread_fence(std::memory_order_seq_cst);
  m_sequence = m_sequence + 1;

  if (reply == m_awaited_reply) {
    m_awaited_reply = 0;
    m_notifier.notify();
  }
}
}  // namespace hal::actuator::inline v2
