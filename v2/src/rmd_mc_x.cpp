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

import :rmd_mc_x;

namespace hal::actuator::inline v2 {
namespace {
/// Motor N receives commands on this ID plus N
constexpr hal::u32 command_base_id = 0x140;
/// Motor N replies from this ID plus N
constexpr hal::u32 reply_base_id = 0x240;
/// The highest motor ID
constexpr hal::u32 highest_motor_id = 32;

/// Command bytes that have no enum, since only this file sends them.
enum class command : hal::byte
{
  speed = 0xA2,
  absolute_position = 0xA4,
};

// Units of the protocol's steps
constexpr auto degree = mp_units::angular::degree;
constexpr auto centidegree = mp_units::si::centi<degree>;
constexpr auto second = mp_units::si::second;

// The protocol's steps
/// Positions and multi-turn angles count 0.01 degrees
constexpr hal::microdegrees angle_step = 1 * centidegree;
/// Speed commands count 0.01 degrees per second
constexpr hal::microdegrees_per_second speed_command_step =
  1 * centidegree / second;
/// Reported speeds and the speed limit of a position move count whole
/// degrees per second
constexpr hal::microdegrees_per_second speed_step = 1 * degree / second;

/**
 * @brief A value in the protocol's steps: `p_value / Step`, rounded to the
 * nearest step and clamped to `T`
 *
 * @tparam T - the protocol field's type
 * @tparam Step - one protocol step, in the same micro unit as `p_value`
 */
template<std::integral T, auto Step>
T to_steps(hal::i64 p_value)
{
  constexpr hal::i64 divisor = Step.numerical_value_in(Step.unit);
  auto const steps = hal::divide<hal::rounding::round, divisor>(p_value);
  return static_cast<T>(std::clamp<hal::i64>(
    steps, std::numeric_limits<T>::min(), std::numeric_limits<T>::max()));
}

/// Little-endian 16-bit field starting at an index of a reply's bytes
constexpr hal::u16 u16_at(rmd_mc_x::feedback_t::reply_bytes const& p_bytes,
                          std::size_t p_index)
{
  return static_cast<hal::u16>(hal::u32{ p_bytes[p_index] } |
                               (hal::u32{ p_bytes[p_index + 1] } << 8U));
}
}  // namespace

rmd_mc_x::rmd_mc_x(hal::ref<hal::can_transceiver> p_transceiver,
                   hal::ref<hal::can_interrupt> p_interrupt,
                   hal::can_mask_filter& p_filter,
                   hal::ref<hal::steady_clock> p_clock,
                   hal::ref<hal::basic_lock> p_lock,
                   settings const& p_settings)
  : m_transceiver(p_transceiver)
  , m_clock(p_clock)
  , m_lock(p_lock)
  , m_reply_timeout(p_settings.reply_timeout)
  , m_command_id(command_base_id + p_settings.id)
  , m_subscription(p_interrupt->on_receive(
      *this,
      hal::can_receive_filter{ .id = reply_id(), .mask = 0x1FFF'FFFF }))
{
  if ((p_settings.id == 0) or (p_settings.id > highest_motor_id)) {
    throw hal::argument_out_of_domain(this);
  }
  // Reply IDs fit in 11 bits, so all 11 bits of the mask compare.
  constexpr hal::u16 every_bit = 0x7FF;
  p_filter.allow(hal::can_mask{ .id = static_cast<hal::u16>(reply_id()),
                                .mask = every_bit });

  request(read::status_1);
}

void rmd_mc_x::velocity(hal::microdegrees_per_second p_speed)
{
  auto const speed = to_steps<hal::i32, speed_command_step>(
    p_speed.numerical_value_in(p_speed.unit));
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

void rmd_mc_x::position(hal::microdegrees p_position,
                        hal::microdegrees_per_second p_max_speed)
{
  auto const position = to_steps<hal::i32, angle_step>(
    p_position.numerical_value_in(p_position.unit));
  // The speed limit is unsigned, so the sign is dropped. Clamping to i32
  // first keeps the absolute value from overflowing.
  auto const max_speed = to_steps<hal::i32, speed_step>(
    p_max_speed.numerical_value_in(p_max_speed.unit));
  auto const max_speed_magnitude = std::abs(hal::i64{ max_speed });
  constexpr hal::i64 max_speed_limit = std::numeric_limits<hal::u16>::max();
  auto const max_speed_bits =
    static_cast<hal::u16>(std::min(max_speed_magnitude, max_speed_limit));
  auto const position_bits = static_cast<hal::u32>(position);

  std::lock_guard const hold(*m_lock);
  send({
    hal::value(command::absolute_position),
    0x00,
    static_cast<hal::byte>(max_speed_bits >> 0U),
    static_cast<hal::byte>(max_speed_bits >> 8U),
    static_cast<hal::byte>(position_bits >> 0U),
    static_cast<hal::byte>(position_bits >> 8U),
    static_cast<hal::byte>(position_bits >> 16U),
    static_cast<hal::byte>(position_bits >> 24U),
  });
}

void rmd_mc_x::request(read p_read)
{
  std::lock_guard const hold(*m_lock);
  send({ hal::value(p_read), 0, 0, 0, 0, 0, 0, 0 });
  wait_for_reply();
}

void rmd_mc_x::system_control(system p_command)
{
  std::lock_guard const hold(*m_lock);
  send({ hal::value(p_command), 0, 0, 0, 0, 0, 0, 0 });
  wait_for_reply();
}

rmd_mc_x::feedback_t rmd_mc_x::feedback() const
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

rmd_mc_x::velocity_servo::velocity_servo(
  hal::ref<rmd_mc_x> p_mc_x,
  hal::velocity_servo::settings const& p_settings)
  : m_mc_x(p_mc_x)
  , m_velocity(p_settings.velocity)
{
}

void rmd_mc_x::velocity_servo::driver_enable(bool p_state)
{
  // The motor runs again on its next control command.
  if (not p_state) {
    m_mc_x->system_control(system::off);
  }
}

void rmd_mc_x::velocity_servo::driver_position(
  hal::microdegrees p_target_position)
{
  m_mc_x->position(p_target_position, m_velocity);
}

hal::basic_servo::position_range_t
rmd_mc_x::velocity_servo::driver_position_range()
{
  // Positions are signed 32-bit, in 0.01 degree steps.
  constexpr hal::microdegrees min =
    std::numeric_limits<hal::i32>::min() * angle_step;
  constexpr hal::microdegrees max =
    std::numeric_limits<hal::i32>::max() * angle_step;
  return { .min = min, .max = max };
}

hal::microdegrees rmd_mc_x::velocity_servo::driver_position()
{
  m_mc_x->request(read::multi_turn_angle);
  return m_mc_x->feedback().multi_turn_angle();
}

bool rmd_mc_x::velocity_servo::driver_is_moving()
{
  m_mc_x->request(read::status_2);
  return m_mc_x->feedback().raw_speed() != 0;
}

void rmd_mc_x::velocity_servo::driver_configure(
  hal::velocity_servo::settings const& p_settings)
{
  // A speed above the range saturates when the position command is built.
  m_velocity = p_settings.velocity;
}

hal::velocity_servo::status_t rmd_mc_x::velocity_servo::driver_status()
{
  m_mc_x->request(read::status_2);
  return { .velocity = m_mc_x->feedback().speed() };
}

hal::velocity_servo::range_t rmd_mc_x::velocity_servo::driver_velocity_range()
{
  // The speed limit of a position move is an unsigned 16-bit dps value.
  constexpr hal::microdegrees_per_second max =
    std::numeric_limits<hal::u16>::max() * speed_step;
  return { .max = max };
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
/// fastest speed command. Commands are signed 32-bit, 0.01 dps steps.
hal::microdegrees_per_second top_velocity(
  hal::microdegrees_per_second p_max_velocity)
{
  constexpr hal::microdegrees_per_second command_limit =
    std::numeric_limits<hal::i32>::max() * speed_command_step;
  return { std::min(speed_magnitude(p_max_velocity),
                    command_limit.numerical_value_in(command_limit.unit)),
           hal::microdegrees_per_second::unit };
}
}  // namespace

rmd_mc_x::motor::motor(hal::ref<rmd_mc_x> p_mc_x,
                       hal::microdegrees_per_second p_max_speed)
  : m_mc_x(p_mc_x)
  , m_max_speed(speed_magnitude(p_max_speed))
{
}

void rmd_mc_x::motor::driver_power(hal::spercent16 p_power)
{
  auto const speed = hal::divide<hal::rounding::round, hal::spercent16::full>(
    m_max_speed * p_power.value());
  m_mc_x->velocity({ speed, hal::microdegrees_per_second::unit });
}

rmd_mc_x::velocity_motor::velocity_motor(
  hal::ref<rmd_mc_x> p_mc_x,
  hal::microdegrees_per_second p_max_velocity)
  : m_mc_x(p_mc_x)
  , m_max_velocity(top_velocity(p_max_velocity))
{
}

void rmd_mc_x::velocity_motor::driver_enable(bool p_state)
{
  // The motor runs again on its next control command.
  if (not p_state) {
    m_mc_x->system_control(system::off);
  }
}

void rmd_mc_x::velocity_motor::driver_velocity(
  hal::microdegrees_per_second p_velocity)
{
  m_mc_x->velocity(std::clamp(p_velocity, -m_max_velocity, m_max_velocity));
}

hal::velocity_motor::status_t rmd_mc_x::velocity_motor::driver_status()
{
  m_mc_x->request(read::status_2);
  return { .velocity = m_mc_x->feedback().speed() };
}

hal::velocity_motor::range_t rmd_mc_x::velocity_motor::driver_velocity_range()
{
  return { .max = m_max_velocity };
}

rmd_mc_x::rotation_sensor::rotation_sensor(hal::ref<rmd_mc_x> p_mc_x)
  : m_mc_x(p_mc_x)
{
}

hal::i64 rmd_mc_x::rotation_sensor::driver_read()
{
  m_mc_x->request(read::multi_turn_angle);
  return m_mc_x->feedback().raw_multi_turn_angle();
}

hal::rotation_scale rmd_mc_x::rotation_sensor::driver_scale()
{
  // A turn of the output shaft is 36,000 angle steps.
  constexpr hal::microdegrees turn = 1 * mp_units::angular::revolution;
  constexpr auto steps_per_revolution =
    static_cast<hal::u32>(turn.numerical_value_in(turn.unit) /
                          angle_step.numerical_value_in(angle_step.unit));
  return { .counts = steps_per_revolution, .revolutions = 1 };
}

rmd_mc_x::temperature_sensor::temperature_sensor(hal::ref<rmd_mc_x> p_mc_x)
  : m_mc_x(p_mc_x)
{
}

hal::nanokelvin rmd_mc_x::temperature_sensor::driver_read()
{
  m_mc_x->request(read::status_1);
  return m_mc_x->feedback().temperature();
}

rmd_mc_x::angular_velocity_sensor::angular_velocity_sensor(
  hal::ref<rmd_mc_x> p_mc_x)
  : m_mc_x(p_mc_x)
{
}

hal::microdegrees_per_second rmd_mc_x::angular_velocity_sensor::driver_read()
{
  m_mc_x->request(read::status_2);
  return m_mc_x->feedback().speed();
}

rmd_mc_x::current_sensor::current_sensor(hal::ref<rmd_mc_x> p_mc_x)
  : m_mc_x(p_mc_x)
{
}

hal::microamperes rmd_mc_x::current_sensor::driver_read()
{
  m_mc_x->request(read::status_2);
  return m_mc_x->feedback().torque_current();
}

rmd_mc_x::volt_sensor::volt_sensor(hal::ref<rmd_mc_x> p_mc_x)
  : m_mc_x(p_mc_x)
{
}

hal::microvolts rmd_mc_x::volt_sensor::driver_read()
{
  m_mc_x->request(read::status_1);
  return m_mc_x->feedback().voltage();
}

void rmd_mc_x::send(std::array<hal::byte, 8> const& p_payload)
{
  wait_for_reply();

  // Mark the command in flight before sending it, so a reply that arrives
  // right away is recognized. Every reply starts with its command's byte.
  m_deadline = hal::future_deadline(*m_clock, m_reply_timeout);
  m_awaited_reply = p_payload[0];
  try {
    m_transceiver->send(hal::can_message{
      .id = m_command_id,
      .length = 8,
      .payload = p_payload,
    });
  } catch (...) {
    m_awaited_reply = 0;
    throw;
  }
}

void rmd_mc_x::wait_for_reply()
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

hal::u32 rmd_mc_x::reply_id() const
{
  return m_command_id + (reply_base_id - command_base_id);
}

hal::i32 rmd_mc_x::feedback_t::raw_multi_turn_angle() const
{
  // A signed 32-bit value in the last 4 bytes, least significant first
  hal::u32 raw = 0;
  for (auto const byte :
       std::span(multi_turn_angle_reply).last<4>() | std::views::reverse) {
    raw = (raw << 8U) | byte;
  }
  return static_cast<hal::i32>(raw);
}

hal::microdegrees rmd_mc_x::feedback_t::multi_turn_angle() const
{
  return raw_multi_turn_angle() * angle_step;
}

hal::i16 rmd_mc_x::feedback_t::raw_angle() const
{
  return static_cast<hal::i16>(u16_at(status_2_reply, 5));
}

hal::microdegrees rmd_mc_x::feedback_t::angle() const
{
  constexpr hal::microdegrees one_degree = 1 * degree;
  return raw_angle() * one_degree;
}

hal::i16 rmd_mc_x::feedback_t::raw_speed() const
{
  return static_cast<hal::i16>(u16_at(status_2_reply, 3));
}

hal::microdegrees_per_second rmd_mc_x::feedback_t::speed() const
{
  return raw_speed() * speed_step;
}

hal::i16 rmd_mc_x::feedback_t::raw_torque_current() const
{
  return static_cast<hal::i16>(u16_at(status_2_reply, 1));
}

hal::microamperes rmd_mc_x::feedback_t::torque_current() const
{
  // The torque current counts 0.01 A.
  constexpr auto centiampere = mp_units::si::centi<mp_units::si::ampere>;
  constexpr hal::microamperes step = 1 * centiampere;
  return raw_torque_current() * step;
}

hal::u16 rmd_mc_x::feedback_t::raw_voltage() const
{
  return u16_at(status_1_reply, 3);
}

hal::microvolts rmd_mc_x::feedback_t::voltage() const
{
  // The voltage counts 0.1 V.
  constexpr auto decivolt = mp_units::si::deci<mp_units::si::volt>;
  constexpr hal::microvolts step = 1 * decivolt;
  return raw_voltage() * step;
}

hal::i8 rmd_mc_x::feedback_t::raw_temperature() const
{
  // Both status replies start with the temperature.
  auto const& latest = (latest_status == 1) ? status_1_reply : status_2_reply;
  return static_cast<hal::i8>(latest[0]);
}

hal::nanokelvin rmd_mc_x::feedback_t::temperature() const
{
  // Worked out at compile time, so reading costs one multiply and one add.
  using namespace mp_units::si::unit_symbols;
  constexpr hal::nanokelvin one_degree = mp_units::delta<deg_C>(1);
  return hal::zero_celsius + (raw_temperature() * one_degree);
}

bool rmd_mc_x::feedback_t::brake_released() const
{
  return status_1_reply[2] != 0;
}

hal::u16 rmd_mc_x::feedback_t::error_state() const
{
  return u16_at(status_1_reply, 5);
}

bool rmd_mc_x::feedback_t::stalled() const
{
  return hal::bit_is_set<hal::bit_mask::from<1>()>(error_state());
}

bool rmd_mc_x::feedback_t::low_voltage() const
{
  return hal::bit_is_set<hal::bit_mask::from<2>()>(error_state());
}

bool rmd_mc_x::feedback_t::over_voltage() const
{
  return hal::bit_is_set<hal::bit_mask::from<3>()>(error_state());
}

bool rmd_mc_x::feedback_t::over_current() const
{
  return hal::bit_is_set<hal::bit_mask::from<4>()>(error_state());
}

bool rmd_mc_x::feedback_t::power_overrun() const
{
  return hal::bit_is_set<hal::bit_mask::from<6>()>(error_state());
}

bool rmd_mc_x::feedback_t::over_speed() const
{
  return hal::bit_is_set<hal::bit_mask::from<8>()>(error_state());
}

bool rmd_mc_x::feedback_t::over_temperature() const
{
  return hal::bit_is_set<hal::bit_mask::from<12>()>(error_state());
}

bool rmd_mc_x::feedback_t::encoder_calibration_error() const
{
  return hal::bit_is_set<hal::bit_mask::from<13>()>(error_state());
}

void rmd_mc_x::callback(hal::can_message const& p_message) noexcept
{
  if (p_message.extended or p_message.remote_request or
      (p_message.length != 8) or (p_message.id != reply_id())) {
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
    case hal::value(command::absolute_position): {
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
