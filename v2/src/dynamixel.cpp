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
// bare-metal Arm, leaves it out of `import std`. The same configuration
// has no std::scoped_lock either, so this file uses std::lock_guard.
#include <mutex>

module hal.actuator;

import std;

import hal;
import hal.util;

import :dynamixel;

namespace hal::actuator {
namespace {
/// Instructions to this ID go to every servo, and no servo answers them
constexpr hal::byte broadcast_id = 0xFE;
/// The highest ID a single servo can have
constexpr hal::u8 highest_id = 0xFD;

/// The highest moving speed, in speed steps
constexpr hal::u16 highest_speed = 1'023;

/// Control table addresses, the same on the RX-64 and the MX-64
enum class address : hal::byte
{
  model_number = 0,
  cw_angle_limit = 6,
  ccw_angle_limit = 8,
  max_torque = 14,
  torque_enable = 24,
  led = 25,
  goal_position = 30,
  moving_speed = 32,
  torque_limit = 34,
  present_position = 36,
  present_speed = 38,
  present_voltage = 42,
  present_temperature = 43,
  moving = 46,
};

/// How a model counts positions and speeds
struct encoding
{
  /// The angle the position steps cover, in microdegrees
  hal::u32 position_range;
  /// One position step is `position_step / 2^position_shift` microdegrees, a
  /// fraction in lowest terms, so conversions fit in 32 bits
  hal::u32 position_step;
  hal::u32 position_shift;
  /// The highest position step
  hal::u16 highest_position;
  /// One speed step, in microdegrees per second
  hal::u32 speed_step;
};

/**
 * @brief The encoding of a model whose positions count `p_steps` steps over
 * `p_range`
 *
 * @param p_range - the angle the position steps cover
 * @param p_steps - the number of position steps, a power of two
 * @param p_speed_step - one speed step
 */
consteval encoding make_encoding(hal::microdegrees p_range,
                                 hal::u32 p_steps,
                                 hal::microdegrees_per_second p_speed_step)
{
  auto const range =
    static_cast<hal::u32>(p_range.numerical_value_in(p_range.unit));
  auto const steps_shift = static_cast<hal::u32>(std::countr_zero(p_steps));
  auto const common_shift =
    std::min(static_cast<hal::u32>(std::countr_zero(range)), steps_shift);
  return {
    .position_range = range,
    .position_step = range >> common_shift,
    .position_shift = steps_shift - common_shift,
    .highest_position = static_cast<hal::u16>(p_steps - 1),
    .speed_step =
      static_cast<hal::u32>(p_speed_step.numerical_value_in(p_speed_step.unit)),
  };
}

constexpr encoding const& encoding_of(dynamixel::servo::model_t p_model)
{
  constexpr auto degree = mp_units::angular::degree;
  constexpr auto revolution = mp_units::angular::revolution;
  constexpr auto milli_rpm =
    mp_units::si::milli<revolution> / mp_units::si::minute;
  // 1,024 steps over 300 degrees, and 0.111 rpm speed steps
  static constexpr encoding rx_64 =
    make_encoding(300 * degree, 1'024, 111 * milli_rpm);
  // 4,096 steps per turn, and 0.114 rpm speed steps
  static constexpr encoding mx_64 =
    make_encoding(1 * revolution, 4'096, 114 * milli_rpm);

  if (p_model == dynamixel::servo::model_t::rx_64) {
    return rx_64;
  }
  return mx_64;
}

/// A position step in microdegrees, rounded to the nearest one
constexpr hal::microdegrees to_microdegrees(encoding const& p_code,
                                            hal::u16 p_step)
{
  auto const step = static_cast<hal::u32>(p_step);
  // Adding half of 2^shift before shifting rounds to the nearest microdegree.
  auto const half = (1U << p_code.position_shift) >> 1U;
  auto const microdegrees =
    ((step * p_code.position_step) + half) >> p_code.position_shift;
  return { hal::i64{ microdegrees }, hal::microdegrees::unit };
}

/// The nearest position step to a position, saturated at the model's range
constexpr hal::u16 to_position_step(encoding const& p_code,
                                    hal::microdegrees p_position)
{
  auto const value = p_position.numerical_value_in(p_position.unit);
  // Clamping first keeps the math below within 32 bits.
  auto const microdegrees = static_cast<hal::u32>(
    std::clamp<hal::i64>(value, 0, p_code.position_range));
  auto const step =
    ((microdegrees << p_code.position_shift) + (p_code.position_step / 2)) /
    p_code.position_step;
  return static_cast<hal::u16>(
    std::min<hal::u32>(step, p_code.highest_position));
}

/// Little-endian 16-bit value starting at an index of a span
constexpr hal::u16 u16_at(std::span<hal::byte const> p_bytes,
                          std::size_t p_index)
{
  return static_cast<hal::u16>(hal::u32{ p_bytes[p_index] } |
                               (hal::u32{ p_bytes[p_index + 1] } << 8U));
}

/// A 16-bit value as its two bytes, least significant first
constexpr std::array<hal::byte, 2> bytes_of(hal::u16 p_value)
{
  return { static_cast<hal::byte>(p_value),
           static_cast<hal::byte>(p_value >> 8U) };
}
}  // namespace

dynamixel::dynamixel(hal::ref<hal::serial> p_serial,
                     hal::ref<hal::steady_clock> p_clock,
                     hal::ref<hal::basic_lock> p_lock,
                     settings const& p_settings)
  : m_serial(p_serial)
  , m_clock(p_clock)
  , m_lock(p_lock)
  , m_reply_timeout(p_settings.reply_timeout)
{
}

bool dynamixel::ping(hal::u8 p_id)
{
  if (p_id > highest_id) {
    throw hal::argument_out_of_domain(this);
  }
  std::lock_guard const hold(*m_lock);
  return exchange(p_id, instruction::ping, {}, {}, {}).has_value();
}

void dynamixel::action()
{
  std::lock_guard const hold(*m_lock);
  std::ignore = exchange(broadcast_id, instruction::action, {}, {}, {});
}

std::optional<hal::byte> dynamixel::exchange(
  hal::byte p_id,
  instruction p_instruction,
  std::span<hal::byte const> p_parameters,
  std::span<hal::byte const> p_data,
  std::span<hal::byte> p_reply)
{
  // Instruction packet: 0xFF, 0xFF, ID, length, instruction, parameters,
  // checksum. The length counts the instruction, the parameters and the
  // checksum. The checksum is the inverted sum of every byte after the two
  // 0xFF bytes, kept to 8 bits.
  constexpr hal::byte header_byte = 0xFF;
  auto const length =
    static_cast<hal::byte>(p_parameters.size() + p_data.size() + 2);
  std::array<hal::byte const, 5> const header{
    header_byte, header_byte, p_id, length, hal::value(p_instruction)
  };
  hal::u32 sum = 0;
  for (auto const byte : std::span(header).subspan<2>()) {
    sum += byte;
  }
  for (auto const byte : p_parameters) {
    sum += byte;
  }
  for (auto const byte : p_data) {
    sum += byte;
  }
  std::array<hal::byte const, 1> const checksum{ static_cast<hal::byte>(~sum) };

  auto const start = m_serial->receive_count();
  m_serial->write({ std::span<hal::byte const>(header),
                    p_parameters,
                    p_data,
                    std::span<hal::byte const>(checksum) });
  if (p_id == broadcast_id) {
    return std::nullopt;
  }

  // Status packet: 0xFF, 0xFF, ID, length, error flags, parameters,
  // checksum, with the same length and checksum rules.
  constexpr hal::usize bytes_before_error = 4;
  // Checking every 100 µs adds at most 100 µs to an exchange, about a byte's
  // time at 115,200 baud, and leaves the CPU to other contexts between checks.
  using namespace std::chrono_literals;
  constexpr auto poll_period = 100us;
  auto const buffer = m_serial->receive_buffer();
  auto const deadline = hal::future_deadline(*m_clock, m_reply_timeout);
  // The count of the byte the status packet may start at
  auto packet = start;
  while (true) {
    auto const received = m_serial->receive_count();
    if ((received - start) > buffer.size()) {
      // Bytes were overwritten before they could be read.
      throw hal::io_error(this);
    }
    // Skip bytes that can't start a status packet, such as a glitch while
    // the line turns around. No ID is 0xFF.
    while (((received - packet) >= 3) and
           not((buffer[packet] == header_byte) and
               (buffer[packet + 1] == header_byte) and
               (buffer[packet + 2] != header_byte))) {
      packet++;
    }
    if ((received - packet) >= bytes_before_error) {
      hal::byte const reply_length = buffer[packet + 3];
      if ((received - packet) >= (bytes_before_error + reply_length)) {
        break;
      }
    }
    if (m_clock->uptime() >= deadline) {
      return std::nullopt;
    }
    hal::sleep_for(poll_period);
  }

  hal::byte const reply_length = buffer[packet + 3];
  if ((buffer[packet + 2] != p_id) or (reply_length != (p_reply.size() + 2))) {
    throw hal::io_error(this);
  }
  hal::byte const error = buffer[packet + bytes_before_error];
  auto const parameters = packet + bytes_before_error + 1;
  hal::u32 reply_sum = p_id + reply_length + error;
  for (hal::usize i = 0; i < p_reply.size(); i++) {
    p_reply[i] = buffer[parameters + i];
    reply_sum += p_reply[i];
  }
  if (static_cast<hal::byte>(~reply_sum) !=
      buffer[parameters + p_reply.size()]) {
    throw hal::io_error(this);
  }
  return error;
}

dynamixel::servo::servo(hal::ref<dynamixel> p_bus, hal::u8 p_id)
  : m_bus(p_bus)
  , m_id(p_id)
{
  if (p_id > highest_id) {
    throw hal::argument_out_of_domain(this);
  }

  // From the model number to the end of the maximum torque
  constexpr auto first = hal::value(address::model_number);
  constexpr auto last = hal::value(address::max_torque) + 1;
  std::array<hal::byte, (last - first) + 1> table{};
  read(first, table);
  auto const model_number = u16_at(table, 0);
  if ((model_number != hal::value(model_t::rx_64)) and
      (model_number != hal::value(model_t::mx_64))) {
    throw hal::no_such_device(p_id, this);
  }
  m_model = static_cast<model_t>(model_number);
  // Sorted, in case the servo holds them the wrong way around
  auto const clockwise_limit =
    u16_at(table, hal::value(address::cw_angle_limit) - first);
  auto const counterclockwise_limit =
    u16_at(table, hal::value(address::ccw_angle_limit) - first);
  m_min_position = std::min(clockwise_limit, counterclockwise_limit);
  m_max_position = std::max(clockwise_limit, counterclockwise_limit);
  // The servo's torque limit starts at its maximum torque at power-on.
  m_torque_limit = u16_at(table, hal::value(address::max_torque) - first);
}

hal::u8 dynamixel::servo::id() const
{
  return m_id;
}

dynamixel::servo::model_t dynamixel::servo::model() const
{
  return m_model;
}

void dynamixel::servo::position(hal::microdegrees p_position)
{
  write(hal::value(address::goal_position),
        bytes_of(goal_position(p_position)));
}

void dynamixel::servo::queue_position(hal::microdegrees p_position)
{
  queue_write(hal::value(address::goal_position),
              bytes_of(goal_position(p_position)));
}

hal::microdegrees dynamixel::servo::position()
{
  std::array<hal::byte, 2> bytes{};
  read(hal::value(address::present_position), bytes);
  return to_microdegrees(encoding_of(m_model), u16_at(bytes, 0));
}

void dynamixel::servo::moving_speed(hal::microdegrees_per_second p_speed)
{
  auto const& code = encoding_of(m_model);
  auto const value = p_speed.numerical_value_in(p_speed.unit);
  // Clamping first keeps the absolute value from overflowing, and the speed
  // within 32 bits.
  auto const fastest = hal::i64{ highest_speed } * code.speed_step;
  auto const magnitude =
    static_cast<hal::u32>(std::abs(std::clamp(value, -fastest, fastest)));
  auto const steps = (magnitude + (code.speed_step / 2)) / code.speed_step;
  // 0 runs the motor at full speed without speed control, so the slowest
  // speed is 1.
  auto const speed = std::max(steps, hal::u32{ 1 });
  write(hal::value(address::moving_speed),
        bytes_of(static_cast<hal::u16>(speed)));
}

hal::microdegrees_per_second dynamixel::servo::speed()
{
  std::array<hal::byte, 2> bytes{};
  read(hal::value(address::present_speed), bytes);
  auto const raw = u16_at(bytes, 0);
  // Bits 0 to 9 are the speed. Bit 10 is set when turning clockwise.
  constexpr auto speed_bits = hal::bit_mask::from<0, 9>();
  constexpr auto clockwise_bit = hal::bit_mask::from<10>();
  auto const steps = hal::bit_extract<speed_bits>(raw);
  auto const magnitude =
    static_cast<hal::i64>(steps) * encoding_of(m_model).speed_step;
  auto const speed =
    hal::bit_is_set<clockwise_bit>(raw) ? -magnitude : magnitude;
  return { speed, hal::microdegrees_per_second::unit };
}

bool dynamixel::servo::is_moving()
{
  std::array<hal::byte, 1> moving{};
  read(hal::value(address::moving), moving);
  return moving[0] != 0;
}

hal::nanokelvin dynamixel::servo::temperature()
{
  // Worked out at compile time, so reading costs one multiply and one add.
  constexpr auto celsius = mp_units::si::degree_Celsius;
  constexpr hal::nanokelvin zero_celsius =
    (mp_units::si::ice_point + mp_units::delta<celsius>(hal::i64{ 0 }))
      .quantity_from(mp_units::si::absolute_zero);
  constexpr hal::nanokelvin one_degree = mp_units::delta<celsius>(1);
  std::array<hal::byte, 1> degrees{};
  read(hal::value(address::present_temperature), degrees);
  return zero_celsius + (degrees[0] * one_degree);
}

hal::microvolts dynamixel::servo::voltage()
{
  constexpr auto decivolt = mp_units::si::deci<mp_units::si::volt>;
  constexpr hal::microvolts step = 1 * decivolt;
  std::array<hal::byte, 1> steps{};
  read(hal::value(address::present_voltage), steps);
  return steps[0] * step;
}

void dynamixel::servo::torque_enable(bool p_enable)
{
  write(hal::value(address::torque_enable),
        std::array{ static_cast<hal::byte>(p_enable) });
}

void dynamixel::servo::torque_limit(hal::upercent16 p_limit)
{
  constexpr hal::u32 highest_limit = 1'023;
  auto const limit = static_cast<hal::u16>(
    hal::divide<hal::rounding::round, hal::upercent16::full>(
      hal::u32{ p_limit.value() } * highest_limit));
  write(hal::value(address::torque_limit), bytes_of(limit));
  m_torque_limit = limit;
}

void dynamixel::servo::led(bool p_on)
{
  write(hal::value(address::led), std::array{ static_cast<hal::byte>(p_on) });
}

void dynamixel::servo::angle_limits(angle_limits_t const& p_limits)
{
  auto const& code = encoding_of(m_model);
  auto const first = to_position_step(code, p_limits.min);
  auto const second = to_position_step(code, p_limits.max);
  auto const min = std::min(first, second);
  auto const max = std::max(first, second);
  auto const min_bytes = bytes_of(min);
  auto const max_bytes = bytes_of(max);
  // The clockwise limit, then the counterclockwise limit
  std::array const limits{
    min_bytes[0], min_bytes[1], max_bytes[0], max_bytes[1]
  };
  write(hal::value(address::cw_angle_limit), limits);
  m_min_position = min;
  m_max_position = max;
}

dynamixel::servo::angle_limits_t dynamixel::servo::angle_limits() const
{
  auto const& code = encoding_of(m_model);
  return { .min = to_microdegrees(code, m_min_position),
           .max = to_microdegrees(code, m_max_position) };
}

dynamixel::servo::error_t dynamixel::servo::error() const
{
  return { .flags = m_error };
}

void dynamixel::servo::read(hal::byte p_address, std::span<hal::byte> p_data)
{
  // The status packet's length byte counts the data, the error flags and the
  // checksum.
  constexpr hal::usize longest_read = 253;
  if (p_data.size() > longest_read) {
    throw hal::message_size(longest_read, this);
  }
  std::array const length{ static_cast<hal::byte>(p_data.size()) };
  exchange(instruction::read, p_address, length, p_data);
}

void dynamixel::servo::write(hal::byte p_address,
                             std::span<hal::byte const> p_data)
{
  // The instruction packet's length byte counts the data, the instruction,
  // the address and the checksum.
  constexpr hal::usize longest_write = 252;
  if (p_data.size() > longest_write) {
    throw hal::message_size(longest_write, this);
  }
  exchange(instruction::write, p_address, p_data, {});
}

void dynamixel::servo::queue_write(hal::byte p_address,
                                   std::span<hal::byte const> p_data)
{
  constexpr hal::usize longest_write = 252;
  if (p_data.size() > longest_write) {
    throw hal::message_size(longest_write, this);
  }
  exchange(instruction::reg_write, p_address, p_data, {});
}

void dynamixel::servo::exchange(instruction p_instruction,
                                hal::byte p_address,
                                std::span<hal::byte const> p_data,
                                std::span<hal::byte> p_reply)
{
  std::array const address{ p_address };
  std::lock_guard const hold(*m_bus->m_lock);
  auto const error_response =
    m_bus->exchange(m_id, p_instruction, address, p_data, p_reply);
  if (not error_response) {
    throw hal::timed_out(this);
  }
  m_error = *error_response;
  if (error().checksum()) {
    throw hal::io_error(this);
  }
}

hal::u16 dynamixel::servo::goal_position(hal::microdegrees p_position) const
{
  return std::clamp(to_position_step(encoding_of(m_model), p_position),
                    m_min_position,
                    m_max_position);
}

dynamixel::servo::velocity_servo::velocity_servo(
  hal::ref<servo> p_servo,
  hal::velocity_servo::settings const& p_settings,
  torque p_torque)
  : m_servo(p_servo)
{
  // The speed goes first, so the servo never moves at an older one.
  m_servo->moving_speed(p_settings.velocity);
  if (p_torque == torque::on) {
    turn_on();
  }
}

void dynamixel::servo::velocity_servo::turn_on()
{
  // An alarm, such as an overload, sets the torque limit to 0, and the servo
  // has no torque until it's changed.
  std::array<hal::byte, 2> limit{};
  m_servo->read(hal::value(address::torque_limit), limit);
  if (u16_at(limit, 0) == 0) {
    m_servo->write(hal::value(address::torque_limit),
                   bytes_of(m_servo->m_torque_limit));
  }
  m_servo->torque_enable(true);
}

void dynamixel::servo::velocity_servo::driver_enable(bool p_state)
{
  if (p_state) {
    turn_on();
  } else {
    m_servo->torque_enable(false);
  }
}

void dynamixel::servo::velocity_servo::driver_position(
  hal::microdegrees p_target_position)
{
  m_servo->position(p_target_position);
}

hal::basic_servo::position_range_t
dynamixel::servo::velocity_servo::driver_position_range()
{
  auto const limits = m_servo->angle_limits();
  return { .min = limits.min, .max = limits.max };
}

hal::microdegrees dynamixel::servo::velocity_servo::driver_position()
{
  return m_servo->position();
}

bool dynamixel::servo::velocity_servo::driver_is_moving()
{
  return m_servo->is_moving();
}

void dynamixel::servo::velocity_servo::driver_configure(
  hal::velocity_servo::settings const& p_settings)
{
  m_servo->moving_speed(p_settings.velocity);
}

hal::velocity_servo::status_t dynamixel::servo::velocity_servo::driver_status()
{
  return { .velocity = m_servo->speed() };
}

hal::velocity_servo::range_t
dynamixel::servo::velocity_servo::driver_velocity_range()
{
  auto const fastest =
    hal::i64{ highest_speed } * encoding_of(m_servo->model()).speed_step;
  return { .max = { fastest, hal::microdegrees_per_second::unit } };
}

dynamixel::servo::rotation_sensor::rotation_sensor(hal::ref<servo> p_servo)
  : m_servo(p_servo)
{
}

hal::i64 dynamixel::servo::rotation_sensor::driver_read()
{
  std::array<hal::byte, 2> steps{};
  m_servo->read(hal::value(address::present_position), steps);
  return u16_at(steps, 0);
}

hal::rotation_scale dynamixel::servo::rotation_sensor::driver_scale()
{
  if (m_servo->model() == model_t::rx_64) {
    // 1,024 steps over 300 degrees, 5/6 of a turn
    return { .counts = 1'024 * 6, .revolutions = 5 };
  }
  return { .counts = 4'096, .revolutions = 1 };
}

dynamixel::servo::angular_velocity_sensor::angular_velocity_sensor(
  hal::ref<servo> p_servo)
  : m_servo(p_servo)
{
}

hal::microdegrees_per_second
dynamixel::servo::angular_velocity_sensor::driver_read()
{
  return m_servo->speed();
}

dynamixel::servo::temperature_sensor::temperature_sensor(
  hal::ref<servo> p_servo)
  : m_servo(p_servo)
{
}

hal::nanokelvin dynamixel::servo::temperature_sensor::driver_read()
{
  return m_servo->temperature();
}

dynamixel::servo::volt_sensor::volt_sensor(hal::ref<servo> p_servo)
  : m_servo(p_servo)
{
}

hal::microvolts dynamixel::servo::volt_sensor::driver_read()
{
  return m_servo->voltage();
}

bool dynamixel::servo::error_t::input_voltage() const
{
  return hal::bit_is_set<hal::bit_mask::from<0>()>(flags);
}

bool dynamixel::servo::error_t::angle_limit() const
{
  return hal::bit_is_set<hal::bit_mask::from<1>()>(flags);
}

bool dynamixel::servo::error_t::overheating() const
{
  return hal::bit_is_set<hal::bit_mask::from<2>()>(flags);
}

bool dynamixel::servo::error_t::range() const
{
  return hal::bit_is_set<hal::bit_mask::from<3>()>(flags);
}

bool dynamixel::servo::error_t::checksum() const
{
  return hal::bit_is_set<hal::bit_mask::from<4>()>(flags);
}

bool dynamixel::servo::error_t::overload() const
{
  return hal::bit_is_set<hal::bit_mask::from<5>()>(flags);
}

bool dynamixel::servo::error_t::instruction() const
{
  return hal::bit_is_set<hal::bit_mask::from<6>()>(flags);
}
}  // namespace hal::actuator
