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

#include <boost/ut.hpp>

import std;

import hal;
import hal.actuator;

namespace {
using namespace std::chrono_literals;
using hal::actuator::dynamixel;
using bytes = std::vector<hal::byte>;
using mp_units::angular::unit_symbols::deg;
using mp_units::angular::unit_symbols::rev;
using mp_units::si::unit_symbols::Hz;
using mp_units::si::unit_symbols::min;

constexpr hal::byte read_instruction = 0x02;
constexpr hal::byte write_instruction = 0x03;
constexpr hal::byte reg_write_instruction = 0x04;

/**
 * @brief A Protocol 1.0 packet: 0xFF, 0xFF, ID, length, then the instruction
 * or error byte, the parameters and the checksum
 */
bytes packet(hal::byte p_id, hal::byte p_code, bytes const& p_parameters = {})
{
  bytes result{
    0xFF, 0xFF, p_id, static_cast<hal::byte>(p_parameters.size() + 2), p_code
  };
  result.insert(result.end(), p_parameters.begin(), p_parameters.end());
  hal::u32 sum = 0;
  for (auto const byte : std::span(result).subspan(2)) {
    sum += byte;
  }
  result.push_back(static_cast<hal::byte>(~sum));
  return result;
}

/// A steady clock at 1 MHz that only moves when a test moves it
class fake_clock final : public hal::steady_clock
{
public:
  hal::u64 ticks = 0;

private:
  hal::hertz driver_frequency() override
  {
    return 1'000'000 * Hz;
  }
  hal::u64 driver_uptime() override
  {
    return ticks;
  }
};

/// Records every byte written. `respond`, if set, runs after each write and
/// can put a reply in the receive buffer.
class fake_serial final : public hal::serial
{
public:
  bytes sent;
  std::vector<bytes> writes;
  std::function<void(bytes const&)> respond;

  /// Put bytes in the receive buffer, as if they arrived
  void receive(bytes const& p_bytes)
  {
    for (auto const byte : p_bytes) {
      m_buffer[m_count % m_buffer.size()] = byte;
      m_count++;
    }
  }

private:
  void driver_configure(settings const&) override
  {
  }
  void driver_write(mem::scatter_span<hal::byte const> p_data) override
  {
    bytes const written(p_data.begin(), p_data.end());
    sent.insert(sent.end(), written.begin(), written.end());
    writes.push_back(written);
    if (respond) {
      respond(written);
    }
  }
  hal::circular_span<hal::byte const> driver_receive_buffer() override
  {
    return std::span<hal::byte const>(m_buffer);
  }
  hal::usize driver_receive_count() override
  {
    return m_count;
  }

  std::array<hal::byte, 64> m_buffer{};
  hal::usize m_count = 0;
};

/// The calling context's waiter. sleep_for() moves the clock and runs
/// `on_sleep`, if set, which can deliver more of a reply.
class fake_waiter final : public hal::blocking_waiter
{
public:
  fake_clock* clock = nullptr;
  std::function<void()> on_sleep;
  int sleeps = 0;

private:
  void driver_notify() noexcept override
  {
  }
  void driver_block() override
  {
  }
  hal::u64 driver_start_timeout(hal::time_duration) override
  {
    return 0;
  }
  bool driver_block_until(timeout&) override
  {
    return false;
  }
  void driver_sleep_for(hal::time_duration p_duration) override
  {
    sleeps++;
    clock->ticks += static_cast<hal::u64>(
      std::chrono::ceil<std::chrono::microseconds>(p_duration).count());
    if (on_sleep) {
      on_sleep();
    }
  }
  void driver_clear() noexcept override
  {
  }
};

fake_waiter waiter;

hal::blocking_waiter& provide_waiter()
{
  return waiter;
}

/// Counts how often it is taken, and checks that it is released each time
class counting_lock final : public hal::basic_lock
{
public:
  int locks = 0;
  bool held = false;

private:
  void driver_lock() override
  {
    locks++;
    held = true;
  }
  void driver_unlock() override
  {
    held = false;
  }
};

/**
 * @brief A servo on the fake serial port, answering from its control table
 *
 * Answers pings, reads, writes and queued writes to its ID, and applies its
 * queued write on a broadcast ACTION. `error` is sent in every status packet.
 */
struct fake_servo
{
  hal::byte id = 1;
  hal::byte error = 0;
  std::array<hal::byte, 50> table{};
  bytes queued;

  fake_servo(hal::u16 p_model_number, hal::u16 p_min, hal::u16 p_max)
  {
    set_u16(0, p_model_number);
    set_u16(6, p_min);
    set_u16(8, p_max);
    // The torque limit starts at the maximum torque.
    set_u16(14, 1'023);
    set_u16(34, 1'023);
  }

  void set_u16(hal::usize p_address, hal::u16 p_value)
  {
    table[p_address] = static_cast<hal::byte>(p_value);
    table[p_address + 1] = static_cast<hal::byte>(p_value >> 8U);
  }

  [[nodiscard]] hal::u16 u16_at(hal::usize p_address) const
  {
    return static_cast<hal::u16>(hal::u32{ table[p_address] } |
                                 (hal::u32{ table[p_address + 1] } << 8U));
  }

  void apply(bytes const& p_write)
  {
    for (hal::usize i = 1; i < p_write.size(); i++) {
      table[p_write[0] + i - 1] = p_write[i];
    }
  }

  /// The status packet for an instruction packet, or nothing
  std::optional<bytes> answer(bytes const& p_packet)
  {
    auto const target = p_packet[2];
    auto const instruction = p_packet[4];
    bytes const parameters(p_packet.begin() + 5, p_packet.end() - 1);
    if (target == 0xFE) {
      if (instruction == 0x05) {
        apply(queued);
        queued.clear();
      }
      return std::nullopt;
    }
    if (target != id) {
      return std::nullopt;
    }
    switch (instruction) {
      case read_instruction: {
        auto const first = table.begin() + parameters[0];
        return packet(id, error, bytes(first, first + parameters[1]));
      }
      case write_instruction:
        apply(parameters);
        break;
      case reg_write_instruction:
        queued = parameters;
        break;
      default:
        break;
    }
    return packet(id, error);
  }
};

/// A bus with one servo on it, an RX-64 with ID 1 by default
struct bench
{
  fake_clock clock;
  fake_serial serial;
  counting_lock lock;
  fake_servo servo;
  dynamixel bus;

  explicit bench(hal::u16 p_model_number = 64,
                 hal::u16 p_min = 0,
                 hal::u16 p_max = 1'023)
    : servo(p_model_number, p_min, p_max)
    , bus(serial, clock, lock, {})
  {
    waiter.clock = &clock;
    waiter.on_sleep = nullptr;
    waiter.sleeps = 0;
    serial.respond = [this](bytes const& p_packet) {
      if (auto const reply = servo.answer(p_packet)) {
        serial.receive(*reply);
      }
    };
  }
};

void dynamixel_test()
{
  using namespace boost::ut;

  "servo() reads the model, angle limits and maximum torque"_test = []() {
    // Setup
    bench b(64, 205, 819);

    // Exercise
    dynamixel::servo servo(b.bus, 1);

    // Verify
    expect(packet(1, read_instruction, { 0, 16 }) == b.serial.sent);
    expect(dynamixel::servo::model_t::rx_64 == servo.model());
    expect(that % 1 == servo.id());
    auto const limits = servo.angle_limits();
    // 205 and 819 steps of 300 / 1,024 degrees
    expect(that % 60'058'594 == limits.min.numerical_value_in(limits.min.unit));
    expect(that % 239'941'406 ==
           limits.max.numerical_value_in(limits.max.unit));
    expect(that % 1 == b.lock.locks);
    expect(not b.lock.held);
  };

  "servo() recognizes the MX-64"_test = []() {
    // Setup
    bench b(310, 0, 4'095);

    // Exercise
    dynamixel::servo servo(b.bus, 1);

    // Verify
    expect(dynamixel::servo::model_t::mx_64 == servo.model());
    auto const limits = servo.angle_limits();
    // 4,095 steps of 360 / 4,096 degrees
    expect(that % 359'912'109 ==
           limits.max.numerical_value_in(limits.max.unit));
  };

  "servo() rejects IDs above 253"_test = []() {
    // Setup
    bench b;

    // Exercise + Verify
    expect(throws<hal::argument_out_of_domain>(
      [&b]() { dynamixel::servo servo(b.bus, 254); }));
    expect(b.serial.sent.empty());
  };

  "servo() rejects other models"_test = []() {
    // Setup: 12 is the AX-12
    bench b(12);

    // Exercise + Verify
    expect(throws<hal::no_such_device>(
      [&b]() { dynamixel::servo servo(b.bus, 1); }));
  };

  "servo() times out when no servo answers"_test = []() {
    // Setup
    bench b;

    // Exercise + Verify
    expect(
      throws<hal::timed_out>([&b]() { dynamixel::servo servo(b.bus, 2); }));
    expect(that % b.clock.ticks >= 50'000);
    expect(not b.lock.held);
  };

  "position() writes the nearest step"_test = []() {
    // Setup
    bench rx;
    dynamixel::servo rx_servo(rx.bus, 1);
    bench mx(310, 0, 4'095);
    dynamixel::servo mx_servo(mx.bus, 1);

    // Exercise
    rx_servo.position(150 * deg);
    mx_servo.position(90 * deg);

    // Verify
    expect(packet(1, write_instruction, { 30, 0x00, 0x02 }) ==
           rx.serial.writes.back());
    expect(that % 512 == rx.servo.u16_at(30));
    expect(that % 1'024 == mx.servo.u16_at(30));
  };

  "position() saturates at the angle limits"_test = []() {
    // Setup: 60 to 240 degrees
    bench b(64, 205, 819);
    dynamixel::servo servo(b.bus, 1);

    // Exercise + Verify
    servo.position(10 * deg);
    expect(that % 205 == b.servo.u16_at(30));
    servo.position(-1 * rev);
    expect(that % 205 == b.servo.u16_at(30));
    servo.position(290 * deg);
    expect(that % 819 == b.servo.u16_at(30));
  };

  "queue_position() moves at the bus's action()"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);

    // Exercise
    servo.queue_position(150 * deg);
    auto const before_action = b.servo.u16_at(30);
    b.bus.action();

    // Verify
    expect(packet(1, reg_write_instruction, { 30, 0x00, 0x02 }) ==
           b.serial.writes[1]);
    expect(that % 0 == before_action);
    expect(bytes{ 0xFF, 0xFF, 0xFE, 0x02, 0x05, 0xFA } ==
           b.serial.writes.back());
    expect(that % 512 == b.servo.u16_at(30));
    // The broadcast waits for nothing.
    expect(that % 0 == waiter.sleeps);
  };

  "position() reads the present position"_test = []() {
    // Setup
    bench rx;
    dynamixel::servo rx_servo(rx.bus, 1);
    rx.servo.set_u16(36, 512);
    bench mx(310, 0, 4'095);
    dynamixel::servo mx_servo(mx.bus, 1);
    mx.servo.set_u16(36, 1'024);

    // Exercise
    auto const rx_position = rx_servo.position();
    auto const mx_position = mx_servo.position();

    // Verify
    expect(packet(1, read_instruction, { 36, 2 }) == rx.serial.writes.back());
    expect(that % 150'000'000 ==
           rx_position.numerical_value_in(rx_position.unit));
    expect(that % 90'000'000 ==
           mx_position.numerical_value_in(mx_position.unit));
  };

  "moving_speed() rounds, saturates and never sends 0"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);

    // Exercise + Verify
    // 60 rpm is 540.54 steps of 0.111 rpm.
    servo.moving_speed(60 * rev / min);
    expect(that % 541 == b.servo.u16_at(32));
    servo.moving_speed(-60 * rev / min);
    expect(that % 541 == b.servo.u16_at(32));
    servo.moving_speed(1'000 * rev / min);
    expect(that % 1'023 == b.servo.u16_at(32));
    // 0 would mean full speed.
    servo.moving_speed(0 * rev / min);
    expect(that % 1 == b.servo.u16_at(32));
  };

  "speed() is negative when turning clockwise"_test = []() {
    // Setup
    bench b(310, 0, 4'095);
    dynamixel::servo servo(b.bus, 1);

    // Exercise + Verify
    // 100 steps of 0.114 rpm, which is 0.684 degrees per second
    b.servo.set_u16(38, 100);
    auto const counterclockwise = servo.speed();
    expect(that % 68'400'000 ==
           counterclockwise.numerical_value_in(counterclockwise.unit));
    b.servo.set_u16(38, 1'024 + 100);
    auto const clockwise = servo.speed();
    expect(that % -68'400'000 == clockwise.numerical_value_in(clockwise.unit));
  };

  "is_moving() reads the moving flag"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);

    // Exercise + Verify
    expect(not servo.is_moving());
    b.servo.table[46] = 1;
    expect(servo.is_moving());
    expect(packet(1, read_instruction, { 46, 1 }) == b.serial.writes.back());
  };

  "torque_enable() and led() write one byte"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);

    // Exercise
    servo.torque_enable(true);
    servo.led(true);

    // Verify
    expect(packet(1, write_instruction, { 24, 1 }) == b.serial.writes[1]);
    expect(packet(1, write_instruction, { 25, 1 }) == b.serial.writes[2]);
    servo.torque_enable(false);
    expect(that % 0 == b.servo.table[24]);
  };

  "torque_limit() scales to 1,023 steps"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);

    // Exercise + Verify
    servo.torque_limit(hal::upercent16(hal::upercent16::full));
    expect(that % 1'023 == b.servo.u16_at(34));
    servo.torque_limit(hal::upercent16(0));
    expect(that % 0 == b.servo.u16_at(34));
    // 32,768 / 65,535 of 1,023 is 511.51
    servo.torque_limit(hal::upercent16(32'768));
    expect(that % 512 == b.servo.u16_at(34));
  };

  "angle_limits() writes both limits, in order"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);

    // Exercise
    servo.angle_limits({ .min = 240 * deg, .max = 60 * deg });
    servo.position(0 * deg);

    // Verify
    expect(that % 205 == b.servo.u16_at(6));
    expect(that % 819 == b.servo.u16_at(8));
    auto const limits = servo.angle_limits();
    expect(that % 60'058'594 == limits.min.numerical_value_in(limits.min.unit));
    expect(that % 205 == b.servo.u16_at(30));
  };

  "error() keeps the latest status packet's flags"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);

    // Exercise + Verify
    b.servo.error = 0b0010'0000;
    servo.queue_position(150 * deg);
    expect(servo.error().overload());
    expect(not servo.error().angle_limit());
    expect(that % 0b0010'0000 == servo.error().flags);
    b.servo.error = 0;
    servo.torque_enable(true);
    expect(not servo.error().overload());
  };

  "a checksum flag throws io_error"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    b.servo.error = 0b0001'0000;

    // Exercise + Verify
    expect(throws<hal::io_error>([&servo]() { servo.led(true); }));
    expect(servo.error().checksum());
  };

  "a corrupted status packet throws io_error"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);

    // Exercise + Verify
    b.serial.respond = [&b](bytes const&) {
      auto reply = packet(1, 0);
      reply.back() ^= 1U;
      b.serial.receive(reply);
    };
    expect(throws<hal::io_error>([&servo]() { servo.led(true); }));
    b.serial.respond = [&b](bytes const&) { b.serial.receive(packet(2, 0)); };
    expect(throws<hal::io_error>([&servo]() { servo.led(true); }));
    // Two bytes of data instead of one
    b.serial.respond = [&b](bytes const&) {
      b.serial.receive(packet(1, 0, { 0, 0 }));
    };
    expect(
      throws<hal::io_error>([&servo]() { std::ignore = servo.is_moving(); }));
    expect(not b.lock.held);
  };

  "bytes before a status packet are skipped"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    b.servo.table[46] = 1;
    auto const answer = b.serial.respond;
    b.serial.respond = [&b, answer](bytes const& p_packet) {
      b.serial.receive({ 0x00, 0xFF });
      answer(p_packet);
    };

    // Exercise + Verify
    expect(servo.is_moving());
  };

  "a status packet that arrives in pieces is read whole"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    b.servo.set_u16(36, 512);
    bytes reply;
    bool delivered = false;
    b.serial.respond = [&b, &reply](bytes const& p_packet) {
      reply = *b.servo.answer(p_packet);
      b.serial.receive({ reply.begin(), reply.begin() + 3 });
    };
    waiter.on_sleep = [&b, &reply, &delivered]() {
      if (not delivered) {
        b.serial.receive({ reply.begin() + 3, reply.end() });
        delivered = true;
      }
    };

    // Exercise
    auto const position = servo.position();

    // Verify
    expect(that % 150'000'000 == position.numerical_value_in(position.unit));
    expect(that % 1 == waiter.sleeps);
  };

  "ping() reports whether a servo answers"_test = []() {
    // Setup
    bench b;

    // Exercise + Verify
    expect(b.bus.ping(1));
    expect(bytes{ 0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB } == b.serial.writes[0]);
    expect(not b.bus.ping(2));
    expect(throws<hal::argument_out_of_domain>(
      [&b]() { std::ignore = b.bus.ping(254); }));
  };

  "read() and write() reject data that doesn't fit a packet"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    std::array<hal::byte, 254> data{};
    auto const sent = b.serial.sent.size();

    // Exercise + Verify
    expect(throws<hal::message_size>([&]() { servo.read(0, data); }));
    expect(throws<hal::message_size>(
      [&]() { servo.write(0, std::span(data).first<253>()); }));
    expect(throws<hal::message_size>(
      [&]() { servo.queue_write(0, std::span(data).first<253>()); }));
    expect(that % sent == b.serial.sent.size());
  };
}

void velocity_servo_test()
{
  using namespace boost::ut;
  using velocity_servo = dynamixel::servo::velocity_servo;

  "velocity_servo() sets the speed, then turns the torque on"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    b.serial.writes.clear();

    // Exercise
    velocity_servo wrist(servo, { .velocity = 60 * rev / min });

    // Verify: 60 rpm is 541 steps of 0.111 rpm, 0x021D
    expect(that % 3 == b.serial.writes.size());
    expect(packet(1, write_instruction, { 32, 0x1D, 0x02 }) ==
           b.serial.writes[0]);
    expect(packet(1, read_instruction, { 34, 2 }) == b.serial.writes[1]);
    expect(packet(1, write_instruction, { 24, 1 }) == b.serial.writes[2]);
  };

  "velocity_servo() can leave the torque as it is"_test = []() {
    for (hal::byte const torque : { 0, 1 }) {
      // Setup
      bench b;
      b.servo.table[24] = torque;
      dynamixel::servo servo(b.bus, 1);
      b.serial.writes.clear();

      // Exercise
      velocity_servo wrist(servo,
                           { .velocity = 60 * rev / min },
                           velocity_servo::torque::unchanged);

      // Verify: only the speed was sent
      expect(that % 1 == b.serial.writes.size());
      expect(that % 541 == b.servo.u16_at(32));
      expect(that % torque == b.servo.table[24]);

      // Exercise
      wrist.enable(true);

      // Verify
      expect(that % 1 == b.servo.table[24]);
    }
  };

  "velocity_servo::enable(true) restores the last torque limit"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    velocity_servo wrist(servo, { .velocity = 60 * rev / min });
    servo.torque_limit(hal::upercent16(32'768));
    // An overload sets the torque limit to 0
    b.servo.set_u16(34, 0);

    // Exercise
    wrist.enable(true);

    // Verify
    expect(that % 512 == b.servo.u16_at(34));
    expect(that % 1 == b.servo.table[24]);
  };

  "velocity_servo::enable(true) restores the maximum torque"_test = []() {
    // Setup: the application never set a limit
    bench b;
    b.servo.set_u16(14, 800);
    dynamixel::servo servo(b.bus, 1);
    b.servo.set_u16(34, 0);

    // Exercise: the constructor turns the torque on too
    velocity_servo wrist(servo, { .velocity = 60 * rev / min });

    // Verify
    expect(that % 800 == b.servo.u16_at(34));
    expect(that % 1 == b.servo.table[24]);
  };

  "velocity_servo::enable(true) keeps a torque limit above 0"_test = []() {
    // Setup: a limit this object didn't set, as after a microcontroller reset
    bench b;
    b.servo.set_u16(34, 300);
    dynamixel::servo servo(b.bus, 1);

    // Exercise
    velocity_servo wrist(servo, { .velocity = 60 * rev / min });

    // Verify
    expect(that % 300 == b.servo.u16_at(34));
  };

  "velocity_servo::enable() turns the torque on and off"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    velocity_servo wrist(servo, { .velocity = 60 * rev / min });

    // Exercise + Verify
    wrist.enable(false);
    expect(that % 0 == b.servo.table[24]);
    wrist.enable(true);
    expect(that % 1 == b.servo.table[24]);
  };

  "velocity_servo::position() moves within position_range()"_test = []() {
    // Setup
    bench b(64, 205, 819);
    dynamixel::servo servo(b.bus, 1);
    velocity_servo wrist(servo, { .velocity = 60 * rev / min });

    // Exercise + Verify
    wrist.position(150 * deg);
    expect(that % 512 == b.servo.u16_at(30));
    wrist.position(300 * deg);
    expect(that % 819 == b.servo.u16_at(30));

    auto const range = wrist.position_range();
    expect(servo.angle_limits().min == range.min);
    expect(servo.angle_limits().max == range.max);
  };

  "velocity_servo reads the position, speed and moving flag"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    velocity_servo wrist(servo, { .velocity = 60 * rev / min });
    b.servo.set_u16(36, 512);
    // 100 steps clockwise
    b.servo.set_u16(38, 1'024 + 100);
    b.servo.table[46] = 1;

    // Exercise
    hal::velocity_servo& interface = wrist;
    auto const position = interface.position();
    auto const velocity = interface.status().velocity;

    // Verify
    expect(that % 150'000'000 == position.numerical_value_in(position.unit));
    expect(that % -66'600'000 == velocity.numerical_value_in(velocity.unit));
    expect(interface.is_moving());
  };

  "velocity_servo::configure() saturates at velocity_range()"_test = []() {
    // Setup
    bench rx;
    dynamixel::servo rx_servo(rx.bus, 1);
    velocity_servo rx_wrist(rx_servo, { .velocity = 60 * rev / min });
    bench mx(310, 0, 4'095);
    dynamixel::servo mx_servo(mx.bus, 1);
    velocity_servo mx_wrist(mx_servo, { .velocity = 60 * rev / min });

    // Exercise
    auto const rx_max = rx_wrist.velocity_range().max;
    auto const mx_max = mx_wrist.velocity_range().max;
    mx_wrist.configure({ .velocity = mx_max });
    auto const at_max = mx.servo.u16_at(32);
    mx_wrist.configure({ .velocity = mx_max * 2 });

    // Verify: 1,023 steps of 0.111 and 0.114 rpm
    expect(that % 681'318'000 == rx_max.numerical_value_in(rx_max.unit));
    expect(that % 699'732'000 == mx_max.numerical_value_in(mx_max.unit));
    expect(that % 1'023 == at_max);
    expect(that % 1'023 == mx.servo.u16_at(32));
  };

  "velocity_servo() passes on a servo's silence as timed_out"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    b.serial.respond = nullptr;

    // Exercise + Verify
    expect(throws<hal::timed_out>([&servo]() {
      velocity_servo wrist(servo, { .velocity = 60 * rev / min });
    }));
  };
}

void sensor_test()
{
  using namespace boost::ut;

  "rotation_sensor reads RX-64 steps over 5/6 of a turn"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    dynamixel::servo::rotation_sensor sensor(servo);
    b.servo.set_u16(36, 512);

    // Exercise
    auto const count = sensor.read();
    auto const scale = sensor.scale();

    // Verify: 512 steps are 150 degrees, 5/12 of a turn
    expect(that % 512 == count);
    expect(that % 6'144 == scale.counts);
    expect(that % 5 == scale.revolutions);
    expect(that % (5 * scale.counts) == (12 * count * scale.revolutions));
  };

  "rotation_sensor reads MX-64 steps over a turn"_test = []() {
    // Setup
    bench b(310, 0, 4'095);
    dynamixel::servo servo(b.bus, 1);
    dynamixel::servo::rotation_sensor sensor(servo);
    b.servo.set_u16(36, 4'095);

    // Exercise
    auto const count = sensor.read();
    auto const scale = sensor.scale();

    // Verify
    expect(that % 4'095 == count);
    expect(that % 4'096 == scale.counts);
    expect(that % 1 == scale.revolutions);
  };

  "angular_velocity_sensor reads the present speed"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    dynamixel::servo::angular_velocity_sensor sensor(servo);
    // 100 steps clockwise
    b.servo.set_u16(38, 1'024 + 100);

    // Exercise
    auto const speed = sensor.read();

    // Verify
    expect(that % -66'600'000 == speed.numerical_value_in(speed.unit));
  };

  "temperature_sensor reads whole degrees Celsius"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    dynamixel::servo::temperature_sensor sensor(servo);
    b.servo.table[43] = 36;

    // Exercise
    auto const temperature = sensor.read();

    // Verify: 273.15 K + 36 K
    expect(that % 309'150'000'000 ==
           temperature.numerical_value_in(temperature.unit));
  };

  "volt_sensor reads steps of 0.1 V"_test = []() {
    // Setup
    bench b;
    dynamixel::servo servo(b.bus, 1);
    dynamixel::servo::volt_sensor sensor(servo);
    b.servo.table[42] = 148;

    // Exercise
    auto const voltage = sensor.read();

    // Verify
    expect(that % 14'800'000 == voltage.numerical_value_in(voltage.unit));
  };
}
}  // namespace

int main()
{
  hal::set_waiter_provider(provide_waiter);
  dynamixel_test();
  velocity_servo_test();
  sensor_test();
}
