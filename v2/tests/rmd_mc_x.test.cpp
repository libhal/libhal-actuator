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
using hal::actuator::rmd_mc_x;
using mp_units::angular::unit_symbols::deg;
using mp_units::angular::unit_symbols::rev;
using mp_units::si::unit_symbols::Hz;
using mp_units::si::unit_symbols::min;
using mp_units::si::unit_symbols::s;

constexpr hal::u32 motor_1 = 0x241;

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

/// Stands in for the receive interrupt: deliver() runs the subscriber's
/// callback if the message passes its filter.
class fake_interrupt final : public hal::can_interrupt
{
public:
  void deliver(hal::can_message const& p_message)
  {
    if ((m_callback != nullptr) and m_filter.matches(p_message)) {
      m_callback->callback(p_message);
    }
  }

private:
  void driver_on_receive(hal::can_receive_callback& p_callback,
                         hal::can_receive_filter p_filter) override
  {
    if (m_callback != nullptr) {
      throw hal::subscription_busy(this);
    }
    m_callback = &p_callback;
    m_filter = p_filter;
  }
  void driver_clear_receive() noexcept override
  {
    m_callback = nullptr;
  }

  hal::can_receive_callback* m_callback = nullptr;
  hal::can_receive_filter m_filter{};
};

/// Records sent frames. While `echo` is set, the motor answers each frame at
/// once from its reply ID, starting with the same command byte. `respond`, if
/// set, can fill in the reply's data.
class fake_transceiver final : public hal::can_transceiver
{
public:
  explicit fake_transceiver(fake_interrupt& p_interrupt)
    : m_interrupt(&p_interrupt)
  {
  }

  std::vector<hal::can_message> sent;
  bool echo = true;
  std::function<void(std::array<hal::byte, 8>&)> respond;

private:
  hal::hertz driver_baud_rate() override
  {
    return 1'000'000 * Hz;
  }
  void driver_send(hal::can_message const& p_message) override
  {
    sent.push_back(p_message);
    if (echo) {
      auto reply = p_message;
      reply.id = p_message.id + 0x100;
      if (respond) {
        respond(reply.payload);
      }
      m_interrupt->deliver(reply);
    }
  }
  hal::circular_span<hal::can_message const> driver_receive_buffer() override
  {
    return m_buffer;
  }
  hal::usize driver_receive_count() override
  {
    return 0;
  }

  fake_interrupt* m_interrupt;
  std::array<hal::can_message const, 1> m_buffer{};
};

/// The calling context's waiter. block_for() runs `on_block` if set, which
/// can deliver a reply like an interrupt would. Otherwise the whole timeout
/// passes on the clock.
class fake_waiter final : public hal::blocking_waiter
{
public:
  fake_clock* clock = nullptr;
  std::function<void()> on_block;
  int blocks = 0;

private:
  void driver_notify() noexcept override
  {
    m_notified = true;
  }
  void driver_block() override
  {
  }
  time_point driver_now() override
  {
    return time_point{};
  }
  bool driver_block_until(time_point p_deadline) override
  {
    blocks++;
    if (on_block) {
      on_block();
    } else if (clock != nullptr) {
      clock->ticks +=
        static_cast<hal::u64>(std::chrono::ceil<std::chrono::microseconds>(
                                p_deadline.time_since_epoch())
                                .count());
    }
    return std::exchange(m_notified, false);
  }
  void driver_sleep_for(hal::time_duration) override
  {
  }
  void driver_clear() noexcept override
  {
    m_notified = false;
  }

  bool m_notified = false;
};

fake_waiter waiter;

hal::blocking_waiter& provide_waiter()
{
  return waiter;
}

hal::can_message reply(std::array<hal::byte, 8> p_payload,
                       hal::u32 p_id = motor_1)
{
  return { .id = p_id, .length = 8, .payload = p_payload };
}

std::array<hal::byte, 8> bytes_of(hal::can_message const& p_message)
{
  return p_message.payload;
}

/// Records the last setting of a mask filter
class fake_mask_filter final : public hal::can_mask_filter
{
public:
  std::optional<hal::can_mask> allowed;
  int calls = 0;

private:
  void driver_allow(std::optional<hal::can_mask> p_allowed) override
  {
    allowed = p_allowed;
    calls++;
  }
};

/// A bus with one motor and everything the driver needs
struct bench
{
  fake_clock clock;
  fake_interrupt interrupt;
  fake_transceiver transceiver{ interrupt };
  fake_mask_filter filter;
  hal::no_op_lock lock;

  bench()
  {
    waiter.clock = &clock;
    waiter.on_block = nullptr;
    waiter.blocks = 0;
  }
};

void rmd_mc_x_test()
{
  using namespace boost::ut;
  using bytes = std::array<hal::byte, 8>;

  "rmd_mc_x() reads status 1 and waits for the reply"_test = []() {
    // Setup
    bench b;

    // Exercise
    rmd_mc_x mc_x(
      b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 1 });

    // Verify
    expect(that % 1 == b.transceiver.sent.size());
    expect(that % 0x141 == b.transceiver.sent[0].id);
    expect(that % 8 == b.transceiver.sent[0].length);
    expect(bytes{ 0x9A, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[0]));
    expect(that % 1 == mc_x.feedback().replies);
  };

  "rmd_mc_x() sets the filter to the motor's reply ID once"_test = []() {
    // Setup
    bench b;

    // Exercise
    rmd_mc_x mc_x(
      b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 5 });
    mc_x.velocity(0 * deg / s);

    // Verify
    expect(that % 0x145 == b.transceiver.sent[0].id);
    expect(that % 1 == b.filter.calls);
    expect(b.filter.allowed == hal::can_mask{ .id = 0x245, .mask = 0x7FF });
  };

  "rmd_mc_x() rejects IDs outside 1 to 32"_test = []() {
    // Setup
    bench b;

    // Exercise + Verify
    expect(throws<hal::argument_out_of_domain>([&b]() {
      rmd_mc_x mc_x(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 0 });
    }));
    expect(throws<hal::argument_out_of_domain>([&b]() {
      rmd_mc_x mc_x(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 33 });
    }));
    expect(that % 0 == b.transceiver.sent.size());
    // Each failed constructor gave the interrupt back.
    expect(nothrow([&b]() {
      rmd_mc_x mc_x(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 32 });
    }));
  };

  "rmd_mc_x() throws timed_out when the motor doesn't answer"_test = []() {
    // Setup
    bench b;
    b.transceiver.echo = false;

    // Exercise + Verify
    expect(throws<hal::timed_out>([&b]() {
      rmd_mc_x mc_x(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 1 });
    }));
    expect(that % 1 == b.transceiver.sent.size());
    // 10 ms passed, and not much more.
    expect(that % b.clock.ticks >= 10'000);
    expect(that % b.clock.ticks <= 10'002);
  };

  "velocity() sends the speed in 0.01 dps steps"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});

    // Exercise
    // 1 rpm is 6 dps, or 600 steps.
    mc_x.velocity(1 * rev / min);
    mc_x.velocity(-6 * deg / s);

    // Verify
    expect(that % 3 == b.transceiver.sent.size());
    expect(bytes{ 0xA2, 0, 0, 0, 0x58, 0x02, 0, 0 } ==
           bytes_of(b.transceiver.sent[1]));
    expect(bytes{ 0xA2, 0, 0, 0, 0xA8, 0xFD, 0xFF, 0xFF } ==
           bytes_of(b.transceiver.sent[2]));
  };

  "position() sends 0.01 degree steps and a whole-dps speed limit"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});

    // Exercise
    mc_x.position(1 * rev, 1 * rev / min);
    // The speed limit's sign doesn't matter.
    mc_x.position(-90 * deg, -6 * deg / s);

    // Verify
    expect(that % 3 == b.transceiver.sent.size());
    // 36,000 steps at up to 6 dps
    expect(bytes{ 0xA4, 0, 0x06, 0x00, 0xA0, 0x8C, 0x00, 0x00 } ==
           bytes_of(b.transceiver.sent[1]));
    // -9,000 steps at up to 6 dps
    expect(bytes{ 0xA4, 0, 0x06, 0x00, 0xD8, 0xDC, 0xFF, 0xFF } ==
           bytes_of(b.transceiver.sent[2]));
  };

  "commands round to the nearest step"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    using hal::microdegrees;
    using hal::microdegrees_per_second;

    // Exercise
    // 0.014 dps rounds down to 1 step, 0.016 dps up to 2 steps.
    mc_x.velocity({ 14'000, microdegrees_per_second::unit });
    mc_x.velocity({ 16'000, microdegrees_per_second::unit });
    // -0.016 degrees is -2 steps; 1.6 dps rounds to 2 dps.
    mc_x.position({ -16'000, microdegrees::unit },
                  { 1'600'000, microdegrees_per_second::unit });

    // Verify
    expect(bytes{ 0xA2, 0, 0, 0, 0x01, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[1]));
    expect(bytes{ 0xA2, 0, 0, 0, 0x02, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[2]));
    expect(bytes{ 0xA4, 0, 0x02, 0x00, 0xFE, 0xFF, 0xFF, 0xFF } ==
           bytes_of(b.transceiver.sent[3]));
  };

  "commands clamp to what their fields hold"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});

    // Exercise
    mc_x.velocity(-100'000'000 * deg / s);
    mc_x.position(100'000'000 * deg, 100'000 * deg / s);

    // Verify
    expect(bytes{ 0xA2, 0, 0, 0, 0x00, 0x00, 0x00, 0x80 } ==
           bytes_of(b.transceiver.sent[1]));
    expect(bytes{ 0xA4, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x7F } ==
           bytes_of(b.transceiver.sent[2]));
  };

  "velocity() returns without waiting for its own reply"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;

    // Exercise
    mc_x.velocity(1 * rev / min);

    // Verify
    expect(that % 2 == b.transceiver.sent.size());
    expect(that % 0 == waiter.blocks);
    expect(that % 0 == b.clock.ticks);
  };

  "the next command waits for the last reply"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;
    mc_x.velocity(1 * rev / min);
    // The reply arrives while the next command waits.
    waiter.on_block = [&b]() {
      b.clock.ticks += 400;
      b.interrupt.deliver(reply({ 0xA2, 25, 0, 0, 0, 0, 0, 0 }));
    };

    // Exercise
    mc_x.velocity(2 * rev / min);

    // Verify
    expect(that % 1 == waiter.blocks);
    expect(that % 3 == b.transceiver.sent.size());
    expect(that % 25 == mc_x.feedback().raw_temperature());
  };

  "a missing reply makes the next command throw, then frees it"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;
    mc_x.velocity(1 * rev / min);

    // Exercise + Verify
    expect(throws<hal::timed_out>(
      [&mc_x]() { mc_x.position(1 * rev, 1 * rev / min); }));
    // The position command wasn't sent.
    expect(that % 2 == b.transceiver.sent.size());
    expect(that % b.clock.ticks >= 10'000);

    // The call after it sends again.
    expect(nothrow([&mc_x]() { mc_x.velocity(3 * rev / min); }));
    expect(that % 3 == b.transceiver.sent.size());
  };

  "a reply to some other command doesn't end the wait"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;
    mc_x.velocity(1 * rev / min);
    int calls = 0;
    waiter.on_block = [&b, &calls]() {
      calls++;
      if (calls == 1) {
        // A late reply to a position command
        b.interrupt.deliver(reply({ 0xA4, 0, 0, 0, 0, 0, 0, 0 }));
      } else {
        b.interrupt.deliver(reply({ 0xA2, 0, 0, 0, 0, 0, 0, 0 }));
      }
    };

    // Exercise
    mc_x.velocity(2 * rev / min);

    // Verify
    expect(that % 2 == calls);
    expect(that % 3 == b.transceiver.sent.size());
  };

  "request() waits for its reply and decodes status 2"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.respond = [](bytes& p_reply) {
      // 40 °C, -1.5 A, 720 dps, -90 degrees
      p_reply = { 0x9C, 40, 0x6A, 0xFF, 0xD0, 0x02, 0xA6, 0xFF };
    };

    // Exercise
    mc_x.request(rmd_mc_x::read::status_2);
    auto const feedback = mc_x.feedback();

    // Verify
    expect(bytes{ 0x9C, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[1]));
    expect(that % 2 == feedback.replies);
    expect(that % 40 == feedback.raw_temperature());
    expect(that % -150 == feedback.raw_torque_current());
    expect(that % 720 == feedback.raw_speed());
    expect(that % -90 == feedback.raw_angle());
    expect(that % -1'500'000 == feedback.torque_current().numerical_value_in(
                                  hal::microamperes::unit));
    expect(720 * deg / s == feedback.speed());
    expect(-90 * deg == feedback.angle());
    // 40 °C is 313.15 K.
    expect(that % 313'150'000'000 ==
           feedback.temperature().numerical_value_in(hal::nanokelvin::unit));
  };

  "request() decodes status 1 and its error flags"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.respond = [](bytes& p_reply) {
      // 35 °C, brake released, 48.0 V, low voltage and over temperature
      p_reply = { 0x9A, 35, 0, 1, 0xE0, 0x01, 0x04, 0x10 };
    };

    // Exercise
    mc_x.request(rmd_mc_x::read::status_1);
    auto const feedback = mc_x.feedback();

    // Verify
    expect(that % 35 == feedback.raw_temperature());
    expect(feedback.brake_released());
    expect(that % 480 == feedback.raw_voltage());
    expect(that % 48'000'000 ==
           feedback.voltage().numerical_value_in(hal::microvolts::unit));
    expect(that % 0x1004 == feedback.error_state());
    expect(feedback.low_voltage());
    expect(feedback.over_temperature());
    expect(not feedback.stalled());
    expect(not feedback.over_voltage());
    expect(not feedback.over_current());
    expect(not feedback.power_overrun());
    expect(not feedback.over_speed());
    expect(not feedback.encoder_calibration_error());
  };

  "each error flag reads its own bit"_test = []() {
    // Setup
    rmd_mc_x::feedback_t feedback;
    auto const flags_for = [&feedback](hal::u16 p_bits) {
      feedback.status_1_reply[5] = static_cast<hal::byte>(p_bits);
      feedback.status_1_reply[6] = static_cast<hal::byte>(p_bits >> 8U);
      return std::array{
        feedback.stalled(),          feedback.low_voltage(),
        feedback.over_voltage(),     feedback.over_current(),
        feedback.power_overrun(),    feedback.over_speed(),
        feedback.over_temperature(), feedback.encoder_calibration_error(),
      };
    };
    constexpr std::array<hal::u16, 8> bits = {
      0x0002, 0x0004, 0x0008, 0x0010, 0x0040, 0x0100, 0x1000, 0x2000,
    };

    for (std::size_t i = 0; i < bits.size(); i++) {
      // Exercise
      auto const flags = flags_for(bits[i]);

      // Verify
      for (std::size_t j = 0; j < flags.size(); j++) {
        expect((i == j) == flags[j]);
      }
    }
  };

  "temperature() comes from the latest status reply"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply[1] = (p_reply[0] == 0x9A) ? 35 : 40;
    };

    // Exercise
    mc_x.request(rmd_mc_x::read::status_2);
    auto const from_status_2 = mc_x.feedback().raw_temperature();
    mc_x.request(rmd_mc_x::read::status_1);
    auto const from_status_1 = mc_x.feedback().raw_temperature();
    mc_x.position(0 * deg, 1 * deg / s);
    auto const from_position = mc_x.feedback().raw_temperature();

    // Verify
    expect(that % 40 == from_status_2);
    expect(that % 35 == from_status_1);
    expect(that % 40 == from_position);
  };

  "request() decodes the multi-turn angle"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.respond = [](bytes& p_reply) {
      // -360 degrees
      p_reply = { 0x92, 0, 0, 0, 0x60, 0x73, 0xFF, 0xFF };
    };

    // Exercise
    mc_x.request(rmd_mc_x::read::multi_turn_angle);

    // Verify
    expect(bytes{ 0x92, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[1]));
    expect(that % -36'000 == mc_x.feedback().raw_multi_turn_angle());
    expect(-360 * deg == mc_x.feedback().multi_turn_angle());
  };

  "system_control() sends the command and waits for its reply"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.respond = [](bytes& p_reply) { p_reply[1] = 99; };

    // Exercise
    mc_x.system_control(rmd_mc_x::system::stop);
    mc_x.system_control(rmd_mc_x::system::off);

    // Verify
    expect(bytes{ 0x81, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[1]));
    expect(bytes{ 0x80, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[2]));
    expect(that % 3 == mc_x.feedback().replies);
    // The replies carry no data to keep.
    expect(that % 0 == mc_x.feedback().raw_temperature());
  };

  "replies from other motors and odd frames are ignored"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    auto const before = mc_x.feedback().replies;
    auto short_frame = reply({ 0x9C, 99, 0, 0, 0, 0, 0, 0 });
    short_frame.length = 4;
    auto remote = reply({ 0x9C, 99, 0, 0, 0, 0, 0, 0 });
    remote.remote_request = true;

    // Exercise
    b.interrupt.deliver(reply({ 0x9C, 99, 0, 0, 0, 0, 0, 0 }, 0x242));
    b.interrupt.deliver(short_frame);
    b.interrupt.deliver(remote);

    // Verify
    expect(that % before == mc_x.feedback().replies);
    expect(that % 0 == mc_x.feedback().raw_temperature());
  };

  "the subscription ends with the driver"_test = []() {
    // Setup
    bench b;

    // Exercise + Verify
    {
      rmd_mc_x first(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    }
    expect(nothrow([&b]() {
      rmd_mc_x second(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    }));
  };
}

void velocity_servo_test()
{
  using namespace boost::ut;
  using bytes = std::array<hal::byte, 8>;
  using servo = rmd_mc_x::velocity_servo;

  "velocity_servo moves at the configured speed"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    servo motor(mc_x, { .velocity = 60 * deg / s });

    // Exercise
    motor.position(180 * deg);
    motor.configure({ .velocity = -120 * deg / s });
    motor.position(-180 * deg);

    // Verify
    // 180 degrees is 18,000 = 0x4650 steps; 60 dps is 0x3C
    expect(that % 3 == b.transceiver.sent.size());
    expect(bytes{ 0xA4, 0, 0x3C, 0x00, 0x50, 0x46, 0x00, 0x00 } ==
           bytes_of(b.transceiver.sent[1]));
    // 120 dps is 0x78, the sign ignored
    expect(bytes{ 0xA4, 0, 0x78, 0x00, 0xB0, 0xB9, 0xFF, 0xFF } ==
           bytes_of(b.transceiver.sent[2]));
  };

  "velocity_servo ranges follow the protocol"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    servo motor(mc_x, { .velocity = 60 * deg / s });

    // Exercise
    auto const velocity = motor.velocity_range();
    auto const position = motor.position_range();

    // Verify
    using hal::microdegrees;
    using hal::microdegrees_per_second;
    // The largest speed limit, 65,535 dps
    constexpr hal::i64 max_speed =
      hal::i64{ std::numeric_limits<hal::u16>::max() } * 1'000'000;
    // The largest and smallest positions, in 0.01 degree steps
    constexpr hal::i64 max_position =
      hal::i64{ std::numeric_limits<hal::i32>::max() } * 10'000;
    constexpr hal::i64 min_position =
      hal::i64{ std::numeric_limits<hal::i32>::min() } * 10'000;
    expect(velocity.max ==
           microdegrees_per_second{ max_speed, microdegrees_per_second::unit });
    expect(position.max == microdegrees{ max_position, microdegrees::unit });
    expect(position.min == microdegrees{ min_position, microdegrees::unit });
  };

  "velocity_servo saturates speeds above its range"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    servo motor(mc_x, { .velocity = 60 * deg / s });
    // The range's max: the largest speed limit, 65,535 dps
    constexpr hal::i64 max_speed =
      hal::i64{ std::numeric_limits<hal::u16>::max() } * 1'000'000;
    servo fast(
      mc_x,
      { .velocity = { -(max_speed + 1), hal::microdegrees_per_second::unit } });

    // Exercise
    motor.configure(
      { .velocity = { max_speed + 1, hal::microdegrees_per_second::unit } });
    motor.position(0 * deg);
    auto const above = bytes_of(b.transceiver.sent.back());
    motor.configure({ .velocity = { std::numeric_limits<hal::i64>::min(),
                                    hal::microdegrees_per_second::unit } });
    motor.position(0 * deg);
    auto const lowest = bytes_of(b.transceiver.sent.back());
    fast.position(0 * deg);
    auto const constructed = bytes_of(b.transceiver.sent.back());

    // Verify
    // Every one carries the largest speed limit, 0xFFFF
    expect(bytes{ 0xA4, 0, 0xFF, 0xFF, 0, 0, 0, 0 } == above);
    expect(bytes{ 0xA4, 0, 0xFF, 0xFF, 0, 0, 0, 0 } == lowest);
    expect(bytes{ 0xA4, 0, 0xFF, 0xFF, 0, 0, 0, 0 } == constructed);
  };

  "velocity_servo reads the position"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    servo motor(mc_x, { .velocity = 60 * deg / s });
    // -54,000 steps = -1.5 turns
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply = { 0x92, 0, 0, 0, 0x10, 0x2D, 0xFF, 0xFF };
    };

    // Exercise
    auto const position = motor.position();

    // Verify
    expect(that % 0x92 == b.transceiver.sent.back().payload[0]);
    expect(-540 * deg == position);
  };

  "velocity_servo reads the speed"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    servo motor(mc_x, { .velocity = 60 * deg / s });
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply = { 0x9C, 30, 0, 0, 0xC4, 0xFF, 0, 0 };
    };

    // Exercise
    auto const status = motor.status();
    auto const moving = motor.is_moving();

    // Verify
    expect(that % 0x9C == b.transceiver.sent.back().payload[0]);
    expect(-60 * deg / s == status.velocity);
    expect(moving);

    // Setup
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply = { 0x9C, 30, 0, 0, 0, 0, 0, 0 };
    };

    // Exercise + Verify
    expect(not motor.is_moving());
  };

  "velocity_servo enable(false) turns the motor off"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    servo motor(mc_x, { .velocity = 60 * deg / s });

    // Exercise
    motor.enable(false);
    motor.enable(true);

    // Verify
    // enable(true) sends nothing: the next position() runs the motor.
    expect(that % 2 == b.transceiver.sent.size());
    expect(bytes{ 0x80, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[1]));
  };
}

void motor_test()
{
  using namespace boost::ut;
  using bytes = std::array<hal::byte, 8>;

  // The speed command's 0.01 dps value, from bytes 4 to 7
  auto const speed_of = [](hal::can_message const& p_message) {
    auto const& data = p_message.payload;
    return static_cast<hal::i32>(
      hal::u32{ data[4] } | (hal::u32{ data[5] } << 8U) |
      (hal::u32{ data[6] } << 16U) | (hal::u32{ data[7] } << 24U));
  };

  "motor power is a speed command scaled by the max speed"_test =
    [&speed_of]() {
      // Setup
      bench b;
      rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
      rmd_mc_x::motor motor(mc_x, 60 * deg / s);

      // Exercise
      motor.power(1.0f);
      motor.power(-0.5f);
      motor.power(0.0f);

      // Verify
      // 60 dps * 100 steps per dps = 6,000 = 0x1770
      expect(that % 4 == b.transceiver.sent.size());
      expect(bytes{ 0xA2, 0, 0, 0, 0x70, 0x17, 0x00, 0x00 } ==
             bytes_of(b.transceiver.sent[1]));
      // -0.5 is -16,384 / 32,767, a hair past half: -3,000.09 steps
      expect(that % -3'000 == speed_of(b.transceiver.sent[2]));
      expect(that % 0 == speed_of(b.transceiver.sent[3]));
    };

  "motor treats the most negative power as -100%"_test = [&speed_of]() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::motor motor(mc_x, 60 * deg / s);

    // Exercise
    motor.power(hal::spercent16(std::numeric_limits<hal::i16>::min()));

    // Verify
    expect(that % -6'000 == speed_of(b.transceiver.sent.back()));
  };

  "motor ignores the max speed's sign"_test = [&speed_of]() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::motor motor(mc_x, -60 * deg / s);

    // Exercise
    motor.power(1.0f);

    // Verify
    expect(that % 6'000 == speed_of(b.transceiver.sent.back()));
  };

  "motor saturates at the protocol's limits"_test = [&speed_of]() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::motor motor(mc_x,
                          { std::numeric_limits<hal::i64>::min(),
                            hal::microdegrees_per_second::unit });

    // Exercise
    motor.power(1.0f);
    motor.power(-1.0f);

    // Verify
    expect(that % std::numeric_limits<hal::i32>::max() ==
           speed_of(b.transceiver.sent[1]));
    expect(that % std::numeric_limits<hal::i32>::min() ==
           speed_of(b.transceiver.sent[2]));
  };
}

void velocity_motor_test()
{
  using namespace boost::ut;
  using bytes = std::array<hal::byte, 8>;

  // The speed command's 0.01 dps value, from bytes 4 to 7
  auto const speed_of = [](hal::can_message const& p_message) {
    auto const& data = p_message.payload;
    return static_cast<hal::i32>(
      hal::u32{ data[4] } | (hal::u32{ data[5] } << 8U) |
      (hal::u32{ data[6] } << 16U) | (hal::u32{ data[7] } << 24U));
  };

  "velocity_motor sends a speed command"_test = [&speed_of]() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::velocity_motor motor(mc_x, 120 * deg / s);

    // Exercise
    motor.velocity(60 * deg / s);
    motor.velocity(-30 * deg / s);

    // Verify
    // 60 dps * 100 steps per dps = 6,000 = 0x1770
    expect(that % 3 == b.transceiver.sent.size());
    expect(bytes{ 0xA2, 0, 0, 0, 0x70, 0x17, 0x00, 0x00 } ==
           bytes_of(b.transceiver.sent[1]));
    expect(that % -3'000 == speed_of(b.transceiver.sent[2]));
  };

  "velocity_motor saturates at its max velocity"_test = [&speed_of]() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::velocity_motor motor(mc_x, -60 * deg / s);

    // Exercise
    motor.velocity(1'000 * deg / s);
    auto const forward = speed_of(b.transceiver.sent.back());
    motor.velocity(-1'000 * deg / s);
    auto const backward = speed_of(b.transceiver.sent.back());

    // Verify: the max velocity's sign is ignored
    expect(60 * deg / s == motor.velocity_range().max);
    expect(that % 6'000 == forward);
    expect(that % -6'000 == backward);
  };

  "velocity_motor range stops at what a speed command can carry"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});

    // Exercise
    rmd_mc_x::velocity_motor motor(mc_x, hal::i64{ 1'000'000'000 } * deg / s);
    auto const max = motor.velocity_range().max;

    // Verify: 2,147,483,647 steps of 10,000 udps
    expect(that % 21'474'836'470'000 ==
           max.numerical_value_in(hal::microdegrees_per_second::unit));
  };

  "velocity_motor reads the speed"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::velocity_motor motor(mc_x, 120 * deg / s);
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply = { 0x9C, 30, 0, 0, 0xC4, 0xFF, 0, 0 };
    };

    // Exercise
    auto const status = motor.status();

    // Verify
    expect(that % 0x9C == b.transceiver.sent.back().payload[0]);
    expect(-60 * deg / s == status.velocity);
  };

  "velocity_motor enable(false) turns the motor off"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::velocity_motor motor(mc_x, 60 * deg / s);

    // Exercise
    motor.enable(false);
    motor.enable(true);

    // Verify
    // enable(true) sends nothing: the next velocity() runs the motor.
    expect(that % 2 == b.transceiver.sent.size());
    expect(bytes{ 0x80, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[1]));
  };
}

void rotation_sensor_test()
{
  using namespace boost::ut;
  using bytes = std::array<hal::byte, 8>;

  "rotation_sensor reads the multi-turn angle"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::rotation_sensor sensor(mc_x);
    // -54,000 steps = -1.5 turns
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply = { 0x92, 0, 0, 0, 0x10, 0x2D, 0xFF, 0xFF };
    };

    // Exercise
    auto const count = sensor.read();
    auto const scale = sensor.scale();

    // Verify
    expect(that % 0x92 == b.transceiver.sent.back().payload[0]);
    expect(that % -54'000 == count);
    expect(that % 36'000U == scale.counts);
    expect(that % 1U == scale.revolutions);
    expect(that % -1.5f ==
           hal::to_revolutions(count, scale).numerical_value_in(rev));
  };

  "rotation_sensor scale doesn't talk to the motor"_test = []() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::rotation_sensor sensor(mc_x);
    auto const sent = b.transceiver.sent.size();

    // Exercise
    auto const scale = sensor.scale();

    // Verify
    expect(that % 36'000U == scale.counts);
    expect(that % sent == b.transceiver.sent.size());
  };
}

void sensors_test()
{
  using namespace boost::ut;
  using bytes = std::array<hal::byte, 8>;

  // Status 1: 40 C, brake engaged, 24.3 V (243 = 0xF3), no errors
  constexpr bytes status_1{ 0x9A, 40, 0, 0, 0xF3, 0x00, 0, 0 };
  // Status 2: -5 C, -1.5 A (-150 = 0xFF6A), -720 dps (0xFD30), angle 0
  constexpr bytes status_2{ 0x9C, 0xFB, 0x6A, 0xFF, 0x30, 0xFD, 0, 0 };

  "temperature_sensor reads status 1 in nanokelvin"_test = [&status_1]() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::temperature_sensor sensor(mc_x);
    b.transceiver.respond = [&status_1](bytes& p_reply) { p_reply = status_1; };

    // Exercise
    auto const temperature = sensor.read();

    // Verify
    expect(that % 0x9A == b.transceiver.sent.back().payload[0]);
    expect(that % 313'150'000'000 ==
           temperature.numerical_value_in(temperature.unit));
  };

  "volt_sensor reads status 1 in microvolts"_test = [&status_1]() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::volt_sensor sensor(mc_x);
    b.transceiver.respond = [&status_1](bytes& p_reply) { p_reply = status_1; };

    // Exercise
    auto const voltage = sensor.read();

    // Verify
    expect(that % 0x9A == b.transceiver.sent.back().payload[0]);
    // 243 steps of 0.1 V
    expect(that % 24'300'000 == voltage.numerical_value_in(voltage.unit));
  };

  "current_sensor reads status 2 in microamperes"_test = [&status_2]() {
    // Setup
    bench b;
    rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_mc_x::current_sensor sensor(mc_x);
    b.transceiver.respond = [&status_2](bytes& p_reply) { p_reply = status_2; };

    // Exercise
    auto const current = sensor.read();

    // Verify
    // -150 steps of 0.01 A
    expect(that % 0x9C == b.transceiver.sent.back().payload[0]);
    expect(that % -1'500'000 == current.numerical_value_in(current.unit));
  };

  "angular_velocity_sensor reads status 2 in microdegrees per second"_test =
    [&status_2]() {
      // Setup
      bench b;
      rmd_mc_x mc_x(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
      rmd_mc_x::angular_velocity_sensor sensor(mc_x);
      b.transceiver.respond = [&status_2](bytes& p_reply) {
        p_reply = status_2;
      };

      // Exercise
      auto const speed = sensor.read();

      // Verify
      expect(that % 0x9C == b.transceiver.sent.back().payload[0]);
      expect(that % -720'000'000 == speed.numerical_value_in(speed.unit));
    };
}
}  // namespace

int main()
{
  hal::set_waiter_provider(provide_waiter);
  rmd_mc_x_test();
  velocity_servo_test();
  motor_test();
  velocity_motor_test();
  rotation_sensor_test();
  sensors_test();
}
