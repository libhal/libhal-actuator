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
using hal::actuator::rmd_drc;
using mp_units::angular::unit_symbols::deg;
using mp_units::angular::unit_symbols::rev;
using mp_units::si::unit_symbols::Hz;
using mp_units::si::unit_symbols::min;
using mp_units::si::unit_symbols::s;

constexpr hal::u32 motor_1 = 0x141;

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
/// once with the reply its command byte gets, which `respond`, if set, can
/// fill with data.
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
      if (reply.payload[0] == 0x9B) {
        reply.payload[0] = 0x9A;
      }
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

void rmd_drc_test()
{
  using namespace boost::ut;
  using bytes = std::array<hal::byte, 8>;

  "rmd_drc() turns the motor off, then on, and waits for each reply"_test =
    []() {
      // Setup
      bench b;

      // Exercise
      rmd_drc drc(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 1 });

      // Verify
      expect(that % 2 == b.transceiver.sent.size());
      expect(that % motor_1 == b.transceiver.sent[0].id);
      expect(that % 8 == b.transceiver.sent[0].length);
      expect(bytes{ 0x80, 0, 0, 0, 0, 0, 0, 0 } ==
             bytes_of(b.transceiver.sent[0]));
      expect(bytes{ 0x88, 0, 0, 0, 0, 0, 0, 0 } ==
             bytes_of(b.transceiver.sent[1]));
      expect(that % 2 == drc.feedback().replies);
    };

  "rmd_drc() sets the filter to the motor's ID once"_test = []() {
    // Setup
    bench b;

    // Exercise
    rmd_drc drc(
      b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 5 });
    drc.velocity(0 * deg / s);

    // Verify
    expect(that % 1 == b.filter.calls);
    expect(b.filter.allowed == hal::can_mask{ .id = 0x145, .mask = 0x7FF });
  };

  "commands round to the nearest step"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    using hal::microdegrees;
    using hal::microdegrees_per_second;

    // Exercise
    // 0.014 dps rounds down to 1 step, 0.016 dps up to 2 steps.
    drc.velocity({ 14'000, microdegrees_per_second::unit });
    drc.velocity({ 16'000, microdegrees_per_second::unit });
    // -0.016 degrees is -2 steps; 1.6 dps rounds to 2 dps.
    drc.position({ -16'000, microdegrees::unit },
                 { 1'600'000, microdegrees_per_second::unit });

    // Verify
    expect(bytes{ 0xA2, 0, 0, 0, 0x01, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[2]));
    expect(bytes{ 0xA2, 0, 0, 0, 0x02, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[3]));
    expect(bytes{ 0xA4, 0, 0x02, 0x00, 0xFE, 0xFF, 0xFF, 0xFF } ==
           bytes_of(b.transceiver.sent[4]));
  };

  "rmd_drc() rejects IDs outside 1 to 32 and bad gear ratios"_test = []() {
    // Setup
    bench b;

    // Exercise + Verify
    expect(throws<hal::argument_out_of_domain>([&b]() {
      rmd_drc drc(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 0 });
    }));
    expect(throws<hal::argument_out_of_domain>([&b]() {
      rmd_drc drc(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 33 });
    }));
    expect(throws<hal::argument_out_of_domain>([&b]() {
      rmd_drc drc(b.transceiver,
                  b.interrupt,
                  b.filter,
                  b.clock,
                  b.lock,
                  { .id = 1, .gear_ratio = 0 });
    }));
    expect(that % 0 == b.transceiver.sent.size());
    // Each failed constructor gave the interrupt back.
    expect(nothrow([&b]() {
      rmd_drc drc(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 32 });
    }));
  };

  "rmd_drc() throws timed_out when the motor doesn't answer"_test = []() {
    // Setup
    bench b;
    b.transceiver.echo = false;

    // Exercise + Verify
    expect(throws<hal::timed_out>([&b]() {
      rmd_drc drc(
        b.transceiver, b.interrupt, b.filter, b.clock, b.lock, { .id = 1 });
    }));
    expect(that % 1 == b.transceiver.sent.size());
    // 10 ms passed, and not much more.
    expect(that % b.clock.ticks >= 10'000);
    expect(that % b.clock.ticks <= 10'002);
  };

  "velocity() sends the motor shaft's speed in 0.01 dps steps"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });

    // Exercise
    drc.velocity(10 * rev / min);
    drc.velocity(-10 * rev / min);

    // Verify
    // 10 rpm * 6 * 600 = 36,000 = 0x8CA0
    expect(bytes{ 0xA2, 0, 0, 0, 0xA0, 0x8C, 0x00, 0x00 } ==
           bytes_of(b.transceiver.sent[2]));
    expect(bytes{ 0xA2, 0, 0, 0, 0x60, 0x73, 0xFF, 0xFF } ==
           bytes_of(b.transceiver.sent[3]));
  };

  "velocity() saturates at the protocol's limits"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});

    // Exercise
    drc.velocity({ std::numeric_limits<hal::i64>::max(),
                   hal::microdegrees_per_second::unit });
    drc.velocity({ std::numeric_limits<hal::i64>::min(),
                   hal::microdegrees_per_second::unit });

    // Verify
    expect(bytes{ 0xA2, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0x7F } ==
           bytes_of(b.transceiver.sent[2]));
    expect(bytes{ 0xA2, 0, 0, 0, 0x00, 0x00, 0x00, 0x80 } ==
           bytes_of(b.transceiver.sent[3]));
  };

  "position() sends 0.01 degree steps and a whole-dps speed limit"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });

    // Exercise
    drc.position(180 * deg, 10 * rev / min);
    drc.position(-180 * deg, -10 * rev / min);
    drc.position(0 * deg,
                 { std::numeric_limits<hal::i64>::min(),
                   hal::microdegrees_per_second::unit });

    // Verify
    // 180 degrees * 6 * 100 = 108,000 = 0x1A5E0; 10 rpm * 6 * 6 = 360 = 0x168
    expect(bytes{ 0xA4, 0, 0x68, 0x01, 0xE0, 0xA5, 0x01, 0x00 } ==
           bytes_of(b.transceiver.sent[2]));
    expect(bytes{ 0xA4, 0, 0x68, 0x01, 0x20, 0x5A, 0xFE, 0xFF } ==
           bytes_of(b.transceiver.sent[3]));
    expect(bytes{ 0xA4, 0, 0xFF, 0xFF, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[4]));
  };

  "velocity() returns without waiting for its own reply"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;

    // Exercise
    drc.velocity(1 * rev / min);

    // Verify
    expect(that % 3 == b.transceiver.sent.size());
    expect(that % 0 == waiter.blocks);
    expect(that % 0 == b.clock.ticks);
  };

  "the next command waits for the last reply"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;
    drc.velocity(1 * rev / min);
    // The reply arrives while the next command waits.
    waiter.on_block = [&b]() {
      b.clock.ticks += 400;
      b.interrupt.deliver(reply({ 0xA2, 25, 0, 0, 0, 0, 0, 0 }));
    };

    // Exercise
    drc.velocity(2 * rev / min);

    // Verify
    expect(that % 1 == waiter.blocks);
    expect(that % 4 == b.transceiver.sent.size());
    expect(that % 25 == drc.feedback().raw_temperature());
  };

  "a missing reply makes the next command throw, then frees it"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;
    drc.velocity(1 * rev / min);

    // Exercise + Verify
    expect(throws<hal::timed_out>(
      [&drc]() { drc.position(1 * rev, 1 * rev / min); }));
    // The position command wasn't sent.
    expect(that % 3 == b.transceiver.sent.size());
    expect(that % b.clock.ticks >= 10'000);

    // The call after it sends again.
    expect(nothrow([&drc]() { drc.velocity(3 * rev / min); }));
    expect(that % 4 == b.transceiver.sent.size());
  };

  "a reply to some other command doesn't end the wait"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;
    drc.velocity(1 * rev / min);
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
    drc.velocity(2 * rev / min);

    // Verify
    expect(that % 2 == calls);
    expect(that % 4 == b.transceiver.sent.size());
  };

  "request() waits for its reply and decodes status 2"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;
    waiter.on_block = [&b]() {
      // 30 C, -100 current, -720 dps, encoder 16,383
      b.interrupt.deliver(
        reply({ 0x9C, 30, 0x9C, 0xFF, 0x30, 0xFD, 0xFF, 0x3F }));
    };

    // Exercise
    drc.request(rmd_drc::read::status_2);

    // Verify
    auto const feedback = drc.feedback();
    expect(that % 30 == feedback.raw_temperature());
    expect(that % -100 == feedback.raw_torque_current());
    expect(that % -720 == feedback.raw_speed());
    // The largest 14-bit value
    expect(that % ((1U << 14U) - 1U) == feedback.encoder());
  };

  "request() decodes status 1 and its error flags"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;
    waiter.on_block = [&b]() {
      // 45 C, 24.0 V, low voltage and over temperature
      b.interrupt.deliver(reply({ 0x9A, 45, 0, 0xF0, 0x00, 0, 0, 0b1001 }));
    };

    // Exercise
    drc.request(rmd_drc::read::status_1);

    // Verify
    auto const feedback = drc.feedback();
    expect(that % 45 == feedback.raw_temperature());
    expect(that % 240 == feedback.raw_voltage());
    expect(that % 0b1001 == feedback.error_state());
    expect(feedback.low_voltage());
    expect(feedback.over_temperature());
  };

  "feedback_t converts to units at the output shaft"_test = []() {
    // Setup
    using namespace mp_units::angular::unit_symbols;
    using mp_units::si::unit_symbols::s;
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    b.transceiver.echo = false;

    // Exercise
    // -36,000 steps is -360 degrees at the motor shaft
    waiter.on_block = [&b]() {
      b.interrupt.deliver(
        reply({ 0x92, 0x60, 0x73, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
    };
    drc.request(rmd_drc::read::multi_turn_angle);
    // 30 C, -100 current, -720 dps
    waiter.on_block = [&b]() {
      b.interrupt.deliver(
        reply({ 0x9C, 30, 0x9C, 0xFF, 0x30, 0xFD, 0xFF, 0x3F }));
    };
    drc.request(rmd_drc::read::status_2);
    // 24.0 V
    waiter.on_block = [&b]() {
      b.interrupt.deliver(reply({ 0x9A, 30, 0, 0xF0, 0x00, 0, 0, 0 }));
    };
    drc.request(rmd_drc::read::status_1);

    // Verify
    auto const feedback = drc.feedback();
    // Both divided by the gear ratio of 6
    expect(-60 * deg == feedback.multi_turn_angle());
    expect(-120 * deg / s == feedback.speed());
    // -100 × 33 A / 2,048 is -1,611,328.125 µA
    expect(that % -1'611'328 == feedback.torque_current().numerical_value_in(
                                  hal::microamperes::unit));
    expect(that % 24'000'000 ==
           feedback.voltage().numerical_value_in(hal::microvolts::unit));
    // 30 C is 303.15 K
    expect(that % 303'150'000'000 ==
           feedback.temperature().numerical_value_in(hal::nanokelvin::unit));
  };

  "the error flags read the right bits"_test = []() {
    rmd_drc::feedback_t feedback{};
    feedback.status_1_reply[6] = 0b0000'0100;
    expect(not feedback.low_voltage());
    expect(not feedback.over_temperature());
    feedback.status_1_reply[6] = 0b0000'1000;
    expect(not feedback.low_voltage());
    expect(feedback.over_temperature());
  };

  "the temperature comes from the later status reply"_test = []() {
    // Setup
    rmd_drc::feedback_t feedback{};
    feedback.status_1_reply[0] = 40;
    feedback.status_2_reply[0] = 35;

    // Exercise
    feedback.latest_status = 1;
    auto const from_status_1 = feedback.raw_temperature();
    feedback.latest_status = 2;
    auto const from_status_2 = feedback.raw_temperature();

    // Verify
    expect(that % 40 == from_status_1);
    expect(that % 35 == from_status_2);
  };

  "request() sign-extends the 56-bit multi-turn angle"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    b.transceiver.echo = false;
    // -36,000 steps is -360 degrees
    waiter.on_block = [&b]() {
      b.interrupt.deliver(
        reply({ 0x92, 0x60, 0x73, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }));
    };

    // Exercise
    drc.request(rmd_drc::read::multi_turn_angle);

    // Verify
    expect(that % -36'000 == drc.feedback().raw_multi_turn_angle());

    // Setup
    waiter.on_block = [&b]() {
      // The largest 56-bit value
      b.interrupt.deliver(
        reply({ 0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x7F }));
    };

    // Exercise
    drc.request(rmd_drc::read::multi_turn_angle);

    // Verify
    expect(that % static_cast<hal::i64>((hal::u64{ 1 } << 55U) - 1U) ==
           drc.feedback().raw_multi_turn_angle());
  };

  "clearing the error flags ends on the status 1 reply"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});

    // Exercise
    drc.system_control(rmd_drc::system::clear_error_flags);

    // Verify
    expect(bytes{ 0x9B, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[2]));
    expect(that % 0 == waiter.blocks);
  };

  "replies from other motors and odd frames are ignored"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    auto const before = drc.feedback().replies;
    auto short_frame = reply({ 0x9C, 99, 0, 0, 0, 0, 0, 0 });
    short_frame.length = 4;
    auto remote = reply({ 0x9C, 99, 0, 0, 0, 0, 0, 0 });
    remote.remote_request = true;

    // Exercise
    b.interrupt.deliver(reply({ 0x9C, 99, 0, 0, 0, 0, 0, 0 }, 0x142));
    b.interrupt.deliver(short_frame);
    b.interrupt.deliver(remote);

    // Verify
    expect(that % before == drc.feedback().replies);
    expect(that % 0 == drc.feedback().raw_temperature());
  };

  "the subscription ends with the driver"_test = []() {
    // Setup
    bench b;

    // Exercise + Verify
    {
      rmd_drc first(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    }
    expect(nothrow([&b]() {
      rmd_drc second(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    }));
  };
}

void velocity_servo_test()
{
  using namespace boost::ut;
  using bytes = std::array<hal::byte, 8>;
  using servo = rmd_drc::velocity_servo;

  "velocity_servo moves at the configured speed"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    servo motor(drc, { .velocity = 60 * deg / s });

    // Exercise
    motor.position(180 * deg);
    motor.configure({ .velocity = -120 * deg / s });
    motor.position(-180 * deg);

    // Verify
    // 180 degrees * 6 * 100 = 108,000 = 0x1A5E0; 60 dps * 6 = 360 = 0x168
    expect(that % 4 == b.transceiver.sent.size());
    expect(bytes{ 0xA4, 0, 0x68, 0x01, 0xE0, 0xA5, 0x01, 0x00 } ==
           bytes_of(b.transceiver.sent[2]));
    // 120 dps * 6 = 720 = 0x2D0, the sign ignored
    expect(bytes{ 0xA4, 0, 0xD0, 0x02, 0x20, 0x5A, 0xFE, 0xFF } ==
           bytes_of(b.transceiver.sent[3]));
  };

  "velocity_servo ranges follow the protocol and the gear ratio"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    servo motor(drc, { .velocity = 60 * deg / s });

    // Exercise
    auto const velocity = motor.velocity_range();
    auto const position = motor.position_range();

    // Verify
    using hal::microdegrees;
    using hal::microdegrees_per_second;
    // The largest speed limit, 65,535 dps, over the gear ratio
    constexpr hal::i64 max_speed =
      (hal::i64{ std::numeric_limits<hal::u16>::max() } * 1'000'000) / 6;
    // The largest and smallest positions, in 0.01 degree steps, over the gear
    // ratio. Dividing rounds toward zero, so both stay inside the range.
    constexpr hal::i64 max_position =
      (hal::i64{ std::numeric_limits<hal::i32>::max() } * 10'000) / 6;
    constexpr hal::i64 min_position =
      (hal::i64{ std::numeric_limits<hal::i32>::min() } * 10'000) / 6;
    expect(velocity.max ==
           microdegrees_per_second{ max_speed, microdegrees_per_second::unit });
    expect(position.max == microdegrees{ max_position, microdegrees::unit });
    expect(position.min == microdegrees{ min_position, microdegrees::unit });
  };

  "velocity_servo saturates speeds above its range"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    servo motor(drc, { .velocity = 60 * deg / s });
    // The range's max: the largest speed limit, 65,535 dps, over the gear ratio
    constexpr hal::i64 max_speed =
      (hal::i64{ std::numeric_limits<hal::u16>::max() } * 1'000'000) / 6;
    servo fast(
      drc,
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

  "velocity_servo reads the output shaft's position"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    servo motor(drc, { .velocity = 60 * deg / s });
    // -324,000 steps = -9 turns of the motor = -1.5 turns of the output
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply = { 0x92, 0x60, 0x0E, 0xFB, 0xFF, 0xFF, 0xFF, 0xFF };
    };

    // Exercise
    auto const position = motor.position();

    // Verify
    expect(that % 0x92 == b.transceiver.sent.back().payload[0]);
    expect(-540 * deg == position);
  };

  "velocity_servo reads the output shaft's speed"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    servo motor(drc, { .velocity = 60 * deg / s });
    // -360 dps at the motor = -60 dps at the output
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply = { 0x9C, 30, 0, 0, 0x98, 0xFE, 0, 0 };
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

  "velocity_servo enable() turns the motor off and back on"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    servo motor(drc, { .velocity = 60 * deg / s });

    // Exercise
    motor.enable(false);
    motor.enable(true);

    // Verify
    expect(that % 4 == b.transceiver.sent.size());
    expect(bytes{ 0x80, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[2]));
    expect(bytes{ 0x88, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[3]));
  };
}
}  // namespace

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
      rmd_drc drc(b.transceiver,
                  b.interrupt,
                  b.filter,
                  b.clock,
                  b.lock,
                  { .gear_ratio = 6 });
      rmd_drc::motor motor(drc, 60 * deg / s);

      // Exercise
      motor.power(1.0f);
      motor.power(-0.5f);
      motor.power(0.0f);

      // Verify
      // 60 dps * 6 * 100 steps per dps = 36,000 = 0x8CA0
      expect(that % 5 == b.transceiver.sent.size());
      expect(bytes{ 0xA2, 0, 0, 0, 0xA0, 0x8C, 0x00, 0x00 } ==
             bytes_of(b.transceiver.sent[2]));
      // -0.5 is -16,384 / 32,767, a hair past half: -18,000.55 steps
      expect(that % -18'001 == speed_of(b.transceiver.sent[3]));
      expect(that % 0 == speed_of(b.transceiver.sent[4]));
    };

  "motor treats the most negative power as -100%"_test = [&speed_of]() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    rmd_drc::motor motor(drc, 60 * deg / s);

    // Exercise
    motor.power(hal::spercent16(std::numeric_limits<hal::i16>::min()));

    // Verify
    expect(that % -36'000 == speed_of(b.transceiver.sent.back()));
  };

  "motor ignores the max speed's sign"_test = [&speed_of]() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    rmd_drc::motor motor(drc, -60 * deg / s);

    // Exercise
    motor.power(1.0f);

    // Verify
    expect(that % 36'000 == speed_of(b.transceiver.sent.back()));
  };

  "motor saturates at the protocol's limits"_test = [&speed_of]() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_drc::motor motor(drc,
                         { std::numeric_limits<hal::i64>::min(),
                           hal::microdegrees_per_second::unit });

    // Exercise
    motor.power(1.0f);
    motor.power(-1.0f);

    // Verify
    expect(that % std::numeric_limits<hal::i32>::max() ==
           speed_of(b.transceiver.sent[2]));
    expect(that % std::numeric_limits<hal::i32>::min() ==
           speed_of(b.transceiver.sent[3]));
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
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    rmd_drc::velocity_motor motor(drc, 120 * deg / s);

    // Exercise
    motor.velocity(60 * deg / s);
    motor.velocity(-30 * deg / s);

    // Verify
    // 60 dps * 6 * 100 steps per dps = 36,000 = 0x8CA0
    expect(that % 4 == b.transceiver.sent.size());
    expect(bytes{ 0xA2, 0, 0, 0, 0xA0, 0x8C, 0x00, 0x00 } ==
           bytes_of(b.transceiver.sent[2]));
    expect(that % -18'000 == speed_of(b.transceiver.sent[3]));
  };

  "velocity_motor saturates at its max velocity"_test = [&speed_of]() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    rmd_drc::velocity_motor motor(drc, -60 * deg / s);

    // Exercise
    motor.velocity(1'000 * deg / s);
    auto const forward = speed_of(b.transceiver.sent.back());
    motor.velocity(-1'000 * deg / s);
    auto const backward = speed_of(b.transceiver.sent.back());

    // Verify: the max velocity's sign is ignored
    expect(60 * deg / s == motor.velocity_range().max);
    expect(that % 36'000 == forward);
    expect(that % -36'000 == backward);
  };

  "velocity_motor range stops at what a speed command can carry"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });

    // Exercise
    rmd_drc::velocity_motor motor(drc, hal::i64{ 1'000'000'000 } * deg / s);
    auto const max = motor.velocity_range().max;

    // Verify
    // 2,147,483,647 steps of 10,000 udps at the motor, / 6, rounded down
    expect(that % 3'579'139'411'666 ==
           max.numerical_value_in(hal::microdegrees_per_second::unit));
  };

  "velocity_motor reads the output shaft's speed"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    rmd_drc::velocity_motor motor(drc, 120 * deg / s);
    // -360 dps at the motor = -60 dps at the output
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply = { 0x9C, 30, 0, 0, 0x98, 0xFE, 0, 0 };
    };

    // Exercise
    auto const status = motor.status();

    // Verify
    expect(that % 0x9C == b.transceiver.sent.back().payload[0]);
    expect(-60 * deg / s == status.velocity);
  };

  "velocity_motor enable() turns the motor off and back on"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_drc::velocity_motor motor(drc, 60 * deg / s);

    // Exercise
    motor.enable(false);
    motor.enable(true);

    // Verify
    expect(that % 4 == b.transceiver.sent.size());
    expect(bytes{ 0x80, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[2]));
    expect(bytes{ 0x88, 0, 0, 0, 0, 0, 0, 0 } ==
           bytes_of(b.transceiver.sent[3]));
  };
}

void rotation_sensor_test()
{
  using namespace boost::ut;
  using bytes = std::array<hal::byte, 8>;

  "rotation_sensor reads the multi-turn angle"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = 6 });
    rmd_drc::rotation_sensor sensor(drc);
    // -324,000 steps = -9 turns of the motor = -1.5 turns of the output
    b.transceiver.respond = [](bytes& p_reply) {
      p_reply = { 0x92, 0x60, 0x0E, 0xFB, 0xFF, 0xFF, 0xFF, 0xFF };
    };

    // Exercise
    auto const count = sensor.read();
    auto const scale = sensor.scale();

    // Verify
    expect(that % 0x92 == b.transceiver.sent.back().payload[0]);
    expect(that % -324'000 == count);
    expect(that % 216'000U == scale.counts);
    expect(that % 1U == scale.revolutions);
    expect(that % -1.5f ==
           hal::to_revolutions(count, scale).numerical_value_in(rev));
  };

  "rotation_sensor scale fits the largest gear ratio"_test = []() {
    // Setup
    constexpr auto largest_gear_ratio = std::numeric_limits<hal::u16>::max();
    bench b;
    rmd_drc drc(b.transceiver,
                b.interrupt,
                b.filter,
                b.clock,
                b.lock,
                { .gear_ratio = largest_gear_ratio });
    rmd_drc::rotation_sensor sensor(drc);

    // Exercise
    auto const scale = sensor.scale();

    // Verify
    // 36,000 counts per motor turn times 65,535 is 2,359,260,000, under 2^32
    expect(that % (36'000U * largest_gear_ratio) == scale.counts);
    expect(that % 1U == scale.revolutions);
  };

  "rotation_sensor scale doesn't talk to the motor"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_drc::rotation_sensor sensor(drc);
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
  using namespace mp_units::si::unit_symbols;

  // Status 1: 40 C, 24.3 V (243 = 0xF3), no errors
  constexpr bytes status_1{ 0x9A, 40, 0, 0xF3, 0x00, 0, 0, 0 };
  // Status 2: -5 C, -1,024 current (0xFC00), -720 dps (0xFD30), encoder 0
  constexpr bytes status_2{ 0x9C, 0xFB, 0x00, 0xFC, 0x30, 0xFD, 0, 0 };

  "temperature_sensor reads status 1 in nanokelvin"_test = [&status_1]() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_drc::temperature_sensor sensor(drc);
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
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_drc::volt_sensor sensor(drc);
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
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_drc::current_sensor sensor(drc);
    b.transceiver.respond = [&status_2](bytes& p_reply) { p_reply = status_2; };

    // Exercise
    auto const current = sensor.read();

    // Verify
    // -1,024 of 2,048 is half of -33 A
    expect(that % 0x9C == b.transceiver.sent.back().payload[0]);
    expect(that % -16'500'000 == current.numerical_value_in(current.unit));
  };

  "current_sensor rounds to the nearest microampere"_test = []() {
    // Setup
    bench b;
    rmd_drc drc(b.transceiver, b.interrupt, b.filter, b.clock, b.lock, {});
    rmd_drc::current_sensor sensor(drc);
    // Current of 3 steps, then -3 steps
    bytes reply{ 0x9C, 0, 0x03, 0x00, 0, 0, 0, 0 };
    b.transceiver.respond = [&reply](bytes& p_reply) { p_reply = reply; };

    // Exercise
    auto const positive = sensor.read();
    reply[2] = 0xFD;
    reply[3] = 0xFF;
    auto const negative = sensor.read();

    // Verify
    // 3 * 16,113.28125 = 48,339.84375
    expect(that % 48'340 == positive.numerical_value_in(positive.unit));
    expect(that % -48'340 == negative.numerical_value_in(negative.unit));
  };

  "angular_velocity_sensor reads the output shaft's speed"_test =
    [&status_2]() {
      // Setup
      bench b;
      rmd_drc drc(b.transceiver,
                  b.interrupt,
                  b.filter,
                  b.clock,
                  b.lock,
                  { .gear_ratio = 6 });
      rmd_drc::angular_velocity_sensor sensor(drc);
      b.transceiver.respond = [&status_2](bytes& p_reply) {
        p_reply = status_2;
      };

      // Exercise
      auto const speed = sensor.read();

      // Verify
      // -720 dps at the motor is exactly -120 dps at the output.
      expect(that % 0x9C == b.transceiver.sent.back().payload[0]);
      expect(that % -120'000'000 == speed.numerical_value_in(speed.unit));
    };
}

int main()
{
  hal::set_waiter_provider(provide_waiter);
  rmd_drc_test();
  velocity_servo_test();
  motor_test();
  velocity_motor_test();
  rotation_sensor_test();
  sensors_test();
}
