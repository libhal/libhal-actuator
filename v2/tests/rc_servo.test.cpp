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
using mp_units::si::unit_symbols::Hz;
using namespace mp_units::angular::unit_symbols;
using hal::actuator::rc_servo;

/// Records the last duty cycle written to each channel
class fake_pwm16 final : public hal::pwm16
{
public:
  std::array<std::optional<hal::u16>, 4> duty{};
  hal::hertz current_frequency = 50 * Hz;

private:
  hal::u8 driver_channel_count() override
  {
    return duty.size();
  }
  void driver_frequency(hal::hertz p_frequency) override
  {
    current_frequency = p_frequency;
  }
  hal::hertz driver_frequency() override
  {
    return current_frequency;
  }
  void driver_duty_cycle(hal::u8 p_channel,
                         hal::upercent16 p_duty_cycle) override
  {
    duty[p_channel] = p_duty_cycle.value();
  }
};

/// The duty cycle of a pulse width at a frequency, as a upercent16 makes it
hal::u16 duty_of(hal::u32 p_pulse_us, hal::u32 p_frequency_hz)
{
  return hal::upercent16(
           hal::scale<hal::u32>{ p_pulse_us * p_frequency_hz, 1'000'000 })
    .value();
}

void rc_servo_test()
{
  using namespace boost::ut;

  "rc_servo() leaves the output alone"_test = []() {
    // Setup
    fake_pwm16 pwm;

    // Exercise
    rc_servo servo(pwm.channels()[1]);

    // Verify
    expect(not pwm.duty[1].has_value());
  };

  "position() maps the range onto the pulse widths"_test = []() {
    // Setup
    fake_pwm16 pwm;
    rc_servo servo(pwm.channels()[1]);

    // Exercise + Verify
    servo.position(0 * deg);
    expect(that % duty_of(1000, 50) == *pwm.duty[1]);
    servo.position(90 * deg);
    expect(that % duty_of(1500, 50) == *pwm.duty[1]);
    servo.position(180 * deg);
    expect(that % duty_of(2000, 50) == *pwm.duty[1]);
    expect(not pwm.duty[0].has_value());
  };

  "position() clamps to the range"_test = []() {
    // Setup
    fake_pwm16 pwm;
    rc_servo servo(pwm.channels()[0]);

    // Exercise + Verify
    servo.position(-360 * deg);
    expect(that % duty_of(1000, 50) == *pwm.duty[0]);
    servo.position(360 * deg);
    expect(that % duty_of(2000, 50) == *pwm.duty[0]);
  };

  "position() follows the frequency and the settings"_test = []() {
    // Setup
    fake_pwm16 pwm;
    pwm.frequency(330 * Hz);
    rc_servo servo(pwm.channels()[0],
                   { .min_position = -90 * deg,
                     .max_position = 90 * deg,
                     .min_pulse = std::chrono::microseconds(500),
                     .max_pulse = std::chrono::microseconds(2500) });

    // Exercise
    servo.position(-45 * deg);

    // Verify
    expect(that % duty_of(1000, 330) == *pwm.duty[0]);
  };

  "position() clamps at 100% when the pulse is wider than the period"_test =
    []() {
      // Setup
      fake_pwm16 pwm;
      pwm.frequency(1000 * Hz);
      rc_servo servo(pwm.channels()[0]);

      // Exercise
      servo.position(180 * deg);

      // Verify
      expect(that % std::numeric_limits<hal::u16>::max() == *pwm.duty[0]);
    };

  "position() works with a reversed range"_test = []() {
    // Setup
    fake_pwm16 pwm;
    rc_servo servo(pwm.channels()[0],
                   { .min_position = 90 * deg, .max_position = 0 * deg });

    // Exercise + Verify
    servo.position(90 * deg);
    expect(that % duty_of(1000, 50) == *pwm.duty[0]);
    servo.position(180 * deg);
    expect(that % duty_of(1000, 50) == *pwm.duty[0]);
    servo.position(0 * deg);
    expect(that % duty_of(2000, 50) == *pwm.duty[0]);
  };

  "enable(false) stops the pulses and enable(true) resends them"_test = []() {
    // Setup
    fake_pwm16 pwm;
    rc_servo servo(pwm.channels()[0]);
    servo.position(180 * deg);

    // Exercise + Verify
    servo.enable(false);
    expect(that % 0 == *pwm.duty[0]);
    servo.enable(true);
    expect(that % duty_of(2000, 50) == *pwm.duty[0]);
  };

  "enable(true) before any position() goes to the middle"_test = []() {
    // Setup
    fake_pwm16 pwm;
    rc_servo servo(pwm.channels()[0]);

    // Exercise
    servo.enable(true);

    // Verify
    expect(that % duty_of(1500, 50) == *pwm.duty[0]);
  };

  "position() rounds to the nearest microsecond"_test = []() {
    // Setup
    fake_pwm16 pwm;
    rc_servo servo(pwm.channels()[0]);
    constexpr auto mdeg = mp_units::si::milli<mp_units::angular::degree>;

    // Exercise + Verify
    // 60 degrees is 1333.3 us, 120 degrees is 1666.7 us.
    servo.position(60 * deg);
    expect(that % duty_of(1333, 50) == *pwm.duty[0]);
    servo.position(120 * deg);
    expect(that % duty_of(1667, 50) == *pwm.duty[0]);
    // 1 millidegree past 0 is 0.006 us, which rounds to no change.
    servo.position(1 * mdeg);
    expect(that % duty_of(1000, 50) == *pwm.duty[0]);
  };

  "position() handles ranges as wide as the type"_test = []() {
    // Setup
    fake_pwm16 pwm;
    constexpr auto lowest = std::numeric_limits<hal::i64>::min();
    constexpr auto highest = std::numeric_limits<hal::i64>::max();
    rc_servo servo(pwm.channels()[0],
                   { .min_position = { lowest, hal::microdegrees::unit },
                     .max_position = { highest, hal::microdegrees::unit } });

    // Exercise + Verify
    servo.position({ lowest, hal::microdegrees::unit });
    expect(that % duty_of(1000, 50) == *pwm.duty[0]);
    servo.position(0 * deg);
    expect(that % duty_of(1500, 50) == *pwm.duty[0]);
    servo.position({ highest, hal::microdegrees::unit });
    expect(that % duty_of(2000, 50) == *pwm.duty[0]);
  };

  "position_range() returns the settings' range, low to high"_test = []() {
    // Setup
    fake_pwm16 pwm;
    rc_servo servo(pwm.channels()[0],
                   { .min_position = 180 * deg, .max_position = 0 * deg });

    // Exercise
    auto const range = servo.position_range();

    // Verify
    expect(range.min == 0 * deg);
    expect(range.max == 180 * deg);
  };
}
}  // namespace

int main()
{
  rc_servo_test();
}
