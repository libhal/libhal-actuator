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

module actuator_demos;

import std;

import hal;
import hal.util;
import hal.actuator;

namespace {
void print_feedback(hal::serial& p_console, hal::actuator::rmd_drc& p_drc)
{
  using read = hal::actuator::rmd_drc::read;
  p_drc.request(read::status_1);
  p_drc.request(read::status_2);
  p_drc.request(read::multi_turn_angle);
  auto const feedback = p_drc.feedback();

  hal::print<256>(p_console,
                  "[rmd_drc] replies=%lu angle=%lld (0.01 deg) speed=%d dps "
                  "current=%d encoder=%u volts=%u (0.1 V) temp=%d C "
                  "low_voltage=%d over_temperature=%d\n",
                  static_cast<unsigned long>(feedback.replies),
                  static_cast<long long>(feedback.multi_turn_angle),
                  feedback.speed,
                  feedback.torque_current,
                  feedback.encoder,
                  feedback.volts,
                  feedback.temperature,
                  feedback.low_voltage(),
                  feedback.over_temperature());
}
}  // namespace

void application()
{
  using namespace std::chrono_literals;
  using mp_units::angular::unit_symbols::rev;
  using mp_units::si::unit_symbols::min;

  auto console = resources::console();
  hal::write(*console, "[rmd_drc] Application Starting...\n");

  // Accept the replies of motors 0x141 to 0x15F.
  resources::can_mask_filter()->allow(
    hal::can_mask{ .id = 0x140, .mask = 0x7E0 });

  static hal::no_op_lock single_context;
  hal::actuator::rmd_drc drc(resources::can_transceiver(),
                             resources::can_interrupt(),
                             resources::clock(),
                             single_context,
                             { .id = 1, .gear_ratio = 6.0f });
  hal::write(*console, "[rmd_drc] motor 1 is running\n");
  hal::actuator::rmd_drc::velocity_servo servo(
    drc, { .velocity = 10.0f * rev / min });
  hal::actuator::rmd_drc::motor motor(drc, 10.0f * rev / min);
  hal::actuator::rmd_drc::rotation_sensor rotation(drc);
  auto const scale = rotation.scale();
  hal::actuator::rmd_drc::temperature_sensor temperature(drc);
  hal::actuator::rmd_drc::angular_velocity_sensor speed(drc);
  hal::actuator::rmd_drc::current_sensor current(drc);
  hal::actuator::rmd_drc::volt_sensor voltage(drc);

  while (true) {
    hal::write(*console, "[rmd_drc] spin at 5 rpm\n");
    drc.velocity(5.0f * rev / min);
    for (int i = 0; i < 4; i++) {
      hal::sleep_for(500ms);
      print_feedback(*console, drc);
    }

    for (auto const turns : { 0.0f, 0.25f, 0.5f, 0.0f }) {
      hal::print<64>(*console,
                     "[rmd_drc] move to %d/100 turn\n",
                     static_cast<int>(turns * 100.0f));
      drc.position(turns * rev, 10.0f * rev / min);
      hal::sleep_for(2s);
      print_feedback(*console, drc);
    }

    for (auto const turns : { 0.5f, -0.5f, 0.0f }) {
      hal::print<64>(*console,
                     "[rmd_drc] servo to %d/100 turn\n",
                     static_cast<int>(turns * 100.0f));
      servo.position(turns * rev);
      while (servo.is_moving()) {
        hal::sleep_for(100ms);
      }
      hal::print<64>(
        *console,
        "[rmd_drc] servo at %d/100 turn\n",
        static_cast<int>(servo.position().numerical_value_in(rev) * 100.0f));
    }

    for (auto const power : { 0.5f, -0.5f }) {
      hal::print<64>(*console,
                     "[rmd_drc] motor at %d%% power\n",
                     static_cast<int>(power * 100.0f));
      motor.power(power);
      hal::sleep_for(2s);
      print_feedback(*console, drc);
    }

    auto const count = rotation.read();
    hal::print<96>(
      *console,
      "[rmd_drc] rotation %lld counts = %d/100 turn\n",
      static_cast<long long>(count),
      static_cast<int>(
        hal::to_revolutions(count, scale).numerical_value_in(rev) * 100.0f));

    using mp_units::si::unit_symbols::K;
    auto const degrees_per_second = hal::to_degrees_per_second(speed.read());
    auto const milliamperes = hal::to_milliamperes(current.read());
    auto const millivolts = hal::to_millivolts(voltage.read());
    hal::print<128>(
      *console,
      "[rmd_drc] sensors: %d K, %lld dps, %lld mA, %lld mV\n",
      static_cast<int>(temperature.read().numerical_value_in(K)),
      static_cast<long long>(
        degrees_per_second.numerical_value_in(degrees_per_second.unit)),
      static_cast<long long>(
        milliamperes.numerical_value_in(milliamperes.unit)),
      static_cast<long long>(millivolts.numerical_value_in(millivolts.unit)));

    hal::write(*console, "[rmd_drc] stop\n");
    drc.velocity(0.0f * rev / min);
    drc.system_control(hal::actuator::rmd_drc::system::stop);
    hal::sleep_for(2s);
    drc.system_control(hal::actuator::rmd_drc::system::running);
  }
}
