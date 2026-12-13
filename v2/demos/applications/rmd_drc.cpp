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
  auto const degrees = hal::to_degrees(feedback.multi_turn_angle());
  auto const degrees_per_second = hal::to_degrees_per_second(feedback.speed());
  auto const milliamperes = hal::to_milliamperes(feedback.torque_current());
  auto const millivolts = hal::to_millivolts(feedback.voltage());
  auto const celsius = hal::to_celsius(feedback.temperature())
                         .quantity_from(mp_units::si::ice_point)
                         .numerical_value_in(mp_units::si::degree_Celsius);

  hal::print<256>(
    p_console,
    "[rmd_drc] replies=%lu angle=%lld deg speed=%lld dps current=%lld mA "
    "voltage=%lld mV temperature=%lld C low_voltage=%d "
    "over_temperature=%d\n",
    static_cast<unsigned long>(feedback.replies),
    static_cast<long long>(degrees.numerical_value_in(degrees.unit)),
    static_cast<long long>(
      degrees_per_second.numerical_value_in(degrees_per_second.unit)),
    static_cast<long long>(milliamperes.numerical_value_in(milliamperes.unit)),
    static_cast<long long>(millivolts.numerical_value_in(millivolts.unit)),
    static_cast<long long>(celsius),
    feedback.low_voltage(),
    feedback.over_temperature());
}
}  // namespace

void application()
{
  using namespace std::chrono_literals;
  using namespace mp_units::angular::unit_symbols;
  using mp_units::si::unit_symbols::s;
  using read = hal::actuator::rmd_drc::read;

  auto console = resources::console();
  hal::write(*console, "[rmd_drc] Application Starting...\n");

  // Only this application uses the motor, so it needs no real lock
  hal::no_op_lock lock;
  hal::actuator::rmd_drc drc(resources::can_transceiver(),
                             resources::can_interrupt(),
                             *resources::can_mask_filter(),
                             resources::clock(),
                             lock,
                             { .id = 1, .gear_ratio = 6 });
  hal::write(*console, "[rmd_drc] motor 1 is running\n");
  hal::actuator::rmd_drc::velocity_servo servo(drc,
                                               { .velocity = 60 * deg / s });
  hal::actuator::rmd_drc::motor motor(drc, 60 * deg / s);
  hal::actuator::rmd_drc::rotation_sensor rotation(drc);
  auto const scale = rotation.scale();
  hal::actuator::rmd_drc::temperature_sensor temperature(drc);
  hal::actuator::rmd_drc::angular_velocity_sensor speed(drc);
  hal::actuator::rmd_drc::current_sensor current(drc);
  hal::actuator::rmd_drc::volt_sensor voltage(drc);

  // Moves are relative to where the output shaft is at startup.
  drc.request(read::multi_turn_angle);
  hal::microdegrees const home = drc.feedback().multi_turn_angle();
  auto const max_speed = 90 * deg / s;

  while (true) {
    for (auto const offset : { 90, 180, -90, 0 }) {
      hal::print<64>(
        *console, "[rmd_drc] move to %d degrees from home\n", offset);
      drc.position(home + (offset * deg), max_speed);
      hal::sleep_for(3s);
      print_feedback(*console, drc);
    }

    for (auto const rate : { 60, -60 }) {
      hal::print<64>(*console, "[rmd_drc] spin at %d degrees/s\n", rate);
      drc.velocity(rate * deg / s);
      for (int i = 0; i < 3; i++) {
        hal::sleep_for(1s);
        print_feedback(*console, drc);
      }
    }

    for (auto const offset : { 180, -180, 0 }) {
      hal::print<64>(
        *console, "[rmd_drc] servo to %d degrees from home\n", offset);
      servo.position(home + (offset * deg));
      while (servo.is_moving()) {
        hal::sleep_for(100ms);
      }
      hal::print<64>(
        *console,
        "[rmd_drc] servo at %lld degrees from home\n",
        static_cast<long long>(
          hal::to_degrees(servo.position() - home).numerical_value_in(deg)));
    }

    for (auto const percent : { 50, -50 }) {
      hal::print<64>(*console, "[rmd_drc] motor at %d%% power\n", percent);
      motor.power(hal::scale<int>{ percent, -100, 100 });
      hal::sleep_for(2s);
      print_feedback(*console, drc);
    }

    // Hundredths of a turn of the output shaft, rounded
    auto const count = rotation.read();
    auto const hundredths = hal::divide<hal::rounding::round, hal::i64>(
      { .num = count * 100 * scale.revolutions, .den = scale.counts });
    hal::print<96>(*console,
                   "[rmd_drc] rotation %lld counts = %lld/100 turn\n",
                   static_cast<long long>(count),
                   static_cast<long long>(hundredths));

    auto const celsius = hal::to_celsius(temperature.read())
                           .quantity_from(mp_units::si::ice_point)
                           .numerical_value_in(mp_units::si::degree_Celsius);
    auto const degrees_per_second = hal::to_degrees_per_second(speed.read());
    auto const milliamperes = hal::to_milliamperes(current.read());
    auto const millivolts = hal::to_millivolts(voltage.read());
    hal::print<128>(
      *console,
      "[rmd_drc] sensors: %lld C, %lld dps, %lld mA, %lld mV\n",
      static_cast<long long>(celsius),
      static_cast<long long>(
        degrees_per_second.numerical_value_in(degrees_per_second.unit)),
      static_cast<long long>(
        milliamperes.numerical_value_in(milliamperes.unit)),
      static_cast<long long>(millivolts.numerical_value_in(millivolts.unit)));

    hal::write(*console, "[rmd_drc] stop\n");
    drc.velocity(0 * deg / s);
    hal::sleep_for(1s);
  }
}
