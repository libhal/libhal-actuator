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
void print_feedback(hal::serial& p_console, hal::actuator::rmd_mc_x& p_mc_x)
{
  using read = hal::actuator::rmd_mc_x::read;
  p_mc_x.request(read::status_1);
  p_mc_x.request(read::status_2);
  p_mc_x.request(read::multi_turn_angle);
  auto const feedback = p_mc_x.feedback();
  auto const degrees = hal::to_degrees(feedback.multi_turn_angle());
  auto const degrees_per_second = hal::to_degrees_per_second(feedback.speed());
  auto const milliamperes = hal::to_milliamperes(feedback.torque_current());
  auto const millivolts = hal::to_millivolts(feedback.voltage());
  auto const celsius = hal::to_celsius(feedback.temperature())
                         .quantity_from(mp_units::si::ice_point)
                         .numerical_value_in(mp_units::si::degree_Celsius);

  hal::print<256>(
    p_console,
    "[rmd_mc_x] replies=%lu angle=%lld deg speed=%lld dps current=%lld mA "
    "voltage=%lld mV temperature=%lld C errors=0x%04X\n",
    static_cast<unsigned long>(feedback.replies),
    static_cast<long long>(degrees.numerical_value_in(degrees.unit)),
    static_cast<long long>(
      degrees_per_second.numerical_value_in(degrees_per_second.unit)),
    static_cast<long long>(milliamperes.numerical_value_in(milliamperes.unit)),
    static_cast<long long>(millivolts.numerical_value_in(millivolts.unit)),
    static_cast<long long>(celsius),
    static_cast<unsigned>(feedback.error_state()));
}
}  // namespace

void application()
{
  using namespace std::chrono_literals;
  using namespace mp_units::angular::unit_symbols;
  using mp_units::si::unit_symbols::s;
  using read = hal::actuator::rmd_mc_x::read;

  auto console = resources::console();
  hal::write(*console, "[rmd_mc_x] Application Starting...\n");

  // Only this application uses the motor, so it needs no real lock
  hal::no_op_lock lock;
  hal::actuator::rmd_mc_x mc_x(resources::can_transceiver(),
                               resources::can_interrupt(),
                               *resources::can_mask_filter(),
                               resources::clock(),
                               lock,
                               { .id = 1 });
  hal::write(*console, "[rmd_mc_x] motor 1 answered\n");
  hal::actuator::rmd_mc_x::velocity_servo servo(mc_x,
                                                { .velocity = 60 * deg / s });
  hal::actuator::rmd_mc_x::motor motor(mc_x, 60 * deg / s);
  hal::actuator::rmd_mc_x::rotation_sensor rotation(mc_x);
  auto const scale = rotation.scale();
  hal::actuator::rmd_mc_x::temperature_sensor temperature(mc_x);
  hal::actuator::rmd_mc_x::angular_velocity_sensor speed(mc_x);
  hal::actuator::rmd_mc_x::current_sensor current(mc_x);
  hal::actuator::rmd_mc_x::volt_sensor voltage(mc_x);

  // Moves are relative to where the output shaft is at startup.
  mc_x.request(read::multi_turn_angle);
  hal::microdegrees const home = mc_x.feedback().multi_turn_angle();
  auto const max_speed = 90 * deg / s;

  while (true) {
    for (auto const offset : { 90, 180, -90, 0 }) {
      hal::print<64>(
        *console, "[rmd_mc_x] move to %d degrees from home\n", offset);
      mc_x.position(home + (offset * deg), max_speed);
      hal::sleep_for(3s);
      print_feedback(*console, mc_x);
    }

    for (auto const rate : { 60, -60 }) {
      hal::print<64>(*console, "[rmd_mc_x] spin at %d degrees/s\n", rate);
      mc_x.velocity(rate * deg / s);
      for (int i = 0; i < 3; i++) {
        hal::sleep_for(1s);
        print_feedback(*console, mc_x);
      }
    }

    for (auto const offset : { 180, -180, 0 }) {
      hal::print<64>(
        *console, "[rmd_mc_x] servo to %d degrees from home\n", offset);
      servo.position(home + (offset * deg));
      while (servo.is_moving()) {
        hal::sleep_for(100ms);
      }
      hal::print<64>(
        *console,
        "[rmd_mc_x] servo at %lld degrees from home\n",
        static_cast<long long>(
          hal::to_degrees(servo.position() - home).numerical_value_in(deg)));
    }

    for (auto const percent : { 50, -50 }) {
      hal::print<64>(*console, "[rmd_mc_x] motor at %d%% power\n", percent);
      motor.power(hal::scale<int>{ percent, -100, 100 });
      hal::sleep_for(2s);
      print_feedback(*console, mc_x);
    }

    // Hundredths of a turn of the output shaft, rounded
    auto const count = rotation.read();
    auto const hundredths = hal::divide<hal::rounding::round, hal::i64>(
      { .num = count * 100 * scale.revolutions, .den = scale.counts });
    hal::print<96>(*console,
                   "[rmd_mc_x] rotation %lld counts = %lld/100 turn\n",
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
      "[rmd_mc_x] sensors: %lld C, %lld dps, %lld mA, %lld mV\n",
      static_cast<long long>(celsius),
      static_cast<long long>(
        degrees_per_second.numerical_value_in(degrees_per_second.unit)),
      static_cast<long long>(
        milliamperes.numerical_value_in(milliamperes.unit)),
      static_cast<long long>(millivolts.numerical_value_in(millivolts.unit)));

    hal::write(*console, "[rmd_mc_x] stop\n");
    mc_x.system_control(hal::actuator::rmd_mc_x::system::stop);
    hal::sleep_for(1s);
  }
}
