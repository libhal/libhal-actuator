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

#include <cinttypes>

module actuator_demos;

import std;

import hal;
import hal.util;
import hal.actuator;

// Finds the first Dynamixel servo on the bus, then moves it 30 degrees each
// way from the middle of its angle limits at 10 rpm, printing its position and
// speed while it moves.
void application()
{
  using namespace std::chrono_literals;
  using namespace mp_units::angular::unit_symbols;
  using mp_units::si::unit_symbols::min;

  auto console = resources::console();
  hal::write(*console, "[dynamixel] Application Starting...\n");

  // Only this application uses the bus, so it needs no real lock
  hal::no_op_lock lock;
  hal::actuator::dynamixel bus(
    resources::servo_serial(), resources::clock(), lock, {});

  // IDs run from 0 to 253.
  constexpr hal::u8 highest_id = 253;
  hal::u8 id = 0;
  while (not bus.ping(id)) {
    if (id == highest_id) {
      hal::write(*console, "[dynamixel] no servo answered, scanning again\n");
      hal::sleep_for(1s);
      id = 0;
    } else {
      id++;
    }
  }

  hal::actuator::dynamixel::servo servo(bus, id);
  auto const limits = servo.angle_limits();
  auto const min_degrees = hal::to_degrees(limits.min);
  auto const max_degrees = hal::to_degrees(limits.max);
  hal::print<96>(*console,
                 "[dynamixel] servo %" PRIu8 " is model %" PRIu16
                 ", from %" PRId64 " to %" PRId64 " degrees\n",
                 id,
                 hal::value(servo.model()),
                 min_degrees.numerical_value_in(deg),
                 max_degrees.numerical_value_in(deg));

  // Sets the speed and turns the torque on
  hal::actuator::dynamixel::servo::velocity_servo velocity_servo(
    servo, { .velocity = 10 * rev / min });
  hal::actuator::dynamixel::servo::rotation_sensor rotation(servo);
  auto const scale = rotation.scale();
  hal::actuator::dynamixel::servo::angular_velocity_sensor speed(servo);
  hal::actuator::dynamixel::servo::temperature_sensor temperature(servo);
  hal::actuator::dynamixel::servo::volt_sensor voltage(servo);
  hal::microdegrees const middle = (limits.min + limits.max) / 2;

  while (true) {
    for (auto const offset : { -30, 30, 0 }) {
      hal::print<64>(
        *console, "[dynamixel] move to %d degrees from the middle\n", offset);
      // With more servos, queue a move on each, then start them all with one
      // action(). Positions past the angle limits saturate at them.
      servo.queue_position(middle + (offset * deg));
      bus.action();
      do {
        hal::sleep_for(100ms);
        auto const degrees = hal::to_degrees(servo.position());
        auto const degrees_per_second =
          hal::to_degrees_per_second(servo.speed());
        hal::print<96>(
          *console,
          "[dynamixel] at %" PRId64 " degrees, %" PRId64
          " dps, errors 0x%02" PRIX8 "\n",
          degrees.numerical_value_in(degrees.unit),
          degrees_per_second.numerical_value_in(degrees_per_second.unit),
          servo.error().flags);
      } while (servo.is_moving());

      if (servo.error().overload()) {
        hal::write(*console, "[dynamixel] overload, restoring the torque\n");
        velocity_servo.enable(true);
      }
      hal::sleep_for(1s);
    }

    for (auto const offset : { 15, 0 }) {
      hal::print<96>(
        *console,
        "[dynamixel] velocity_servo to %d degrees from the middle\n",
        offset);
      velocity_servo.position(middle + (offset * deg));
      do {
        hal::sleep_for(100ms);
      } while (velocity_servo.is_moving());
    }

    auto const count = rotation.read();
    auto const degrees_per_second = hal::to_degrees_per_second(speed.read());
    auto const celsius = hal::to_celsius(temperature.read())
                           .quantity_from(mp_units::si::ice_point)
                           .numerical_value_in(mp_units::si::degree_Celsius);
    auto const millivolts = hal::to_millivolts(voltage.read());
    hal::print<128>(
      *console,
      "[dynamixel] sensors: %" PRId64 " counts (%" PRIu32 " per %" PRIu32
      " turns), %" PRId64 " dps, %" PRId64 " C, %" PRId64 " mV\n",
      count,
      scale.counts,
      scale.revolutions,
      degrees_per_second.numerical_value_in(degrees_per_second.unit),
      celsius,
      millivolts.numerical_value_in(millivolts.unit));
  }
}
