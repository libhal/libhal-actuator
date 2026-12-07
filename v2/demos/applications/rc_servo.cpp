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

// Sweeps a 90 degree hobby servo from one end to the other and back, in
// 0.0125 rev (4.5 degree) steps, at 50 Hz: 1000 us pulses at 0 rev, 2000 us at
// 0.25 rev. Holds 2 seconds at each end and the middle, then goes limp for 2
// seconds.
void application()
{
  using namespace std::chrono_literals;
  using namespace mp_units::si::unit_symbols;
  using namespace mp_units::angular::unit_symbols;

  auto console = resources::console();
  hal::write(*console, "[rc_servo] Application Starting...\n");

  resources::pwm()->frequency(50 * Hz);
  hal::actuator::rc_servo servo(resources::servo_pwm());

  while (true) {
    for (auto const position : { 0.0f, 0.125f, 0.25f }) {
      hal::print<48>(*console,
                     "[rc_servo] hold %d/1000 rev\n",
                     static_cast<int>(position * 1000.0f));
      servo.position(position * rev);
      hal::sleep_for(2s);
    }
    for (int step = 20; step >= 0; step--) {
      servo.position(static_cast<float>(step) * 0.0125f * rev);
      hal::sleep_for(50ms);
    }
    hal::write(*console, "[rc_servo] limp\n");
    servo.enable(false);
    hal::sleep_for(2s);
  }
}
