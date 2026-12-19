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

export module actuator_demos;

import hal;

export namespace resources {
// Each function returns a driver that the platform file keeps in static
// storage. static_ref proves that at compile time: a non-static object won't
// convert to it.
hal::static_ref<hal::steady_clock> clock();
hal::static_ref<hal::output_pin> status_led();
hal::static_ref<hal::serial> console();
hal::static_ref<hal::pwm16> pwm();
/// The output an RC servo's signal wire is on, from `pwm()`
hal::pwm16_channel servo_pwm();
hal::static_ref<hal::can_transceiver> can_transceiver();
hal::static_ref<hal::can_interrupt> can_interrupt();
hal::static_ref<hal::can_mask_filter> can_mask_filter();
/// The serial port Dynamixel servos are on, at their default 57,600 baud
hal::static_ref<hal::serial> servo_serial();
}  // namespace resources

// The platform file implements initialize_platform(), and each application
// file implements application().
export void initialize_platform();
export void application();
