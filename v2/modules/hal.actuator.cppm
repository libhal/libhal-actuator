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

/**
 * @file hal.actuator.cppm
 * @brief Device drivers for servos, motors and other actuators
 *
 * Each driver is a partition of this module and is re-exported from here, so
 * applications only write `import hal.actuator;`.
 */

export module hal.actuator;

export import :dynamixel;
export import :rc_servo;
export import :rmd_drc;
export import :rmd_mc_x;
