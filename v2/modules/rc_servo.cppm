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

export module hal.actuator:rc_servo;

import std;

import hal;

namespace hal::actuator::inline v2 {
/**
 * @brief Hobby RC servo driven by the pulse width of one PWM output
 *
 * The servo reads the width of each pulse and moves to the position that
 * width stands for: `settings::min_pulse` at `settings::min_position` up to
 * `settings::max_pulse` at `settings::max_position`, in a straight line
 * between them.
 *
 * The driver only accepts a `hal::pwm16_channel`, therefore it cannot set the
 * PWM frequency, since every channel of the `hal::pwm16` shares it. Set it on
 * the `hal::pwm16` first. The standard frequency that works with most RC
 * servos is 50 Hz.
 *
 * The driver sets the pulse width regardless of the frequency. If the pulse
 * is wider than the PWM period, the duty cycle clamps at 100%. Positions
 * outside the settings' range clamp to its nearest end.
 *
 * Usage:
 *
 * ```cpp
 * using mp_units::si::unit_symbols::Hz;
 * using namespace mp_units::angular::unit_symbols;
 * pca9685.frequency(50 * Hz);
 * hal::actuator::rc_servo servo(pca9685.channels()[0]);
 * servo.position(90 * deg);  // any integer angle converts exactly
 * ```
 *
 * The output stays low until the first `position()` or `enable(true)`.
 */
export class rc_servo final : public hal::basic_servo
{
public:
  /**
   * @brief How pulse widths map to positions
   *
   * The defaults are for a servo that turns 180 degrees with pulses from 1 to
   * 2 ms. Servos differ, so check the servo's documentation:
   *
   * - If it turns 90 degrees with those pulses, set `max_position` to 90
   *   degrees.
   * - If it needs shorter and longer pulses to turn 180 degrees, set
   *   `min_pulse` and `max_pulse`.
   */
  struct settings
  {
    /// The position `min_pulse` moves the servo to
    hal::microdegrees min_position = 0 * mp_units::angular::degree;
    /// The position `max_pulse` moves the servo to
    hal::microdegrees max_position = 180 * mp_units::angular::degree;
    /// The pulse width for `min_position`
    std::chrono::microseconds min_pulse{ 1000 };
    /// The pulse width for `max_position`
    std::chrono::microseconds max_pulse{ 2000 };
  };

  /**
   * @brief Create a driver for the servo on one PWM output
   *
   * Doesn't change the output.
   *
   * @param p_pwm - the output the servo's signal wire is on
   * @param p_settings - how pulse widths map to positions
   */
  rc_servo(hal::pwm16_channel p_pwm, settings const& p_settings);

  /// Construct with the default settings.
  explicit rc_servo(hal::pwm16_channel p_pwm);

private:
  /// `false` stops the pulses, so most servos go limp. `true` sends the last
  /// position again, or the middle of the range if none was set.
  void driver_enable(bool p_state) override;
  /// Clamps the position to the settings' range and sends its pulse width.
  void driver_position(hal::microdegrees p_position) override;
  position_range_t driver_position_range() override;

  [[nodiscard]] hal::u32 pulse_at(hal::i64 p_position) const;
  void send_pulse() const;

  hal::pwm16_channel m_pwm;
  /// The settings' range, low to high
  hal::i64 m_low;
  hal::i64 m_high;
  /// Microseconds of pulse per microdegree past `m_low`, shifted right by
  /// `m_shift`, in signed 32.32 fixed point. Negative when the pulse shrinks
  /// as the position grows. Worked out once, so moves don't divide.
  hal::i64 m_microseconds_per_microdegree;
  /// The pulse width at `m_low`, in microseconds
  hal::u32 m_low_pulse;
  /// The last pulse width sent, in microseconds
  hal::u32 m_pulse;
  /// How far the position offset is shifted right, so it fits in 32 bits
  hal::u8 m_shift;
};
}  // namespace hal::actuator::inline v2
