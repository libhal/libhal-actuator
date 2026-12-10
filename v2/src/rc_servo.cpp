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

module hal.actuator;

import std;

import hal;

import :rc_servo;

namespace hal::actuator {
namespace {
/// A pulse width in whole microseconds, from 0 to 65,535. Servo pulses are a
/// few milliseconds, and the limit keeps the fixed-point math in 64 bits.
hal::u32 microseconds(std::chrono::microseconds p_pulse)
{
  constexpr auto highest = std::numeric_limits<hal::u16>::max();
  return static_cast<hal::u32>(
    std::clamp<std::chrono::microseconds::rep>(p_pulse.count(), 0, highest));
}
}  // namespace

rc_servo::rc_servo(hal::pwm16_channel p_pwm, settings const& p_settings)
  : m_pwm(p_pwm)
  , m_low(p_settings.min_position.numerical_value_in(hal::microdegrees::unit))
  , m_high(p_settings.max_position.numerical_value_in(hal::microdegrees::unit))
  , m_position(0)
  , m_microseconds_per_microdegree(0)
  , m_low_pulse(microseconds(p_settings.min_pulse))
  , m_high_pulse(microseconds(p_settings.max_pulse))
  , m_shift(0)
{
  if (m_low > m_high) {
    std::swap(m_low, m_high);
    std::swap(m_low_pulse, m_high_pulse);
  }
  // Halving each end first keeps the sum from overflowing.
  m_position = (m_low / 2) + (m_high / 2);

  // The one divide: the pulse span over the position span, rounded. Spans
  // wider than 32 bits are shifted down to 32 bits first, so the slope keeps
  // 32 bits of precision. The pulse span fits in 16 bits, so shifting it up
  // 32 bits can't overflow.
  auto const span =
    static_cast<hal::u64>(m_high) - static_cast<hal::u64>(m_low);
  if (span != 0) {
    m_shift = static_cast<hal::u8>(std::max(std::bit_width(span), 32) - 32);
    auto const shifted_span = span >> m_shift;
    auto const pulse_span = static_cast<hal::u64>(
      (m_high_pulse > m_low_pulse) ? (m_high_pulse - m_low_pulse)
                                   : (m_low_pulse - m_high_pulse));
    m_microseconds_per_microdegree =
      ((pulse_span << 32U) + (shifted_span / 2)) / shifted_span;
  }
}

rc_servo::rc_servo(hal::pwm16_channel p_pwm)
  : rc_servo(p_pwm, settings{})
{
}

void rc_servo::driver_enable(bool p_state)
{
  if (p_state) {
    send_pulse();
  } else {
    m_pwm.duty_cycle(hal::upercent16(0));
  }
}

void rc_servo::driver_position(hal::microdegrees p_position)
{
  m_position = std::clamp(
    p_position.numerical_value_in(hal::microdegrees::unit), m_low, m_high);
  send_pulse();
}

rc_servo::position_range_t rc_servo::driver_position_range()
{
  return { .min = { m_low, hal::microdegrees::unit },
           .max = { m_high, hal::microdegrees::unit } };
}

void rc_servo::send_pulse() const
{
  // The offset is under 2^32 after the shift, so offset * slope is about the
  // pulse span times 2^32, which fits in 64 bits. Adding half of 2^32 rounds
  // to the nearest microsecond.
  constexpr hal::u64 half = hal::u64{ 1 } << 31U;
  auto const offset =
    (static_cast<hal::u64>(m_position) - static_cast<hal::u64>(m_low)) >>
    m_shift;
  auto const step = static_cast<hal::u32>(
    ((offset * m_microseconds_per_microdegree) + half) >> 32U);
  auto const pulse_us =
    (m_high_pulse >= m_low_pulse) ? (m_low_pulse + step) : (m_low_pulse - step);
  auto const frequency_hz =
    m_pwm.frequency().numerical_value_in(mp_units::si::hertz);
  // The duty cycle is the pulse width over the period: pulse_us * frequency
  // over one million.
  m_pwm.duty_cycle(hal::scale<u32>{ pulse_us * frequency_hz, 1'000'000 });
}
}  // namespace hal::actuator
