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

namespace hal::actuator::inline v2 {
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
  , m_microseconds_per_microdegree(0)
  , m_low_pulse(microseconds(p_settings.min_pulse))
  , m_pulse(0)
  , m_shift(0)
{
  auto high_pulse = microseconds(p_settings.max_pulse);
  if (m_low > m_high) {
    std::swap(m_low, m_high);
    std::swap(m_low_pulse, high_pulse);
  }

  // The one divide: the pulse range over the position range, rounded. A
  // position range wider than 32 bits is shifted down to 32 bits first, so the
  // slope keeps 32 bits of precision. The pulse range fits in 16 bits, so
  // shifting it up 32 bits can't overflow.
  auto const position_range =
    static_cast<hal::u64>(m_high) - static_cast<hal::u64>(m_low);
  if (position_range != 0) {
    m_shift =
      static_cast<hal::u8>(std::max(std::bit_width(position_range), 32) - 32);
    auto const shifted_range = position_range >> m_shift;
    auto const pulse_range = static_cast<hal::u64>(
      (high_pulse > m_low_pulse) ? (high_pulse - m_low_pulse)
                                 : (m_low_pulse - high_pulse));
    auto const slope = static_cast<hal::i64>(
      ((pulse_range << 32U) + (shifted_range / 2)) / shifted_range);
    m_microseconds_per_microdegree =
      (high_pulse >= m_low_pulse) ? slope : -slope;
  }

  // Halving each end first keeps the sum from overflowing.
  m_pulse = pulse_at((m_low / 2) + (m_high / 2));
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
  m_pulse = pulse_at(std::clamp(
    p_position.numerical_value_in(hal::microdegrees::unit), m_low, m_high));
  send_pulse();
}

rc_servo::position_range_t rc_servo::driver_position_range()
{
  return { .min = { m_low, hal::microdegrees::unit },
           .max = { m_high, hal::microdegrees::unit } };
}

hal::u32 rc_servo::pulse_at(hal::i64 p_position) const
{
  // The offset is under 2^32 after the shift, so offset * slope is about the
  // pulse range times 2^32, which fits in 64 bits. The pulse itself, in 32.32
  // fixed point, is never negative, so the signed change is added as unsigned
  // and wraps to the right value. Adding half of 2^32 rounds to the nearest
  // microsecond.
  constexpr hal::u64 half = hal::u64{ 1 } << 31U;
  auto const offset = static_cast<hal::i64>(
    (static_cast<hal::u64>(p_position) - static_cast<hal::u64>(m_low)) >>
    m_shift);
  auto const change =
    static_cast<hal::u64>(offset * m_microseconds_per_microdegree);
  auto const pulse = (hal::u64{ m_low_pulse } << 32U) + change + half;
  return static_cast<hal::u32>(pulse >> 32U);
}

void rc_servo::send_pulse() const
{
  auto const frequency_hz =
    m_pwm.frequency().numerical_value_in(mp_units::si::hertz);
  // The duty cycle is the pulse width over the period: pulse_us * frequency
  // over one million.
  m_pwm.duty_cycle(hal::scale<u32>{ m_pulse * frequency_hz, 1'000'000 });
}
}  // namespace hal::actuator::inline v2
