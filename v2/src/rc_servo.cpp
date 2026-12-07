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
rc_servo::rc_servo(hal::pwm16_channel p_pwm, settings const& p_settings)
  : m_pwm(p_pwm)
  , m_settings(p_settings)
  , m_position((p_settings.min_position + p_settings.max_position) / 2.0f)
{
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

void rc_servo::driver_position(hal::revolutions p_position)
{
  auto const [low, high] =
    std::minmax(m_settings.min_position, m_settings.max_position);
  m_position = std::clamp(p_position, low, high);
  send_pulse();
}

rc_servo::position_range_t rc_servo::driver_position_range()
{
  auto const [low, high] =
    std::minmax(m_settings.min_position, m_settings.max_position);
  return { .min = low, .max = high };
}

void rc_servo::send_pulse() const
{
  auto const span = m_settings.max_position - m_settings.min_position;
  auto fraction = 0.0f;
  if (span != span.zero()) {
    fraction = ((m_position - m_settings.min_position) / span)
                 .numerical_value_in(mp_units::one);
  }
  auto const min_pulse = static_cast<float>(m_settings.min_pulse.count());
  auto const max_pulse = static_cast<float>(m_settings.max_pulse.count());
  auto const pulse_us = static_cast<u32>(
    std::lround(min_pulse + (fraction * (max_pulse - min_pulse))));
  auto const frequency_hz =
    m_pwm.frequency().numerical_value_in(mp_units::si::hertz);
  // The duty cycle is the pulse width over the period: pulse_us * frequency
  // over one million.
  m_pwm.duty_cycle(hal::scale<u32>{ pulse_us * frequency_hz, 1'000'000 });
}
}  // namespace hal::actuator
