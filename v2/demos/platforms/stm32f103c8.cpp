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
import hal.arm_mcu.stm32f1;
import hal.arm_mcu.cortex_m;

namespace resources {
hal::static_ref<hal::steady_clock> clock()
{
  static hal::cortex_m::dwt_counter counter(
    hal::stm32f1::frequency(hal::stm32f1::peripheral::cpu));
  return counter;
}

hal::static_ref<hal::output_pin> status_led()
{
  static hal::stm32f1::output_pin led({ .port = 'C', .pin = 13 });
  return led;
}

hal::static_ref<hal::serial> console()
{
  static std::array<hal::byte, 128> receive_buffer{};
  static hal::stm32f1::usart usart1(hal::stm32f1::peripheral::usart1,
                                    receive_buffer);
  return usart1;
}

/// TIM3 with only PB1 (CH4): MicroMod A1, pin 38
using timer3_pwm = hal::stm32f1::pwm<hal::stm32f1::timer3::pb1>;

hal::static_ref<timer3_pwm> timer3()
{
  static timer3_pwm pwm3;
  return pwm3;
}

hal::static_ref<hal::pwm16> pwm()
{
  return timer3();
}

hal::pwm16_channel servo_pwm()
{
  return timer3()->channel<hal::stm32f1::timer3::pb1>();
}

hal::static_ref<hal::serial> servo_serial()
{
  using mp_units::si::unit_symbols::Hz;
  static std::array<hal::byte, 64> receive_buffer{};
  // TX on PA2 and RX on PA3
  static hal::stm32f1::usart usart2(hal::stm32f1::peripheral::usart2,
                                    receive_buffer,
                                    { .baud_rate = 57'600 * Hz });
  return usart2;
}

namespace {
hal::static_ref<hal::stm32f1::can> can_device()
{
  static hal::no_op_lock lock;
  // PB8/PB9: the CAN pins on the MicroMod connector. 1 Mbit/s is the RMD
  // motors' default.
  static hal::stm32f1::can can1(
    lock,
    { .pins = hal::stm32f1::can_pins::pb9_pb8,
      .baud_rate = 1'000'000 * mp_units::si::hertz });
  return can1;
}
}  // namespace

hal::static_ref<hal::can_transceiver> can_transceiver()
{
  static std::array<hal::can_message, 16> receive_buffer{};
  static hal::stm32f1::can::transceiver transceiver(can_device(),
                                                    receive_buffer);
  return transceiver;
}

hal::static_ref<hal::can_interrupt> can_interrupt()
{
  static hal::stm32f1::can::interrupt interrupt(can_device());
  return interrupt;
}

hal::static_ref<hal::can_mask_filter> can_mask_filter()
{
  static hal::stm32f1::can::mask_filters filters(can_device());
  return filters[0];
}
}  // namespace resources

void initialize_platform()
{
  hal::cortex_m::initialize_interrupts<hal::stm32f1::irq::max>();

  // Run the MCU at its maximum clock speed: the 8 MHz crystal times 9 gives
  // 72 MHz.
  hal::stm32f1::configure_clocks(hal::stm32f1::clock_tree{
    .high_speed_external = 8 * mp_units::si::unit_symbols::MHz,
    .pll = {
      .enable = true,
      .source = hal::stm32f1::pll_source::high_speed_external,
      .multiply = hal::stm32f1::pll_multiply::multiply_by_9,
    },
    .system_clock = hal::stm32f1::system_clock_select::pll,
    .ahb = {
      .divider = hal::stm32f1::ahb_divider::divide_by_1,
      .apb1 = {
        .divider = hal::stm32f1::apb_divider::divide_by_2,
      },
      .apb2 = {
        .divider = hal::stm32f1::apb_divider::divide_by_1,
      },
    },
  });

  hal::stm32f1::release_jtag_pins();

  // hal::sleep_for(), which the demos use, sleeps the
  // CPU with WFI, woken by SysTick. Constructed after the clocks are
  // configured, since SysTick counts CPU cycles. The waiter installs itself
  // when constructed. It has a clock of its own, because an interrupt must not
  // read the same one.
  static hal::cortex_m::systick_timer timer(
    hal::stm32f1::frequency(hal::stm32f1::peripheral::cpu));
  static hal::cortex_m::dwt_counter wait_clock(
    hal::stm32f1::frequency(hal::stm32f1::peripheral::cpu));
  static hal::cortex_m::wfi_waiter waiter(timer, wait_clock);

  // std::printf(), std::getchar() and the rest of stdio use the console. It's
  // constructed after the clocks, since its baud rate depends on them.
  hal::cortex_m::connect_stdio(resources::console());
}
