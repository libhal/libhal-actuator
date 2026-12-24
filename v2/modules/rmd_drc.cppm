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

export module hal.actuator:rmd_drc;

import std;

import hal;

namespace hal::actuator::inline v2 {
// TODO(#88): Remove the warning below once this is tested on hardware.
/**
 * @brief MyActuator RMD smart servo with a DRC motor driver, over CAN
 *
 * Implements version 1.62 of the RMD servo motor control protocol. Each
 * command is one 8-byte CAN frame to ID 0x140 + the motor's ID, and the motor
 * answers each one with a frame from the same ID.
 *
 * # One command in flight
 *
 * Motors stop answering correctly when they get a new command before they
 * have answered the last one. So the driver keeps at most one command in
 * flight per motor:
 *
 * - `velocity()` and `position()` send their command and return without
 *   waiting for the reply.
 * - Any call that sends while the last command has no reply yet waits first,
 *   until the reply arrives or `settings::reply_timeout` passes since the last
 *   command was sent.
 * - `request()` and `system_control()` send, then wait for their own reply.
 *
 * Commanding several motors in a loop therefore overlaps each motor's reply
 * time with the frames for the others.
 *
 * Replies arrive through the `hal::can_interrupt`. The interrupt only copies
 * each reply's bytes into `feedback()`; its member functions decode a field
 * when you ask for it. The reply to a velocity or position
 * command carries the temperature, torque current, speed and encoder, so a
 * control loop gets that data without asking for it.
 *
 * # Units
 *
 * Commands take speeds and positions at the output shaft, after the gearbox,
 * as integers: `hal::microdegrees` and `hal::microdegrees_per_second`. The
 * driver multiplies them by `settings::gear_ratio` for the motor and rounds
 * to the protocol's steps, with no float math. `feedback_t`'s functions
 * report in the same units, also at the output shaft.
 *
 * Its `raw_*()` functions return the values exactly as the motor reports
 * them, at the motor shaft. For example, `raw_multi_turn_angle()` counts 0.01
 * degree steps of the motor shaft, so with a gear ratio of 6, a raw angle of
 * 36,000 is 60 degrees, or 60,000,000 microdegrees, at the output shaft.
 *
 * # Wiring
 *
 * The CAN bus must run at the motor's baud rate, 1 Mbit/s by default. The
 * constructor sets the mask filter it gets to accept only the motor's ID,
 * 0x140 + `settings::id`, so give each motor its own filter.
 *
 * Usage:
 *
 * ```cpp
 * using namespace mp_units::angular::unit_symbols;
 * using mp_units::si::unit_symbols::s;
 * hal::actuator::rmd_drc drc(transceiver, interrupt, filter, clock, lock,
 *                            { .id = 1, .gear_ratio = 6 });
 * drc.velocity(60 * deg / s);
 * drc.request(hal::actuator::rmd_drc::read::multi_turn_angle);
 * hal::microdegrees const angle = drc.feedback().multi_turn_angle();
 * ```
 *
 * @warning Not tested on hardware yet.
 */
export class rmd_drc final : private hal::can_receive_callback
{
public:
  /// Requests that read the motor's state into `feedback()`
  enum class read : hal::byte
  {
    /// Updates the multi-turn angle
    multi_turn_angle = 0x92,
    /// Updates the temperature, voltage and error flags
    status_1 = 0x9A,
    /// Updates the temperature, torque current, speed and encoder
    status_2 = 0x9C,
  };

  /// Commands that change the state of the motor as a whole
  enum class system : hal::byte
  {
    /// Turn the motor off and clear its running state
    off = 0x80,
    /// Stop the motor but keep its running state
    stop = 0x81,
    /// Resume the motor after `stop`
    running = 0x88,
    /// Clear the motor's error flags. The motor keeps a
    /// flag set while its cause is still present.
    clear_error_flags = 0x9B,
  };

  /**
   * @brief The motor's latest replies, as the bytes the motor sent
   *
   * The interrupt only copies bytes in. Each function decodes its field when
   * called, so a field you never read costs nothing.
   *
   * The functions without `raw_` return the output shaft in the units the
   * commands take. The `raw_` functions return the motor's own units at the
   * motor shaft.
   */
  struct feedback_t
  {
    /// Bytes 1 to 7 of one reply. Byte 0 is the command the reply answers.
    using reply_bytes = std::array<hal::byte, 7>;

    /// Number of replies received. Compare two readings to tell whether a
    /// new reply arrived in between.
    hal::u32 replies = 0;
    /// Turns of the motor shaft per turn of the output shaft
    hal::u16 gear_ratio = 1;
    /// The latest reply to `read::multi_turn_angle`
    reply_bytes multi_turn_angle_reply{};
    /// The latest reply to `read::status_1`
    reply_bytes status_1_reply{};
    /// The latest reply to `read::status_2`, a velocity command or a position
    /// command, which all share one layout
    reply_bytes status_2_reply{};
    /// Which status reply came last, for `temperature()`: 1 or 2
    hal::u8 latest_status = 2;

    /// @return hal::microdegrees - angle of the output shaft since the
    /// motor's zero position. Positive is clockwise.
    [[nodiscard]] hal::microdegrees multi_turn_angle() const;
    /// @return hal::i64 - angle of the motor shaft since its zero position,
    /// in 0.01 degree steps. Positive is clockwise.
    [[nodiscard]] hal::i64 raw_multi_turn_angle() const;

    /// @return hal::microdegrees_per_second - speed of the output shaft
    [[nodiscard]] hal::microdegrees_per_second speed() const;
    /// @return hal::i16 - speed of the motor shaft, in degrees per second
    [[nodiscard]] hal::i16 raw_speed() const;

    /// @return hal::microamperes - torque current
    [[nodiscard]] hal::microamperes torque_current() const;
    /// @return hal::i16 - torque current, from -2048 to 2048 for -33 A to
    /// 33 A
    [[nodiscard]] hal::i16 raw_torque_current() const;

    /// @return hal::microvolts - supply voltage
    [[nodiscard]] hal::microvolts voltage() const;
    /// @return hal::u16 - supply voltage, in 0.1 V steps
    [[nodiscard]] hal::u16 raw_voltage() const;

    /// @return hal::nanokelvin - motor temperature, from the later of the
    /// two status replies
    [[nodiscard]] hal::nanokelvin temperature() const;
    /// @return hal::i8 - motor temperature, in degrees Celsius
    [[nodiscard]] hal::i8 raw_temperature() const;

    /// @return hal::u16 - single-turn encoder position of the motor shaft,
    /// from 0 to the encoder's resolution, which depends on the motor model
    [[nodiscard]] hal::u16 encoder() const;

    /// @return hal::u8 - the error flags. See `low_voltage()` and
    /// `over_temperature()`.
    [[nodiscard]] hal::u8 error_state() const;
    /// @return true - if the motor has stopped because its supply voltage is
    /// too low
    [[nodiscard]] bool low_voltage() const;
    /// @return true - if the motor has stopped because it is too hot
    [[nodiscard]] bool over_temperature() const;
  };

  /// Configuration of one motor
  struct settings
  {
    /// The motor's ID, from 1 to 32. The motor uses CAN ID 0x140 + this.
    hal::u8 id = 1;
    /// Turns of the motor shaft per turn of the output shaft
    hal::u16 gear_ratio = 1;
    /// The longest time to wait for a reply after sending a command
    hal::time_duration reply_timeout = std::chrono::milliseconds(10);
  };

  /**
   * @brief Connect to a motor and start it
   *
   * Sends `system::off`, then `system::running`, and waits for both replies.
   *
   * @param p_transceiver - the CAN bus the motor is on
   * @param p_interrupt - receive interrupt of the same bus. The driver
   * subscribes to the motor's replies for its whole lifetime.
   * @param p_filter - a hardware filter of the same bus. The constructor sets
   * it to accept only the motor's ID, and doesn't change it after that.
   * @param p_clock - measures the reply timeout
   * @param p_lock - held for each exchange with the motor. Share one lock
   * between every context that uses this driver, or pass a
   * `hal::no_op_lock` when only one context does.
   * @param p_settings - the motor's ID, gear ratio and reply timeout
   * @throws hal::argument_out_of_domain - if `p_settings.id` is not 1 to 32,
   * or the gear ratio is 0
   * @throws hal::subscription_busy - if `p_interrupt` already has a
   * subscriber
   * @throws hal::timed_out - if the motor doesn't reply within the reply
   * timeout
   */
  rmd_drc(hal::ref<hal::can_transceiver> p_transceiver [[clang::lifetimebound]],
          hal::ref<hal::can_interrupt> p_interrupt [[clang::lifetimebound]],
          hal::can_mask_filter& p_filter,
          hal::ref<hal::steady_clock> p_clock [[clang::lifetimebound]],
          hal::ref<hal::basic_lock> p_lock [[clang::lifetimebound]],
          settings const& p_settings);

  rmd_drc(rmd_drc const&) = delete;
  rmd_drc& operator=(rmd_drc const&) = delete;
  rmd_drc(rmd_drc&&) = delete;
  rmd_drc& operator=(rmd_drc&&) = delete;
  ~rmd_drc() = default;

  /**
   * @brief Spin the output shaft at a speed
   *
   * Returns once the command is sent, without waiting for its reply.
   *
   * @param p_speed - speed of the output shaft. Positive is clockwise,
   * looking at the shaft. Rounded to the protocol's 0.01 degree per second
   * steps at the motor shaft, and clamped to what the protocol can carry.
   * @throws hal::timed_out - if the last command got no reply within the
   * reply timeout. This command isn't sent then.
   */
  void velocity(hal::microdegrees_per_second p_speed);

  /**
   * @brief Move the output shaft to a position
   *
   * Returns once the command is sent, without waiting for its reply.
   *
   * @param p_position - position of the output shaft, measured from the
   * motor's zero position. Rounded to the protocol's 0.01 degree steps at
   * the motor shaft, and clamped to what the protocol can carry.
   * @param p_max_speed - the fastest the output shaft may turn on the way.
   * Its sign is ignored. Rounded to whole degrees per second at the motor
   * shaft, and clamped to what the protocol can carry.
   * @throws hal::timed_out - if the last command got no reply within the
   * reply timeout. This command isn't sent then.
   */
  void position(hal::microdegrees p_position,
                hal::microdegrees_per_second p_max_speed);

  /**
   * @brief Read part of the motor's state into `feedback()`
   *
   * Waits for the reply.
   *
   * @param p_read - what to read
   * @throws hal::timed_out - if the last command or this request got no reply
   * within the reply timeout
   */
  void request(read p_read);

  /**
   * @brief Send a command that changes the state of the whole motor
   *
   * Waits for the reply.
   *
   * @param p_command - the command to send
   * @throws hal::timed_out - if the last command or this one got no reply
   * within the reply timeout
   */
  void system_control(system p_command);

  /**
   * @brief The motor's latest replies
   *
   * Safe to call while replies arrive. The copy is never a mix of two
   * replies.
   *
   * @return feedback_t - a copy of the latest replies
   */
  [[nodiscard]] feedback_t feedback() const;

  /// @return hal::u16 - turns of the motor shaft per turn of the output shaft
  [[nodiscard]] hal::u16 gear_ratio() const noexcept
  {
    return m_feedback.gear_ratio;
  }

  /**
   * @brief An RMD DRC motor as a `hal::velocity_servo`
   *
   * `position()` moves the output shaft to a position at the speed set by
   * `configure()`. Every position, speed and range is at the output shaft.
   *
   * The position and speed getters each request fresh data from the motor and
   * wait for the reply.
   */
  class velocity_servo final : public hal::velocity_servo
  {
  public:
    /**
     * @brief Control a motor as a servo
     *
     * @param p_drc - the motor. It must outlive the servo.
     * @param p_settings - the speed of position moves, at the output shaft.
     * Its sign is ignored.
     * Speeds above `velocity_range().max` saturate at it.
     */
    velocity_servo(hal::ref<rmd_drc> p_drc [[clang::lifetimebound]],
                   hal::velocity_servo::settings const& p_settings);
    velocity_servo(velocity_servo const&) = delete;
    velocity_servo& operator=(velocity_servo const&) = delete;
    velocity_servo(velocity_servo&&) = delete;
    velocity_servo& operator=(velocity_servo&&) = delete;

  private:
    void driver_enable(bool p_state) override;
    void driver_position(hal::microdegrees p_target_position) override;
    position_range_t driver_position_range() override;
    hal::microdegrees driver_position() override;
    bool driver_is_moving() override;
    void driver_configure(
      hal::velocity_servo::settings const& p_settings) override;
    status_t driver_status() override;
    range_t driver_velocity_range() override;

    hal::ref<rmd_drc> m_drc;
    hal::microdegrees_per_second m_velocity;
  };

  /**
   * @brief An RMD DRC motor as a `hal::motor`
   *
   * Power is a speed command: 100% spins the output shaft at the maximum
   * speed given to the constructor, -100% spins it at that speed the other
   * way, and 0% holds it still. `power()` returns once the command is sent,
   * without waiting for its reply.
   */
  class motor final : public hal::motor
  {
  public:
    /**
     * @brief Control a motor by power
     *
     * @param p_drc - the motor. It must outlive this object.
     * @param p_max_speed - speed of the output shaft at 100% power. Its sign
     * is ignored.
     */
    motor(hal::ref<rmd_drc> p_drc [[clang::lifetimebound]],
          hal::microdegrees_per_second p_max_speed);
    motor(motor const&) = delete;
    motor& operator=(motor const&) = delete;
    motor(motor&&) = delete;
    motor& operator=(motor&&) = delete;

  private:
    void driver_power(hal::spercent16 p_power) override;

    hal::ref<rmd_drc> m_drc;
    /// Speed at 100% power, in microdegrees per second, from 0 to 2^47
    hal::i64 m_max_speed;
  };

  /**
   * @brief An RMD DRC motor as a `hal::velocity_motor`
   *
   * `velocity()` returns once the command is sent, without waiting for its
   * reply. `status()` requests the speed from the motor and waits for the
   * reply. Every speed is at the output shaft.
   */
  class velocity_motor final : public hal::velocity_motor
  {
  public:
    /**
     * @brief Control a motor by velocity
     *
     * @param p_drc - the motor. It must outlive this object.
     * @param p_max_velocity - the motor's top speed at the output shaft, which
     * `velocity_range()` reports and faster commands saturate at. Its sign is
     * ignored. A speed above what a speed command can carry is lowered to it.
     */
    velocity_motor(hal::ref<rmd_drc> p_drc [[clang::lifetimebound]],
                   hal::microdegrees_per_second p_max_velocity);
    velocity_motor(velocity_motor const&) = delete;
    velocity_motor& operator=(velocity_motor const&) = delete;
    velocity_motor(velocity_motor&&) = delete;
    velocity_motor& operator=(velocity_motor&&) = delete;

  private:
    void driver_enable(bool p_state) override;
    void driver_velocity(hal::microdegrees_per_second p_velocity) override;
    status_t driver_status() override;
    range_t driver_velocity_range() override;

    hal::ref<rmd_drc> m_drc;
    hal::microdegrees_per_second m_max_velocity;
  };

  /**
   * @brief An RMD DRC motor's multi-turn angle as a `hal::rotation_sensor`
   *
   * An infinite, absolute sensor. `read()` returns the motor shaft's angle
   * since the motor's zero position, in its 0.01 degree steps. `scale()`
   * accounts for the gear ratio, so the angle it converts to is the output
   * shaft's: 36,000 times the gear ratio, rounded, counts make one turn.
   *
   * `read()` requests the angle from the motor and waits for the reply.
   */
  class rotation_sensor final : public hal::rotation_sensor
  {
  public:
    /**
     * @brief Read a motor's angle
     *
     * @param p_drc - the motor. It must outlive this object.
     */
    explicit rotation_sensor(hal::ref<rmd_drc> p_drc [[clang::lifetimebound]]);
    rotation_sensor(rotation_sensor const&) = delete;
    rotation_sensor& operator=(rotation_sensor const&) = delete;
    rotation_sensor(rotation_sensor&&) = delete;
    rotation_sensor& operator=(rotation_sensor&&) = delete;

  private:
    hal::i64 driver_read() override;
    hal::rotation_scale driver_scale() override;

    hal::ref<rmd_drc> m_drc;
  };

  /**
   * @brief An RMD DRC motor's temperature as a `hal::temperature_sensor`
   *
   * The motor reports whole degrees Celsius.
   *
   * `read()` requests status 1 from the motor and waits for the reply.
   */
  class temperature_sensor final : public hal::temperature_sensor
  {
  public:
    /**
     * @brief Read a motor's sensor
     *
     * @param p_drc - the motor. It must outlive this object.
     */
    explicit temperature_sensor(hal::ref<rmd_drc> p_drc
                                [[clang::lifetimebound]]);
    temperature_sensor(temperature_sensor const&) = delete;
    temperature_sensor& operator=(temperature_sensor const&) = delete;
    temperature_sensor(temperature_sensor&&) = delete;
    temperature_sensor& operator=(temperature_sensor&&) = delete;

  private:
    hal::nanokelvin driver_read() override;

    hal::ref<rmd_drc> m_drc;
  };

  /**
   * @brief An RMD DRC motor's speed as a `hal::angular_velocity_sensor`
   *
   * The speed is the output shaft's, in microdegrees per second. The motor
   * reports its own shaft's speed in whole degrees per second; this multiplies
   * it by 1,000,000 / gear ratio, which the constructor rounds to a whole
   * number once, so a read does no division. The rounding is off by at most
   * 0.5 µ°/s per °/s, far below the motor's 1 °/s steps. Positive is
   * clockwise.
   *
   * `read()` requests status 2 from the motor and waits for the reply.
   */
  class angular_velocity_sensor final : public hal::angular_velocity_sensor
  {
  public:
    /**
     * @brief Read a motor's sensor
     *
     * @param p_drc - the motor. It must outlive this object.
     */
    explicit angular_velocity_sensor(hal::ref<rmd_drc> p_drc
                                     [[clang::lifetimebound]]);
    angular_velocity_sensor(angular_velocity_sensor const&) = delete;
    angular_velocity_sensor& operator=(angular_velocity_sensor const&) = delete;
    angular_velocity_sensor(angular_velocity_sensor&&) = delete;
    angular_velocity_sensor& operator=(angular_velocity_sensor&&) = delete;

  private:
    hal::microdegrees_per_second driver_read() override;

    hal::ref<rmd_drc> m_drc;
  };

  /**
   * @brief An RMD DRC motor's torque current as a `hal::current_sensor`
   *
   * The motor reports -2,048 to 2,048 for -33 A to 33 A, so one step is
   * 16,113.28125 µA. Readings round to the nearest microampere. The sign
   * follows the direction of the torque.
   *
   * `read()` requests status 2 from the motor and waits for the reply.
   */
  class current_sensor final : public hal::current_sensor
  {
  public:
    /**
     * @brief Read a motor's sensor
     *
     * @param p_drc - the motor. It must outlive this object.
     */
    explicit current_sensor(hal::ref<rmd_drc> p_drc [[clang::lifetimebound]]);
    current_sensor(current_sensor const&) = delete;
    current_sensor& operator=(current_sensor const&) = delete;
    current_sensor(current_sensor&&) = delete;
    current_sensor& operator=(current_sensor&&) = delete;

  private:
    hal::microamperes driver_read() override;

    hal::ref<rmd_drc> m_drc;
  };

  /**
   * @brief An RMD DRC motor's supply voltage as a `hal::volt_sensor`
   *
   * The motor reports it in 0.1 V steps, which are exactly 100,000 µV.
   *
   * `read()` requests status 1 from the motor and waits for the reply.
   */
  class volt_sensor final : public hal::volt_sensor
  {
  public:
    /**
     * @brief Read a motor's sensor
     *
     * @param p_drc - the motor. It must outlive this object.
     */
    explicit volt_sensor(hal::ref<rmd_drc> p_drc [[clang::lifetimebound]]);
    volt_sensor(volt_sensor const&) = delete;
    volt_sensor& operator=(volt_sensor const&) = delete;
    volt_sensor(volt_sensor&&) = delete;
    volt_sensor& operator=(volt_sensor&&) = delete;

  private:
    hal::microvolts driver_read() override;

    hal::ref<rmd_drc> m_drc;
  };

private:
  /// Decode a reply from the motor. Runs in interrupt context.
  void callback(hal::can_message const& p_message) noexcept override;
  /// Wait until the last command has its reply, then send this one. The lock
  /// must be held.
  void send(std::array<hal::byte, 8> const& p_payload);
  /// Wait until the last command sent has its reply. The lock must be held.
  void wait_for_reply();

  hal::ref<hal::can_transceiver> m_transceiver;
  hal::ref<hal::steady_clock> m_clock;
  hal::ref<hal::basic_lock> m_lock;
  hal::notifier m_notifier;
  feedback_t m_feedback{};
  hal::u64 m_deadline = 0;
  hal::time_duration m_reply_timeout;
  hal::u32 m_id;
  /// Incremented before and after each update of `m_feedback` by the
  /// interrupt, so an odd value means an update is in progress.
  hal::u32 volatile m_sequence = 0;
  /// The first byte of the reply the last command is waiting for, or 0 when
  /// no command is in flight.
  hal::byte volatile m_awaited_reply = 0;
  /// Destroyed first, so the interrupt stops calling back before the rest of
  /// the driver goes away.
  hal::subscription m_subscription;
};
}  // namespace hal::actuator::inline v2
