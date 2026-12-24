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

export module hal.actuator:rmd_mc_x;

import std;

import hal;

namespace hal::actuator::inline v2 {
// TODO(#89): Remove the warning below once this is tested on hardware.
/**
 * @brief MyActuator RMD-X smart servo with an MC-X motor driver, over CAN
 *
 * Implements version 3.6 of the RMD-X servo motor control protocol. Each
 * command is one 8-byte CAN frame to ID 0x140 + the motor's ID, and the motor
 * answers each one with a frame from ID 0x240 + the motor's ID.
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
 * when you ask for it. The reply to a velocity or position command carries the
 * temperature, torque current, speed and angle, so a control loop gets that
 * data without asking for it.
 *
 * # Units
 *
 * Every value is at the output shaft, after the gearbox: the motor applies its
 * own reduction ratio. Commands take integers, `hal::microdegrees` and
 * `hal::microdegrees_per_second`, and round them to the protocol's steps with
 * no float math. `feedback_t`'s functions report in the same units.
 *
 * Its `raw_*()` functions return the values exactly as the motor reports
 * them. For example, `raw_multi_turn_angle()` counts 0.01 degree steps, so a
 * raw angle of 36,000 is 360 degrees, or 360,000,000 microdegrees.
 *
 * # Wiring
 *
 * The CAN bus must run at the motor's baud rate, 1 Mbit/s. The constructor
 * sets the mask filter it gets to accept only the motor's replies, from
 * 0x240 + `settings::id`, so give each motor its own filter.
 *
 * Usage:
 *
 * ```cpp
 * using namespace mp_units::angular::unit_symbols;
 * using mp_units::si::unit_symbols::s;
 * hal::actuator::rmd_mc_x mc_x(transceiver, interrupt, filter, clock, lock,
 *                              { .id = 1 });
 * mc_x.velocity(60 * deg / s);
 * mc_x.request(hal::actuator::rmd_mc_x::read::multi_turn_angle);
 * hal::microdegrees const angle = mc_x.feedback().multi_turn_angle();
 * ```
 *
 * @warning Not tested on hardware yet.
 */
export class rmd_mc_x final : private hal::can_receive_callback
{
public:
  /// Requests that read the motor's state into `feedback()`
  enum class read : hal::byte
  {
    /// Updates the multi-turn angle
    multi_turn_angle = 0x92,
    /// Updates the temperature, brake state, voltage and error flags
    status_1 = 0x9A,
    /// Updates the temperature, torque current, speed and angle
    status_2 = 0x9C,
  };

  /// Commands that change the state of the motor as a whole
  enum class system : hal::byte
  {
    /// Turn the motor off and clear its running state. The next velocity or
    /// position command turns it back on.
    off = 0x80,
    /// Stop the motor but stay in the current control mode
    stop = 0x81,
  };

  /**
   * @brief The motor's latest replies, as the bytes the motor sent
   *
   * The interrupt only copies bytes in. Each function decodes its field when
   * called, so a field you never read costs nothing.
   *
   * The functions without `raw_` return the units the commands take. The
   * `raw_` functions return the motor's own units.
   */
  struct feedback_t
  {
    /// Bytes 1 to 7 of one reply. Byte 0 is the command the reply answers.
    using reply_bytes = std::array<hal::byte, 7>;

    /// Number of replies received. Compare two readings to tell whether a
    /// new reply arrived in between.
    hal::u32 replies = 0;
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
    /// @return hal::i32 - angle of the output shaft since the motor's zero
    /// position, in 0.01 degree steps. Positive is clockwise.
    [[nodiscard]] hal::i32 raw_multi_turn_angle() const;

    /// @return hal::microdegrees - angle of the output shaft from status 2 or
    /// a command's reply, in whole degrees. `multi_turn_angle()` is finer.
    [[nodiscard]] hal::microdegrees angle() const;
    /// @return hal::i16 - angle of the output shaft from status 2 or a
    /// command's reply, in whole degrees, from -32,767 to 32,767
    [[nodiscard]] hal::i16 raw_angle() const;

    /// @return hal::microdegrees_per_second - speed of the output shaft
    [[nodiscard]] hal::microdegrees_per_second speed() const;
    /// @return hal::i16 - speed of the output shaft, in degrees per second
    [[nodiscard]] hal::i16 raw_speed() const;

    /// @return hal::microamperes - torque current
    [[nodiscard]] hal::microamperes torque_current() const;
    /// @return hal::i16 - torque current, in 0.01 A steps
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

    /// @return true - if the last brake command released the brake
    [[nodiscard]] bool brake_released() const;

    /// @return hal::u16 - the error flags. The functions below each read one.
    [[nodiscard]] hal::u16 error_state() const;
    /// @return true - if the motor has stalled
    [[nodiscard]] bool stalled() const;
    /// @return true - if the supply voltage is too low
    [[nodiscard]] bool low_voltage() const;
    /// @return true - if the supply voltage is too high
    [[nodiscard]] bool over_voltage() const;
    /// @return true - if the current is too high
    [[nodiscard]] bool over_current() const;
    /// @return true - if the motor draws more power than it's rated for
    [[nodiscard]] bool power_overrun() const;
    /// @return true - if the motor turns faster than it's rated for
    [[nodiscard]] bool over_speed() const;
    /// @return true - if the motor is too hot
    [[nodiscard]] bool over_temperature() const;
    /// @return true - if the encoder's calibration failed
    [[nodiscard]] bool encoder_calibration_error() const;
  };

  /// Configuration of one motor
  struct settings
  {
    /// The motor's ID, from 1 to 32. The motor listens on CAN ID 0x140 + this
    /// and replies from 0x240 + this.
    hal::u8 id = 1;
    /// The longest time to wait for a reply after sending a command
    hal::time_duration reply_timeout = std::chrono::milliseconds(10);
  };

  /**
   * @brief Connect to a motor
   *
   * Reads status 1 and waits for the reply, to check that the motor is there.
   * The motor keeps whatever it was doing.
   *
   * @param p_transceiver - the CAN bus the motor is on
   * @param p_interrupt - receive interrupt of the same bus. The driver
   * subscribes to the motor's replies for its whole lifetime.
   * @param p_filter - a hardware filter of the same bus. The constructor sets
   * it to accept only the motor's replies, and doesn't change it after that.
   * @param p_clock - measures the reply timeout
   * @param p_lock - held for each exchange with the motor. Share one lock
   * between every context that uses this driver, or pass a
   * `hal::no_op_lock` when only one context does.
   * @param p_settings - the motor's ID and reply timeout
   * @throws hal::argument_out_of_domain - if `p_settings.id` is not 1 to 32
   * @throws hal::subscription_busy - if `p_interrupt` already has a
   * subscriber
   * @throws hal::timed_out - if the motor doesn't reply within the reply
   * timeout
   */
  rmd_mc_x(hal::ref<hal::can_transceiver> p_transceiver
           [[clang::lifetimebound]],
           hal::ref<hal::can_interrupt> p_interrupt [[clang::lifetimebound]],
           hal::can_mask_filter& p_filter,
           hal::ref<hal::steady_clock> p_clock [[clang::lifetimebound]],
           hal::ref<hal::basic_lock> p_lock [[clang::lifetimebound]],
           settings const& p_settings);

  rmd_mc_x(rmd_mc_x const&) = delete;
  rmd_mc_x& operator=(rmd_mc_x const&) = delete;
  rmd_mc_x(rmd_mc_x&&) = delete;
  rmd_mc_x& operator=(rmd_mc_x&&) = delete;
  ~rmd_mc_x() = default;

  /**
   * @brief Spin the output shaft at a speed
   *
   * Returns once the command is sent, without waiting for its reply.
   *
   * @param p_speed - speed of the output shaft. Positive is clockwise,
   * looking at the shaft. Rounded to the protocol's 0.01 degree per second
   * steps, and clamped to what the protocol can carry.
   * @throws hal::timed_out - if the last command got no reply within the
   * reply timeout. This command isn't sent then.
   */
  void velocity(hal::microdegrees_per_second p_speed);

  /**
   * @brief Move the output shaft to a position
   *
   * The motor plans the move itself, within the speed limit. Returns once the
   * command is sent, without waiting for its reply.
   *
   * @param p_position - position of the output shaft, measured from the
   * motor's zero position. Rounded to the protocol's 0.01 degree steps, and
   * clamped to what the protocol can carry.
   * @param p_max_speed - the fastest the output shaft may turn on the way.
   * Its sign is ignored. Rounded to whole degrees per second, and clamped to
   * what the protocol can carry.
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

  /**
   * @brief An RMD MC-X motor as a `hal::velocity_servo`
   *
   * `position()` moves the output shaft to a position at the speed set by
   * `configure()`.
   *
   * The position and speed getters each request fresh data from the motor and
   * wait for the reply.
   *
   * `enable(false)` turns the motor off. The motor runs again on the next
   * `position()`, so `enable(true)` sends nothing.
   */
  class velocity_servo final : public hal::velocity_servo
  {
  public:
    /**
     * @brief Control a motor as a servo
     *
     * @param p_mc_x - the motor. It must outlive the servo.
     * @param p_settings - the speed of position moves. Its sign is ignored.
     * Speeds above `velocity_range().max` saturate at it.
     */
    velocity_servo(hal::ref<rmd_mc_x> p_mc_x [[clang::lifetimebound]],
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

    hal::ref<rmd_mc_x> m_mc_x;
    hal::microdegrees_per_second m_velocity;
  };

  /**
   * @brief An RMD MC-X motor as a `hal::motor`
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
     * @param p_mc_x - the motor. It must outlive this object.
     * @param p_max_speed - speed of the output shaft at 100% power. Its sign
     * is ignored.
     */
    motor(hal::ref<rmd_mc_x> p_mc_x [[clang::lifetimebound]],
          hal::microdegrees_per_second p_max_speed);
    motor(motor const&) = delete;
    motor& operator=(motor const&) = delete;
    motor(motor&&) = delete;
    motor& operator=(motor&&) = delete;

  private:
    void driver_power(hal::spercent16 p_power) override;

    hal::ref<rmd_mc_x> m_mc_x;
    /// Speed at 100% power, in microdegrees per second, from 0 to 2^47
    hal::i64 m_max_speed;
  };

  /**
   * @brief An RMD MC-X motor as a `hal::velocity_motor`
   *
   * `velocity()` returns once the command is sent, without waiting for its
   * reply. `status()` requests the speed from the motor and waits for the
   * reply. Every speed is at the output shaft.
   *
   * `enable(false)` turns the motor off. It runs again on the next velocity
   * command, so `enable(true)` sends nothing.
   */
  class velocity_motor final : public hal::velocity_motor
  {
  public:
    /**
     * @brief Control a motor by velocity
     *
     * @param p_mc_x - the motor. It must outlive this object.
     * @param p_max_velocity - the motor's top speed at the output shaft, which
     * `velocity_range()` reports and faster commands saturate at. Its sign is
     * ignored. A speed above what a speed command can carry is lowered to it.
     */
    velocity_motor(hal::ref<rmd_mc_x> p_mc_x [[clang::lifetimebound]],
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

    hal::ref<rmd_mc_x> m_mc_x;
    hal::microdegrees_per_second m_max_velocity;
  };

  /**
   * @brief An RMD MC-X motor's multi-turn angle as a `hal::rotation_sensor`
   *
   * An infinite, absolute sensor. `read()` returns the output shaft's angle
   * since the motor's zero position, in its 0.01 degree steps, so 36,000
   * counts make one turn.
   *
   * `read()` requests the angle from the motor and waits for the reply.
   */
  class rotation_sensor final : public hal::rotation_sensor
  {
  public:
    /**
     * @brief Read a motor's angle
     *
     * @param p_mc_x - the motor. It must outlive this object.
     */
    explicit rotation_sensor(hal::ref<rmd_mc_x> p_mc_x
                             [[clang::lifetimebound]]);
    rotation_sensor(rotation_sensor const&) = delete;
    rotation_sensor& operator=(rotation_sensor const&) = delete;
    rotation_sensor(rotation_sensor&&) = delete;
    rotation_sensor& operator=(rotation_sensor&&) = delete;

  private:
    hal::i64 driver_read() override;
    hal::rotation_scale driver_scale() override;

    hal::ref<rmd_mc_x> m_mc_x;
  };

  /**
   * @brief An RMD MC-X motor's temperature as a `hal::temperature_sensor`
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
     * @param p_mc_x - the motor. It must outlive this object.
     */
    explicit temperature_sensor(hal::ref<rmd_mc_x> p_mc_x
                                [[clang::lifetimebound]]);
    temperature_sensor(temperature_sensor const&) = delete;
    temperature_sensor& operator=(temperature_sensor const&) = delete;
    temperature_sensor(temperature_sensor&&) = delete;
    temperature_sensor& operator=(temperature_sensor&&) = delete;

  private:
    hal::nanokelvin driver_read() override;

    hal::ref<rmd_mc_x> m_mc_x;
  };

  /**
   * @brief An RMD MC-X motor's speed as a `hal::angular_velocity_sensor`
   *
   * The motor reports the output shaft's speed in whole degrees per second.
   * Positive is clockwise.
   *
   * `read()` requests status 2 from the motor and waits for the reply.
   */
  class angular_velocity_sensor final : public hal::angular_velocity_sensor
  {
  public:
    /**
     * @brief Read a motor's sensor
     *
     * @param p_mc_x - the motor. It must outlive this object.
     */
    explicit angular_velocity_sensor(hal::ref<rmd_mc_x> p_mc_x
                                     [[clang::lifetimebound]]);
    angular_velocity_sensor(angular_velocity_sensor const&) = delete;
    angular_velocity_sensor& operator=(angular_velocity_sensor const&) = delete;
    angular_velocity_sensor(angular_velocity_sensor&&) = delete;
    angular_velocity_sensor& operator=(angular_velocity_sensor&&) = delete;

  private:
    hal::microdegrees_per_second driver_read() override;

    hal::ref<rmd_mc_x> m_mc_x;
  };

  /**
   * @brief An RMD MC-X motor's torque current as a `hal::current_sensor`
   *
   * The motor reports it in 0.01 A steps, which are exactly 10,000 µA. The
   * sign follows the direction of the torque.
   *
   * `read()` requests status 2 from the motor and waits for the reply.
   */
  class current_sensor final : public hal::current_sensor
  {
  public:
    /**
     * @brief Read a motor's sensor
     *
     * @param p_mc_x - the motor. It must outlive this object.
     */
    explicit current_sensor(hal::ref<rmd_mc_x> p_mc_x [[clang::lifetimebound]]);
    current_sensor(current_sensor const&) = delete;
    current_sensor& operator=(current_sensor const&) = delete;
    current_sensor(current_sensor&&) = delete;
    current_sensor& operator=(current_sensor&&) = delete;

  private:
    hal::microamperes driver_read() override;

    hal::ref<rmd_mc_x> m_mc_x;
  };

  /**
   * @brief An RMD MC-X motor's supply voltage as a `hal::volt_sensor`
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
     * @param p_mc_x - the motor. It must outlive this object.
     */
    explicit volt_sensor(hal::ref<rmd_mc_x> p_mc_x [[clang::lifetimebound]]);
    volt_sensor(volt_sensor const&) = delete;
    volt_sensor& operator=(volt_sensor const&) = delete;
    volt_sensor(volt_sensor&&) = delete;
    volt_sensor& operator=(volt_sensor&&) = delete;

  private:
    hal::microvolts driver_read() override;

    hal::ref<rmd_mc_x> m_mc_x;
  };

private:
  /// Decode a reply from the motor. Runs in interrupt context.
  void callback(hal::can_message const& p_message) noexcept override;
  /// Wait until the last command has its reply, then send this one. The lock
  /// must be held.
  void send(std::array<hal::byte, 8> const& p_payload);
  /// Wait until the last command sent has its reply. The lock must be held.
  void wait_for_reply();
  /// The CAN ID the motor replies from
  [[nodiscard]] hal::u32 reply_id() const;

  hal::ref<hal::can_transceiver> m_transceiver;
  hal::ref<hal::steady_clock> m_clock;
  hal::ref<hal::basic_lock> m_lock;
  hal::notifier m_notifier;
  feedback_t m_feedback{};
  hal::u64 m_deadline = 0;
  hal::time_duration m_reply_timeout;
  hal::u32 m_command_id;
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
