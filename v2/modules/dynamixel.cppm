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

export module hal.actuator:dynamixel;

import std;

import hal;

namespace hal::actuator::inline v2 {
// TODO(#87): Remove the warning below once this is tested on hardware.
/**
 * @brief A bus of Robotis Dynamixel servos that speak Protocol 1.0
 *
 * Dynamixel servos share one half-duplex serial line. The application sends
 * an instruction packet to one servo's ID, and that servo answers with a
 * status packet. Each servo on the bus is a `dynamixel::servo`, constructed
 * from the bus.
 *
 * Protocol: https://emanual.robotis.com/docs/en/dxl/protocol1/
 *
 * # One exchange at a time
 *
 * Every call that talks to a servo holds the lock, sends its instruction and
 * waits for the status packet, so servo objects on one bus can be used from
 * several contexts. While it waits, the bus checks the serial port's
 * `receive_count()` every 100 µs, sleeping with `hal::sleep_for()` in between.
 * If no status packet arrives within `settings::reply_timeout`, the call
 * throws `hal::timed_out`.
 *
 * # Wiring
 *
 * - The serial port must run at the servos' baud rate, 57,600 by default,
 *   with 8 data bits, no parity and 1 stop bit.
 * - The serial port must not receive the bytes it sends. With an RS-485
 *   transceiver, turn its receiver off while it transmits.
 *
 * Usage:
 *
 * ```cpp
 * using mp_units::angular::unit_symbols::deg;
 * hal::actuator::dynamixel bus(serial, clock, lock, {});
 * hal::actuator::dynamixel::servo wrist(bus, 4);
 * wrist.torque_enable(true);
 * wrist.position(150 * deg);
 * ```
 *
 * @warning Not tested on hardware yet.
 */
export class dynamixel final
{
public:
  /// Configuration of the bus
  struct settings
  {
    /// The longest time to wait for a status packet after sending an
    /// instruction
    hal::time_duration reply_timeout = std::chrono::milliseconds(50);
  };

  /**
   * @brief Talk to the servos on a serial port
   *
   * Sends nothing.
   *
   * @param p_serial - the serial port the servos are on
   * @param p_clock - measures the reply timeout
   * @param p_lock - held for each exchange with a servo. Share one lock
   * between every context that uses this bus, or pass a `hal::no_op_lock`
   * when only one context does.
   * @param p_settings - the reply timeout
   */
  dynamixel(hal::ref<hal::serial> p_serial [[clang::lifetimebound]],
            hal::ref<hal::steady_clock> p_clock [[clang::lifetimebound]],
            hal::ref<hal::basic_lock> p_lock [[clang::lifetimebound]],
            settings const& p_settings);

  dynamixel(dynamixel const&) = delete;
  dynamixel& operator=(dynamixel const&) = delete;
  dynamixel(dynamixel&&) = delete;
  dynamixel& operator=(dynamixel&&) = delete;
  ~dynamixel() = default;

  /**
   * @brief Check whether a servo answers at an ID
   *
   * A servo answers a ping whatever its status return level.
   *
   * @param p_id - the ID to ping, from 0 to 253
   * @return true - if a servo answered within the reply timeout
   * @throws hal::argument_out_of_domain - if `p_id` is above 253
   * @throws hal::io_error - if the answer was corrupted
   */
  [[nodiscard]] bool ping(hal::u8 p_id);

  /**
   * @brief Start the queued writes of every servo at once
   *
   * Broadcasts the ACTION instruction. Each servo applies the write it got
   * from `servo::queue_position()` or `servo::queue_write()`. Servos don't
   * answer a broadcast, so this returns once the instruction is sent.
   */
  void action();

  /// One servo on the bus, defined below
  class servo;

private:
  /// Protocol 1.0 instructions this driver sends
  enum class instruction : hal::byte
  {
    ping = 0x01,
    read = 0x02,
    write = 0x03,
    reg_write = 0x04,
    action = 0x05,
  };

  /**
   * @brief Send an instruction packet and wait for the status packet
   *
   * The lock must be held. `p_parameters` then `p_data` are the
   * instruction's parameters.
   *
   * @return std::optional<hal::byte> - the status packet's error flags, or
   * nothing if no status packet arrived within the reply timeout. Nothing,
   * without waiting, for the broadcast ID.
   * @throws hal::io_error - if the status packet was corrupted
   */
  std::optional<hal::byte> exchange(hal::byte p_id,
                                    instruction p_instruction,
                                    std::span<hal::byte const> p_parameters,
                                    std::span<hal::byte const> p_data,
                                    std::span<hal::byte> p_reply);

  hal::ref<hal::serial> m_serial;
  hal::ref<hal::steady_clock> m_clock;
  hal::ref<hal::basic_lock> m_lock;
  hal::time_duration m_reply_timeout;
};

/**
 * @brief One servo on a Dynamixel bus
 *
 * Supports the RX-64 and the MX-64 with Protocol 1.0 firmware, in joint
 * mode. The constructor reads the servo's model number, angle limits and
 * maximum torque.
 *
 * # Units
 *
 * Positions are in `hal::microdegrees`. Position 0 is the clockwise end of
 * the servo's range, and positions grow counterclockwise, looking at the
 * horn.
 *
 * - RX-64: 1,024 steps over 300 degrees, so 512 is 150 degrees.
 * - MX-64: 4,096 steps per turn, so 2,048 is 180 degrees.
 *
 * Speeds are in `hal::microdegrees_per_second`. Positive speeds turn
 * counterclockwise, toward higher positions. One speed step is 0.111 rpm on
 * the RX-64 and 0.114 rpm on the MX-64.
 *
 * Commands round to the nearest step.
 *
 * # Errors
 *
 * Every status packet carries the servo's error flags, and `error()`
 * returns the flags from the latest one. A flag doesn't make the call
 * throw, except the checksum flag: it means the servo got a corrupted
 * instruction and ignored it, so the call throws `hal::io_error`.
 *
 * An overload, for example, makes the servo drop its torque limit to 0 and
 * report the overload flag. Once the cause is gone, any other torque limit
 * restores the torque:
 *
 * ```cpp
 * wrist.queue_position(90 * deg);
 * if (wrist.error().overload()) {
 *   wrist.torque_limit(1.0f);  // 100%
 * }
 * ```
 *
 * @pre The servo's status return level is 2, the default, so it answers
 * every instruction.
 */
class dynamixel::servo final
{
public:
  /// The servo models this driver supports, by model number
  enum class model_t : hal::u16
  {
    rx_64 = 64,
    mx_64 = 310,
  };

  /// The error flags of a status packet
  struct error_t
  {
    /// The flags as the servo sent them. The functions below each read one.
    hal::byte flags = 0;

    /// @return true - if the supply voltage is outside the servo's limits
    [[nodiscard]] bool input_voltage() const;
    /// @return true - if a goal position was outside the angle limits
    [[nodiscard]] bool angle_limit() const;
    /// @return true - if the servo is hotter than its temperature limit
    [[nodiscard]] bool overheating() const;
    /// @return true - if an instruction's value was out of range
    [[nodiscard]] bool range() const;
    /// @return true - if the servo got an instruction with a bad checksum
    [[nodiscard]] bool checksum() const;
    /// @return true - if the load is more than the torque limit can hold
    [[nodiscard]] bool overload() const;
    /// @return true - if the instruction is unknown, or an ACTION came
    /// without a queued write
    [[nodiscard]] bool instruction() const;
  };

  /// The range of positions the servo may move to
  struct angle_limits_t
  {
    /// The clockwise limit
    hal::microdegrees min;
    /// The counterclockwise limit
    hal::microdegrees max;
  };

  /**
   * @brief Connect to the servo at an ID
   *
   * Reads the model number, the angle limits and the maximum torque.
   *
   * @param p_bus - the bus the servo is on. It must outlive the servo.
   * @param p_id - the servo's ID, from 0 to 253
   * @throws hal::argument_out_of_domain - if `p_id` is above 253
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the answer was corrupted
   * @throws hal::no_such_device - if the servo isn't a supported model
   */
  servo(hal::ref<dynamixel> p_bus [[clang::lifetimebound]], hal::u8 p_id);

  servo(servo const&) = delete;
  servo& operator=(servo const&) = delete;
  servo(servo&&) = delete;
  servo& operator=(servo&&) = delete;
  ~servo() = default;

  /// @return hal::u8 - the servo's ID
  [[nodiscard]] hal::u8 id() const;

  /// @return model_t - the servo's model
  [[nodiscard]] model_t model() const;

  /**
   * @brief Move to a position
   *
   * @param p_position - the goal position. Positions outside the angle
   * limits saturate at them.
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void position(hal::microdegrees p_position);

  /**
   * @brief Queue a move, to start at the bus's next `action()`
   *
   * Queue moves on several servos, then call `action()`, and they all start
   * together.
   *
   * @param p_position - the goal position. Positions outside the angle
   * limits saturate at them.
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void queue_position(hal::microdegrees p_position);

  /**
   * @brief Read the present position
   *
   * @return hal::microdegrees - the present position
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  [[nodiscard]] hal::microdegrees position();

  /**
   * @brief Set the speed of moves
   *
   * @param p_speed - the speed. Its sign is ignored. Speeds below one step
   * round up to it, and speeds above 1,023 steps saturate at them.
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void moving_speed(hal::microdegrees_per_second p_speed);

  /**
   * @brief Read the present speed
   *
   * @return hal::microdegrees_per_second - the present speed. Positive is
   * counterclockwise.
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  [[nodiscard]] hal::microdegrees_per_second speed();

  /**
   * @brief Read whether the servo is moving
   *
   * @return true - if the servo is moving toward its goal position
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  [[nodiscard]] bool is_moving();

  /**
   * @brief Read the servo's temperature
   *
   * @return hal::nanokelvin - the temperature, in whole degrees Celsius
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  [[nodiscard]] hal::nanokelvin temperature();

  /**
   * @brief Read the supply voltage
   *
   * @return hal::microvolts - the supply voltage, in steps of 0.1 V
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  [[nodiscard]] hal::microvolts voltage();

  /**
   * @brief Turn the motor's torque on or off
   *
   * With the torque off, the horn turns freely.
   *
   * @param p_enable - true to turn the torque on
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void torque_enable(bool p_enable);

  /**
   * @brief Limit the torque the motor may use
   *
   * The servo sets it to its maximum torque at power-on.
   *
   * @param p_limit - the share of the maximum torque, in 1,023 steps
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void torque_limit(hal::upercent16 p_limit);

  /**
   * @brief Turn the servo's LED on or off
   *
   * @param p_on - true to turn the LED on
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void led(bool p_on);

  /**
   * @brief Set the range of positions the servo may move to
   *
   * Writes the clockwise and counterclockwise angle limits to the servo's
   * EEPROM, which keeps them through power cycles.
   *
   * @param p_limits - the new limits. They saturate at the model's range,
   * and their order doesn't matter.
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void angle_limits(angle_limits_t const& p_limits);

  /**
   * @brief The range of positions the servo may move to
   *
   * Read by the constructor and kept up to date by `angle_limits()`. Writing
   * the limits with `write()` doesn't update it.
   *
   * @return angle_limits_t - the angle limits
   */
  [[nodiscard]] angle_limits_t angle_limits() const;

  /// @return error_t - the error flags from the servo's latest status packet
  [[nodiscard]] error_t error() const;

  /**
   * @brief Read bytes from the servo's control table
   *
   * Control tables:
   *
   * - RX-64: https://emanual.robotis.com/docs/en/dxl/rx/rx-64/
   * - MX-64: https://emanual.robotis.com/docs/en/dxl/mx/mx-64/
   *
   * @param p_address - the address of the first byte
   * @param p_data - where to put the bytes. Its size is how many to read.
   * @throws hal::message_size - if `p_data` is longer than 253 bytes
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void read(hal::byte p_address, std::span<hal::byte> p_data);

  /**
   * @brief Write bytes to the servo's control table
   *
   * @param p_address - the address of the first byte
   * @param p_data - the bytes to write
   * @throws hal::message_size - if `p_data` is longer than 252 bytes
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void write(hal::byte p_address, std::span<hal::byte const> p_data);

  /**
   * @brief Queue a write to the servo's control table, to happen at the
   * bus's next `action()`
   *
   * A servo holds one queued write. A second one replaces the first.
   *
   * @param p_address - the address of the first byte
   * @param p_data - the bytes to write
   * @throws hal::message_size - if `p_data` is longer than 252 bytes
   * @throws hal::timed_out - if the servo doesn't answer within the reply
   * timeout
   * @throws hal::io_error - if the instruction or its answer was corrupted
   */
  void queue_write(hal::byte p_address, std::span<hal::byte const> p_data);

  /**
   * @brief A Dynamixel servo as a `hal::velocity_servo`
   *
   * Every call is one exchange with the servo, so it can throw
   * `hal::timed_out` and `hal::io_error`, as the servo's own functions do.
   *
   * - `position()` saturates at the servo's angle limits, which
   *   `position_range()` reports.
   * - `configure()` sends the speed to the servo right away, so it also
   *   changes the speed of a move in progress.
   * - `enable(false)` turns the torque off, so the horn turns freely.
   * - `enable(true)` turns the torque on. If an overload or another alarm set
   *   the servo's torque limit to 0, it first restores the limit last set with
   *   `servo::torque_limit()`, or the servo's maximum torque if none was. The
   *   servo stops again if the cause is still there.
   *
   * Usage:
   *
   * ```cpp
   * using velocity_servo = hal::actuator::dynamixel::servo::velocity_servo;
   * hal::actuator::dynamixel::servo wrist(bus, 4);
   * velocity_servo wrist_servo(wrist, { .velocity = 10 * rev / min });
   * wrist_servo.position(150 * deg);
   * ```
   */
  class velocity_servo final : public hal::velocity_servo
  {
  public:
    /// What the constructor does with the motor's torque
    enum class torque : hal::u8
    {
      /// Leave the torque as it is: off after the servo powers on, but maybe
      /// still on if only the microcontroller was reset
      unchanged,
      /// Turn the torque on, as `enable(true)` does
      on,
    };

    /**
     * @brief Control a Dynamixel servo through the interface
     *
     * Sends the speed, then turns the torque on.
     *
     * To decide when the torque turns on, pass `torque::unchanged`, then call
     * `enable(true)` when the servo should hold its position:
     *
     * ```cpp
     * using torque = velocity_servo::torque;
     * velocity_servo wrist_servo(
     *   wrist, { .velocity = 10 * rev / min }, torque::unchanged);
     * ```
     *
     * @param p_servo - the servo. It must outlive this object.
     * @param p_settings - the speed of position moves. Its sign is ignored.
     * Speeds above `velocity_range().max` saturate at it.
     * @param p_torque - whether to turn the torque on or leave it as it is
     * @throws hal::timed_out - if the servo doesn't answer within the reply
     * timeout
     * @throws hal::io_error - if an instruction or its answer was corrupted
     */
    velocity_servo(hal::ref<servo> p_servo [[clang::lifetimebound]],
                   hal::velocity_servo::settings const& p_settings,
                   torque p_torque = torque::on);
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

    /// Turn the torque on, restoring the torque limit if an alarm cleared it
    void turn_on();

    hal::ref<servo> m_servo;
  };

  /**
   * @brief A Dynamixel servo's position as a `hal::rotation_sensor`
   *
   * A finite, absolute sensor. `read()` returns the present position in the
   * servo's own steps, from its clockwise end: 0 to 1,023 over 300 degrees on
   * the RX-64, and 0 to 4,095 over a turn on the MX-64.
   *
   * `read()` asks the servo and waits for its answer, so it can throw
   * `hal::timed_out` and `hal::io_error`.
   */
  class rotation_sensor final : public hal::rotation_sensor
  {
  public:
    /**
     * @brief Read a servo's sensor
     *
     * @param p_servo - the servo. It must outlive this object.
     */
    explicit rotation_sensor(hal::ref<servo> p_servo [[clang::lifetimebound]]);
    rotation_sensor(rotation_sensor const&) = delete;
    rotation_sensor& operator=(rotation_sensor const&) = delete;
    rotation_sensor(rotation_sensor&&) = delete;
    rotation_sensor& operator=(rotation_sensor&&) = delete;

  private:
    hal::i64 driver_read() override;
    hal::rotation_scale driver_scale() override;

    hal::ref<servo> m_servo;
  };

  /**
   * @brief A Dynamixel servo's speed as a `hal::angular_velocity_sensor`
   *
   * Positive is counterclockwise.
   *
   * `read()` asks the servo and waits for its answer, so it can throw
   * `hal::timed_out` and `hal::io_error`.
   */
  class angular_velocity_sensor final : public hal::angular_velocity_sensor
  {
  public:
    /**
     * @brief Read a servo's sensor
     *
     * @param p_servo - the servo. It must outlive this object.
     */
    explicit angular_velocity_sensor(hal::ref<servo> p_servo
                                     [[clang::lifetimebound]]);
    angular_velocity_sensor(angular_velocity_sensor const&) = delete;
    angular_velocity_sensor& operator=(angular_velocity_sensor const&) = delete;
    angular_velocity_sensor(angular_velocity_sensor&&) = delete;
    angular_velocity_sensor& operator=(angular_velocity_sensor&&) = delete;

  private:
    hal::microdegrees_per_second driver_read() override;

    hal::ref<servo> m_servo;
  };

  /**
   * @brief A Dynamixel servo's temperature as a `hal::temperature_sensor`
   *
   * The servo reports whole degrees Celsius.
   *
   * `read()` asks the servo and waits for its answer, so it can throw
   * `hal::timed_out` and `hal::io_error`.
   */
  class temperature_sensor final : public hal::temperature_sensor
  {
  public:
    /**
     * @brief Read a servo's sensor
     *
     * @param p_servo - the servo. It must outlive this object.
     */
    explicit temperature_sensor(hal::ref<servo> p_servo
                                [[clang::lifetimebound]]);
    temperature_sensor(temperature_sensor const&) = delete;
    temperature_sensor& operator=(temperature_sensor const&) = delete;
    temperature_sensor(temperature_sensor&&) = delete;
    temperature_sensor& operator=(temperature_sensor&&) = delete;

  private:
    hal::nanokelvin driver_read() override;

    hal::ref<servo> m_servo;
  };

  /**
   * @brief A Dynamixel servo's supply voltage as a `hal::volt_sensor`
   *
   * The servo reports it in steps of 0.1 V.
   *
   * `read()` asks the servo and waits for its answer, so it can throw
   * `hal::timed_out` and `hal::io_error`.
   */
  class volt_sensor final : public hal::volt_sensor
  {
  public:
    /**
     * @brief Read a servo's sensor
     *
     * @param p_servo - the servo. It must outlive this object.
     */
    explicit volt_sensor(hal::ref<servo> p_servo [[clang::lifetimebound]]);
    volt_sensor(volt_sensor const&) = delete;
    volt_sensor& operator=(volt_sensor const&) = delete;
    volt_sensor(volt_sensor&&) = delete;
    volt_sensor& operator=(volt_sensor&&) = delete;

  private:
    hal::microvolts driver_read() override;

    hal::ref<servo> m_servo;
  };

private:
  /// Send an instruction to the servo and wait for its status packet
  void exchange(instruction p_instruction,
                hal::byte p_address,
                std::span<hal::byte const> p_data,
                std::span<hal::byte> p_reply);
  /// The goal position step for a position, saturated at the angle limits
  [[nodiscard]] hal::u16 goal_position(hal::microdegrees p_position) const;

  hal::ref<dynamixel> m_bus;
  /// Replaced by the model the constructor reads
  model_t m_model = model_t::rx_64;
  /// The angle limits, in position steps
  hal::u16 m_min_position = 0;
  hal::u16 m_max_position = 0;
  /// The torque limit to restore after an alarm: the last one set, or the
  /// servo's maximum torque
  hal::u16 m_torque_limit = 0;
  hal::u8 m_id;
  hal::byte m_error = 0;
};
}  // namespace hal::actuator::inline v2
