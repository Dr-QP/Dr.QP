// Copyright (c) 2017-2025 Anton Matosov
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/clock.hpp>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "drqp_control/DrQp.h"
#include "drqp_control/RobotConfig.h"
#include "drqp_serial/SerialProtocol.h"
#include "drqp_a1_16_driver/ServoProtocol.h"

namespace drqp_control
{

class a1_16_hardware_interface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(a1_16_hardware_interface);

  /// Time between two attempts to set the limits of a servo that did not confirm them.
  static constexpr std::chrono::milliseconds kLimitsRetryInterval{1000};
  /// Duration of the first move of a servo that is turned on later than requested.
  static constexpr std::chrono::milliseconds kCatchUpTime{1000};

  a1_16_hardware_interface();
  ~a1_16_hardware_interface();

  /**
   * @brief Initialization callback for hardware interface.
   * @param params Initialization parameters, including the hardware information for the system.
   * @return Callback return indicating success or error.
   */
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) override;

  /**
   * @brief Callback for activating the hardware interface.
   * @param previous_state Previous lifecycle state.
   * @return Callback return indicating success or error.
   */
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State& previous_state) override;

  /**
   * @brief Callback for deactivating the hardware interface.
   * @param previous_state Previous lifecycle state.
   * @return Callback return indicating success or error.
   */
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State& previous_state) override;

  /**
   * @brief Callback for configuring the hardware interface.
   * @param previous_state Previous lifecycle state.
   * @return Callback return indicating success or error.
   */
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;

  /**
   * @brief Reads data from the hardware.
   * @param time Current time.
   * @param period Duration since the last read.
   * @return Hardware interface return type indicating success or error.
   */
  hardware_interface::return_type read(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /**
   * @brief Writes data to the hardware.
   * @param time Current time.
   * @param period Duration since the last write.
   * @return Hardware interface return type indicating success or error.
   */
  hardware_interface::return_type write(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  RobotConfig robotConfig_;

  enum class ServoTorque : uint8_t {
    // The servo can still hold torque from before this process started
    Unknown = 0,
    Off = 1,
    On = 2,
    Reboot = 3,
  };
  std::array<ServoTorque, kServoIdMax> torqueIsOn_{};

  // Progress of turning on the torque of a servo
  struct TurnOn
  {
    std::chrono::steady_clock::time_point retryTime{};     // after a failure, else zero
    std::chrono::steady_clock::time_point catchUpUntil{};  // end of the first move when late
    bool isLate = false;
  };
  std::array<TurnOn, kServoIdMax> turnOn_{};
  std::unique_ptr<SerialProtocol> servoSerial_;

  size_t servoIndexLastRead_ = 0;

  using ServoPtr = std::unique_ptr<ServoProtocol>;
  ServoPtr makeServo(uint8_t id);
  bool useMockServo_ = false;

  struct BatteryParams
  {
    float min;
    float max;
    uint8_t sourceServoId;
  } batteryParams_;
  rclcpp::Clock logThrottleClock_{RCL_STEADY_TIME};
  hardware_interface::return_type readBatteryVoltage();

  hardware_interface::return_type readServoStatus(uint8_t servoId);

  /**
   * @brief Sets the torque and position limits of a servo.
   *
   * The servo keeps them in RAM, so it returns to full torque after each reboot or power loss.
   * @return Why the servo did not confirm the torque limit. Empty when it did.
   */
  std::string applyServoLimits(uint8_t servoId);

  /// Turns on the torque of the servos that confirm their limits. The others have to ask again.
  void turnOnServos(
    std::vector<RobotConfig::ServoValues> requests, std::chrono::milliseconds period);

  void reportCommandedPosition(const RobotConfig::ServoValues& servoValues);
};
}  // namespace drqp_control
