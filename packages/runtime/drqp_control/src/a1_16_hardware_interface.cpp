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

#include "drqp_control/a1_16_hardware_interface.h"
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <rclcpp/logging.hpp>

#include "drqp_serial/SerialFactory.h"
#include "drqp_a1_16_driver/XYZrobotServo.h"
#include "drqp_a1_16_driver/MockServo.h"

namespace drqp_control
{
namespace
{
/// Shortens the serial timeout while waiting for the reply of a servo. A servo replies within a
/// few milliseconds, and one without power must not hold up the commands of the other servos.
class ReplyTimeout
{
public:
  explicit ReplyTimeout(SerialProtocol* serial) : serial_(serial)
  {
    if (serial_) {
      timeout_ = serial_->getTimeout();
      serial_->setTimeout(timeout_ / 10);
    }
  }
  ~ReplyTimeout()
  {
    if (serial_) {
      serial_->setTimeout(timeout_);
    }
  }
  ReplyTimeout(const ReplyTimeout&) = delete;
  ReplyTimeout& operator=(const ReplyTimeout&) = delete;

private:
  SerialProtocol* serial_;
  std::chrono::milliseconds timeout_{};
};
}  // namespace

a1_16_hardware_interface::a1_16_hardware_interface() {}
a1_16_hardware_interface::~a1_16_hardware_interface() = default;

std::string get_param(
  const std::unordered_map<std::string, std::string>& parameters, const std::string& key)
{
  if (parameters.count(key) == 0) {
    throw std::runtime_error("Missing parameter " + key);
  }
  return parameters.at(key);
}

bool get_bool_param(
  const std::unordered_map<std::string, std::string>& parameters, const std::string& key)
{
  auto value = get_param(parameters, key);
  if (value != "True" && value != "False") {
    throw std::runtime_error(
      "Invalid boolean value '" + value + "' for parameter '" + key +
      "'. Expected 'True' or 'False'.");
  }
  return value == "True";
}

a1_16_hardware_interface::ServoPtr a1_16_hardware_interface::makeServo(uint8_t id)
{
  if (useMockServo_) {
    return std::make_unique<MockServo>(id);
  }
  return std::make_unique<XYZrobotServo>(*servoSerial_, id);
}

hardware_interface::CallbackReturn a1_16_hardware_interface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams& params)
{
  const auto status = hardware_interface::SystemInterface::on_init(params);
  if (status != hardware_interface::CallbackReturn::SUCCESS) {
    RCLCPP_FATAL(get_logger(), "Failed to initialize hardware interface.");
    return status;
  }

  // Parsing of the parameters may throw (e.g. a mandatory <param> is missing). Per the ros2_control
  // lifecycle convention on_init must report failure by returning CallbackReturn::ERROR rather than
  // letting the exception escape, so the whole parsing body is guarded.
  try {
    for (const hardware_interface::ComponentInfo& joint : info_.joints) {
      for (const auto& commandInterface : joint.command_interfaces) {
        if (commandInterface.name == hardware_interface::HW_IF_POSITION) {
          uint8_t servoId = std::stoi(get_param(commandInterface.parameters, "servo_id"));
          robotConfig_.addServo(
            RobotConfig::ServoJointParams{
              .joint_name = joint.name,
              .servo_id = servoId,
              .inverted = get_bool_param(commandInterface.parameters, "inverted"),
              .offset_radians = std::stod(get_param(commandInterface.parameters, "offset_rads")),
              .max_torque = std::stod(get_param(commandInterface.parameters, "max_torque")),
              .min_angle_radians = std::stod(get_param(commandInterface.parameters, "min")),
              .max_angle_radians = std::stod(get_param(commandInterface.parameters, "max")),
              .initial_position_radians =
                std::stod(get_param(commandInterface.parameters, "initial_position_rads")),
            });
        }
      }
    }

    auto deviceAddress = get_param(info_.hardware_parameters, "device_address");
    RCLCPP_INFO(get_logger(), "Connecting to %s", deviceAddress.c_str());
    if (deviceAddress == "mock_servo") {
      useMockServo_ = true;
    } else {
      useMockServo_ = false;
      servoSerial_ = makeSerialForDevice(deviceAddress);
      servoSerial_->begin(std::stoi(get_param(info_.hardware_parameters, "baud_rate")));
    }

    for (const hardware_interface::ComponentInfo& sensor : info_.sensors) {
      for (const auto& stateInterface : sensor.state_interfaces) {
        if (stateInterface.name == "battery_voltage") {
          batteryParams_.sourceServoId =
            std::stoi(get_param(stateInterface.parameters, "servo_id"));
          batteryParams_.min = std::stod(stateInterface.min);
          batteryParams_.max = std::stod(stateInterface.max);
          RCLCPP_INFO(
            get_logger(),
            "Battery voltage source servo id: %i. Voltage min: %f, max: %f, initial: %s",
            batteryParams_.sourceServoId, batteryParams_.min, batteryParams_.max,
            stateInterface.initial_value.c_str());
        }
      }
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "Failed to initialize hardware interface: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn a1_16_hardware_interface::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn a1_16_hardware_interface::on_deactivate(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn a1_16_hardware_interface::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
  // Reset all interfaces to 0.0
  for (const auto& [name, descr] : joint_state_interfaces_) {
    set_state(name, 0.0);
  }
  for (const auto& [name, descr] : joint_command_interfaces_) {
    set_command(name, 0.0);
  }

  try {
    // Read all servos and configure their limits.
    for (const auto servoId : robotConfig_.getServoIds()) {
      readServoStatus(servoId);

      const auto limits = robotConfig_.getServoLimits(servoId);
      if (!limits) {
        RCLCPP_ERROR(get_logger(), "Failed to get servo limits for servo %i", servoId);
        continue;
      }
      ServoPtr servo = makeServo(servoId);

      if (useMockServo_) {
        servo->writeInitialPosition(limits->initial_position);
      }
      // The servo can still hold the position limits of an older configuration
      servo->writeMinMaxPositionRam(limits->min_position, limits->max_position);
      const std::string error = applyServoLimits(servoId);
      if (!error.empty()) {
        RCLCPP_ERROR(
          get_logger(), "Servo %i did not confirm its torque limit: %s", servoId, error.c_str());
      } else {
        RCLCPP_INFO(
          get_logger(), "Servo %i: Max PWM: %i, Min position: %i, Max position: %i ", servoId,
          limits->max_pwm, limits->min_position, limits->max_position);
      }
    }
    // Set commands to the current servo position
    for (const auto& jointName : robotConfig_.getJointNames()) {
      const auto position = get_state(jointName + "/position");
      set_command(jointName + "/position", position);
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "Failed to configure hardware interface: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::string a1_16_hardware_interface::applyServoLimits(uint8_t servoId)
{
  const auto limits = robotConfig_.getServoLimits(servoId);
  if (!limits) {
    return "it has no limits in the configuration";
  }

  const ReplyTimeout replyTimeout(servoSerial_.get());
  ServoPtr servo = makeServo(servoId);
  std::string error;
  int timeouts = 0;
  // A lost reply is read again. A servo that does not answer twice has no power.
  for (int reads = 0; reads < 3 && timeouts < 2; ++reads) {
    try {
      const uint16_t maxPwm = servo->readMaxPwmRam();
      if (servo->isFailed()) {
        error = to_string(servo->getLastError());
        continue;
      }
      if (maxPwm == limits->max_pwm) {
        return "";
      }
      error = "its max PWM is " + std::to_string(maxPwm);
      // The torque limit goes last, because it is the one that is read back
      servo->writeMinMaxPositionRam(limits->min_position, limits->max_position);
      servo->writeMaxPwmRam(limits->max_pwm);
    } catch (const std::exception& e) {
      // The serial port throws on a timeout
      error = e.what();
      ++timeouts;
    }
  }
  return error;
}

hardware_interface::return_type a1_16_hardware_interface::readServoStatus(uint8_t servoId)
{
  try {
    const ReplyTimeout replyTimeout(servoSerial_.get());
    ServoPtr servo = makeServo(servoId);

    if (servoId == batteryParams_.sourceServoId) {
      readBatteryVoltage();
    }

    XYZrobotServoStatus status = servo->readStatus();
    if (servo->isFailed()) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), logThrottleClock_, 5000, "Failed to read status for servo %i: %s", servoId,
        to_string(servo->getLastError()).c_str());
      return hardware_interface::return_type::OK;
    }

    auto jointValues = robotConfig_.servoToJoint({servoId, status.position});
    if (!jointValues) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), logThrottleClock_, 5000, "Failed to convert servo %i position to joint",
        servoId);
      return hardware_interface::return_type::OK;
    }
    set_state(jointValues->name + "/position", jointValues->position_as_radians);
    set_state(jointValues->name + "/pwm", status.pwm / 1023.0);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), logThrottleClock_, 5000, "Failed to read servo %i: %s", servoId, e.what());
  } catch (...) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), logThrottleClock_, 5000, "Failed to read servo %i: unknown exception", servoId);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type a1_16_hardware_interface::readBatteryVoltage()
{
  try {
    ServoPtr servo = makeServo(batteryParams_.sourceServoId);

    uint8_t voltage = 0;
    servo->ramRead(offsetof(XYZrobotServoRAM, Voltage), &voltage, sizeof(voltage));
    if (servo->isFailed()) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), logThrottleClock_, 5000, "Failed to read RAM for servo %i: %s",
        batteryParams_.sourceServoId, to_string(servo->getLastError()).c_str());
      return hardware_interface::return_type::OK;
    }
    const double voltageValue = voltage / 16.0;
    set_state("battery_state/battery_voltage", voltageValue);
    return hardware_interface::return_type::OK;
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), logThrottleClock_, 5000, "Failed to read battery voltage: %s", e.what());
  } catch (...) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), logThrottleClock_, 5000, "Failed to read battery voltage: unknown exception");
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type a1_16_hardware_interface::read(
  const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/)
{
  // Read one servo at a time, round robin
  try {
    const auto servoIds = robotConfig_.getServoIds();
    const uint8_t servoId = servoIds[servoIndexLastRead_];
    servoIndexLastRead_ = (servoIndexLastRead_ + 1) % servoIds.size();

    if (torqueIsOn_[servoId] == ServoTorque::On) {
      return hardware_interface::return_type::OK;
    }

    return readServoStatus(servoId);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), logThrottleClock_, 5000, "Failed to read: %s", e.what());
  } catch (...) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), logThrottleClock_, 5000, "Failed to read: unknown exception");
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type a1_16_hardware_interface::write(
  const rclcpp::Time& /*time*/, const rclcpp::Duration& period)
{
  ServoPtr servo = makeServo(XYZrobotServo::kBroadcastId);

  const auto now = std::chrono::steady_clock::now();

  std::vector<IJogData> iposCmd;
  iposCmd.reserve(robotConfig_.numServos());
  std::vector<RobotConfig::ServoValues> turnOnRequests;
  for (const auto& jointName : robotConfig_.getJointNames()) {
    auto effort = get_command(jointName + "/effort");
    effort = safeClamp(effort, -1.0, 1.0);

    auto pos = get_command(jointName + "/position");

    auto servoValues = robotConfig_.jointToServo({jointName, pos});
    assert(servoValues);
    uint8_t servoCommand = SET_POSITION_CONTROL;
    if (effort < 0.0) {
      turnOn_[servoValues->id] = {};
      if (torqueIsOn_[servoValues->id] == ServoTorque::Reboot) {
        // Servo is already rebooting, no need to do anything
        continue;
      }
      torqueIsOn_[servoValues->id] = ServoTorque::Reboot;
      ServoPtr servo = makeServo(servoValues->id);
      servo->reboot();
      continue;
    } else if (effort < 0.1) {
      turnOn_[servoValues->id] = {};
      if (torqueIsOn_[servoValues->id] == ServoTorque::Off) {
        // Servo is already off, no need to do anything
        continue;
      }
      torqueIsOn_[servoValues->id] = ServoTorque::Off;
      servoCommand = SET_TORQUE_OFF;
    } else if (torqueIsOn_[servoValues->id] != ServoTorque::On) {
      turnOnRequests.push_back(*servoValues);
      continue;
    } else if (now < turnOn_[servoValues->id].catchUpUntil) {
      // A new position would end the slow first move
      continue;
    }

    iposCmd.emplace_back(
      IJogData{
        servoValues->position, servoCommand, servoValues->id,
        toPlaytime(period.to_chrono<std::chrono::milliseconds>())});

    if (torqueIsOn_[servoValues->id] == ServoTorque::On) {
      reportCommandedPosition(*servoValues);
    }
  }
  // Goes before the limit checks, because a servo without power holds those up
  servo->sendJogCommand(iposCmd);

  if (!turnOnRequests.empty()) {
    turnOnServos(turnOnRequests, period.to_chrono<std::chrono::milliseconds>());
  }

  return hardware_interface::return_type::OK;
}

void a1_16_hardware_interface::reportCommandedPosition(const RobotConfig::ServoValues& servoValues)
{
  // Convert back, this will handle invertion, clamping and offset
  auto jointState = robotConfig_.servoToJoint(servoValues);
  set_state(jointState->name + "/position", jointState->position_as_radians);
}

void a1_16_hardware_interface::turnOnServos(
  std::vector<RobotConfig::ServoValues> requests, std::chrono::milliseconds period)
{
  // Servos that have not failed go first, so the failing ones cannot keep them waiting
  std::stable_sort(requests.begin(), requests.end(), [this](const auto& a, const auto& b) {
    return turnOn_[a.id].retryTime < turnOn_[b.id].retryTime;
  });

  std::vector<IJogData> commands;
  bool hasFailure = false;
  for (const auto& request : requests) {
    auto& turnOn = turnOn_[request.id];
    const auto now = std::chrono::steady_clock::now();
    // One failure in each cycle, to limit how long the commands of the next cycle wait
    if (hasFailure || now < turnOn.retryTime) {
      turnOn.isLate = true;
      continue;
    }

    const std::string error = applyServoLimits(request.id);
    if (!error.empty()) {
      if (turnOn.retryTime == std::chrono::steady_clock::time_point{}) {
        RCLCPP_ERROR(
          get_logger(),
          "Servo %i did not confirm its torque limit, so its torque stays off for now: %s",
          request.id, error.c_str());
      }
      turnOn.retryTime = std::chrono::steady_clock::now() + kLimitsRetryInterval;
      turnOn.isLate = true;
      hasFailure = true;
      continue;
    }

    if (turnOn.isLate) {
      RCLCPP_WARN(get_logger(), "Servo %i confirmed its torque limit late", request.id);
      // Its goal has moved on, so it gets time to get there
      turnOn.catchUpUntil = now + kCatchUpTime;
    }
    commands.emplace_back(
      IJogData{
        request.position, SET_POSITION_CONTROL_SERVO_ON, request.id,
        toPlaytime(turnOn.isLate ? kCatchUpTime : period)});
    torqueIsOn_[request.id] = ServoTorque::On;
    reportCommandedPosition(request);
  }

  if (!commands.empty()) {
    makeServo(XYZrobotServo::kBroadcastId)->sendJogCommand(commands);
  }
}
}  // namespace drqp_control

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(drqp_control::a1_16_hardware_interface, hardware_interface::SystemInterface)
