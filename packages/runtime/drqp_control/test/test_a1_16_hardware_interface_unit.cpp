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

// Unit tests for drqp_control::a1_16_hardware_interface that exercise the
// hardware interface in isolation from a running ROS 2 system. The serial
// driver is bypassed via the interface's built-in "mock_servo" device address,
// which swaps in MockServo (see drqp_a1_16_driver/MockServo.h) so no real
// serial port is opened. This complements the full-stack integration test in
// test_a1_16_hardware_interface.py by isolating the hardware-interface logic.

#include <gmock/gmock.h>

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"

#include "drqp_a1_16_driver/MockServo.h"
#include "drqp_control/a1_16_hardware_interface.h"

namespace
{
using drqp_control::a1_16_hardware_interface;
using hardware_interface::CallbackReturn;
using namespace std::chrono_literals;

// Builds a minimal ros2_control URDF describing a single position-controlled
// joint driven through the mock servo. Any per-joint command-interface <param>
// can be dropped by passing its name in omit_param to exercise error handling.
// More joints get servo ids that follow the first one.
std::string makeUrdf(const std::string& omit_param = "", int joint_count = 1)
{
  const std::string params[][2] = {
    {"servo_id", "1"},
    {"inverted", "False"},
    {"offset_rads", "0.0"},
    {"max_torque", "0.25"},
    {"min", "-1.5"},
    {"max", "1.5"},
    {"initial_position_rads", "0.25"},
  };

  std::string links;
  std::string control_joints;
  for (int i = 1; i <= joint_count; ++i) {
    const std::string number = std::to_string(i);

    std::string joint_params;
    for (const auto& kv : params) {
      if (kv[0] == omit_param) {
        continue;
      }
      const std::string value = kv[0] == "servo_id" ? number : kv[1];
      joint_params += "        <param name=\"" + kv[0] + "\">" + value + "</param>\n";
    }

    links += "  <link name=\"link" + number +
             "\"/>\n"
             "  <joint name=\"joint" +
             number +
             "\" type=\"revolute\">\n"
             "    <parent link=\"base_link\"/>\n"
             "    <child link=\"link" +
             number +
             "\"/>\n"
             "    <axis xyz=\"0 0 1\"/>\n"
             "    <limit effort=\"1.0\" velocity=\"1.0\" lower=\"-1.5\" upper=\"1.5\"/>\n"
             "  </joint>\n";
    control_joints += "    <joint name=\"joint" + number +
                      "\">\n"
                      "      <command_interface name=\"position\">\n" +
                      joint_params +
                      "      </command_interface>\n"
                      "      <command_interface name=\"effort\"/>\n"
                      "      <state_interface name=\"position\"/>\n"
                      "      <state_interface name=\"pwm\"/>\n"
                      "    </joint>\n";
  }

  return "<?xml version=\"1.0\"?>\n"
         "<robot name=\"drqp\">\n"
         "  <link name=\"base_link\"/>\n" +
         links +
         "  <ros2_control name=\"drqp_a1_16\" type=\"system\">\n"
         "    <hardware>\n"
         "      <plugin>drqp_control/a1_16_hardware_interface</plugin>\n"
         "      <param name=\"device_address\">mock_servo</param>\n"
         "      <param name=\"baud_rate\">115200</param>\n"
         "    </hardware>\n" +
         control_joints +
         "  </ros2_control>\n"
         "</robot>\n";
}

hardware_interface::HardwareComponentParams makeParams(const std::string& urdf)
{
  const std::vector<hardware_interface::HardwareInfo> infos =
    hardware_interface::parse_control_resources_from_urdf(urdf);
  hardware_interface::HardwareComponentParams params;
  params.hardware_info = infos.at(0);
  params.logger = rclcpp::get_logger("test_a1_16_hardware_interface_unit");
  params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  return params;
}

rclcpp_lifecycle::State inactiveState()
{
  return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
}

// A hardware component may spin up an internal node during init(); make sure
// rclcpp is initialised for the duration of the test program.
class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  void TearDown() override
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};
const ::testing::Environment* const kRclcppEnv =
  ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

TEST(A1_16HardwareInterfaceInit, SucceedsWithValidConfig)
{
  a1_16_hardware_interface hw;
  EXPECT_EQ(hw.init(makeParams(makeUrdf())), CallbackReturn::SUCCESS);
}

TEST(A1_16HardwareInterfaceInit, FailsWhenMandatoryParamMissing)
{
  a1_16_hardware_interface hw;
  // servo_id is required to register the joint; its absence must be reported as
  // an ERROR rather than propagating an exception out of on_init.
  EXPECT_EQ(hw.init(makeParams(makeUrdf("servo_id"))), CallbackReturn::ERROR);
}

TEST(A1_16HardwareInterfaceLifecycle, ActivateAndDeactivateSucceed)
{
  a1_16_hardware_interface hw;
  ASSERT_EQ(hw.init(makeParams(makeUrdf())), CallbackReturn::SUCCESS);

  EXPECT_EQ(hw.on_activate(inactiveState()), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw.on_deactivate(inactiveState()), CallbackReturn::SUCCESS);
}

TEST(A1_16HardwareInterfaceReadWrite, WriteCommandUpdatesPositionState)
{
  a1_16_hardware_interface hw;
  ASSERT_EQ(hw.init(makeParams(makeUrdf())), CallbackReturn::SUCCESS);

  // Allocate the state/command interface storage the callbacks operate on.
  hw.on_export_state_interfaces();
  hw.on_export_command_interfaces();

  ASSERT_EQ(hw.on_configure(inactiveState()), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_activate(inactiveState()), CallbackReturn::SUCCESS);

  const double commanded_position = 0.5;
  hw.set_command("joint1/position", commanded_position);
  hw.set_command("joint1/effort", 1.0);  // effort >= 0.1 keeps torque on

  const rclcpp::Time time{};
  const rclcpp::Duration period = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(hw.write(time, period), hardware_interface::return_type::OK);

  // write() mirrors the commanded position into the position state interface
  // (round-tripped through the servo unit conversion) for torque-on servos.
  EXPECT_NEAR(hw.get_state<double>("joint1/position"), commanded_position, 0.02);

  // A subsequent read() must observe the goal stored by the mock servo.
  ASSERT_EQ(hw.read(time, period), hardware_interface::return_type::OK);
  EXPECT_NEAR(hw.get_state<double>("joint1/position"), commanded_position, 0.02);
}

constexpr uint8_t kServoId = 1;
constexpr uint16_t kMaxPwm = 255;          // max_torque of 0.25 in the URDF
constexpr uint16_t kDefaultMaxPwm = 1023;  // of a servo that has just started

// A servo keeps its limits in RAM, so it loses them with its power.
class A1_16HardwareInterfaceTorqueLimit : public ::testing::Test
{
protected:
  static constexpr int kJointCount = 4;

  void SetUp() override
  {
    MockServo::setReadTimeout(0ms);
    for (int id = 1; id <= kJointCount; ++id) {
      MockServo::setFault(id, MockServo::Fault::None);
      MockServo(id).reboot();
    }
  }

  void TearDown() override
  {
    SetUp();
  }

  void configure(int joint_count = 1)
  {
    jointCount_ = joint_count;
    ASSERT_EQ(hw_.init(makeParams(makeUrdf("", joint_count))), CallbackReturn::SUCCESS);
    hw_.on_export_state_interfaces();
    hw_.on_export_command_interfaces();
    ASSERT_EQ(hw_.on_configure(inactiveState()), CallbackReturn::SUCCESS);
    ASSERT_EQ(hw_.on_activate(inactiveState()), CallbackReturn::SUCCESS);
  }

  // One write cycle with this effort for all joints
  void writeEffort(double effort)
  {
    for (int id = 1; id <= jointCount_; ++id) {
      hw_.set_command("joint" + std::to_string(id) + "/effort", effort);
    }
    ASSERT_EQ(
      hw_.write(rclcpp::Time{}, rclcpp::Duration::from_seconds(0.05)),
      hardware_interface::return_type::OK);
  }

  // The minimum and the maximum
  static std::array<uint16_t, 2> readPositionLimits()
  {
    std::array<uint16_t, 2> limits{};
    MockServo(kServoId).ramRead(
      offsetof(XYZrobotServoRAM, Min_Position), limits.data(), sizeof(limits));
    return limits;
  }

  int jointCount_ = 1;
  a1_16_hardware_interface hw_;
};

TEST_F(A1_16HardwareInterfaceTorqueLimit, IsSetOnConfigure)
{
  configure();

  EXPECT_EQ(MockServo::maxPwm(kServoId), kMaxPwm);
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, ConfigureReplacesOldPositionLimits)
{
  MockServo servo(kServoId);
  servo.writeMaxPwmRam(kMaxPwm);
  servo.writeMinMaxPositionRam(500, 501);

  configure();

  EXPECT_NE(readPositionLimits()[0], 500);
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, IsSetAgainAfterReboot)
{
  configure();
  const auto position_limits = readPositionLimits();
  writeEffort(1.0);
  ASSERT_TRUE(MockServo::isTorqueOn(kServoId));

  writeEffort(-1.0);
  ASSERT_EQ(MockServo::maxPwm(kServoId), kDefaultMaxPwm);
  ASSERT_NE(readPositionLimits(), position_limits);
  writeEffort(0.0);
  writeEffort(1.0);

  EXPECT_EQ(readPositionLimits(), position_limits);

  EXPECT_EQ(MockServo::maxPwm(kServoId), kMaxPwm);
  EXPECT_TRUE(MockServo::isTorqueOn(kServoId));
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, IsSetAgainAfterPowerLossWithTorqueOff)
{
  configure();
  MockServo(kServoId).reboot();

  writeEffort(1.0);

  EXPECT_EQ(MockServo::maxPwm(kServoId), kMaxPwm);
  EXPECT_TRUE(MockServo::isTorqueOn(kServoId));
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, TorqueStaysOffUntilServoConfirmsLimit)
{
  MockServo::setFault(kServoId, MockServo::Fault::Silent);
  configure();

  writeEffort(1.0);
  EXPECT_FALSE(MockServo::isTorqueOn(kServoId));

  MockServo::setFault(kServoId, MockServo::Fault::None);
  std::this_thread::sleep_for(a1_16_hardware_interface::kLimitsRetryInterval);
  writeEffort(1.0);

  EXPECT_EQ(MockServo::maxPwm(kServoId), kMaxPwm);
  EXPECT_TRUE(MockServo::isTorqueOn(kServoId));
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, TorqueStaysOffWhenServoKeepsOldLimit)
{
  MockServo::setFault(kServoId, MockServo::Fault::IgnoresWrites);
  configure();

  writeEffort(1.0);

  EXPECT_FALSE(MockServo::isTorqueOn(kServoId));
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, TorqueStaysOffWhenRepliesAreCorrupt)
{
  configure();
  MockServo::setFault(kServoId, MockServo::Fault::CorruptReplies);

  writeEffort(1.0);

  EXPECT_FALSE(MockServo::isTorqueOn(kServoId));
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, OneBadReplyDoesNotDelayTorque)
{
  configure();
  for (const auto fault : {MockServo::Fault::Silent, MockServo::Fault::CorruptReplies}) {
    writeEffort(0.0);
    ASSERT_FALSE(MockServo::isTorqueOn(kServoId));
    MockServo::setFault(kServoId, fault, 1);

    writeEffort(1.0);

    EXPECT_TRUE(MockServo::isTorqueOn(kServoId));
  }
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, CommandsGoOutBeforeLimitChecks)
{
  configure(2);
  writeEffort(0.0);
  hw_.set_command("joint1/effort", 1.0);
  const auto period = rclcpp::Duration::from_seconds(0.05);
  ASSERT_EQ(hw_.write(rclcpp::Time{}, period), hardware_interface::return_type::OK);
  ASSERT_TRUE(MockServo::isTorqueOn(1));

  MockServo::setReadTimeout(50ms);
  MockServo::setFault(2, MockServo::Fault::Silent);
  const auto start = std::chrono::steady_clock::now();
  writeEffort(1.0);

  ASSERT_FALSE(MockServo::isTorqueOn(2));
  EXPECT_GE(MockServo::lastJogTime(1), start);
  EXPECT_LT(MockServo::lastJogTime(1) - start, 50ms);
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, SilentServosDoNotKeepOthersOff)
{
  configure(kJointCount);
  // Long enough that the first servo is due for a retry when the third one has failed
  MockServo::setReadTimeout(300ms);
  for (int healthy = 1; healthy <= kJointCount; ++healthy) {
    writeEffort(0.0);
    for (int id = 1; id <= kJointCount; ++id) {
      MockServo::setFault(id, id == healthy ? MockServo::Fault::None : MockServo::Fault::Silent);
    }

    for (int cycle = 0; cycle < kJointCount; ++cycle) {
      writeEffort(1.0);
    }

    EXPECT_TRUE(MockServo::isTorqueOn(healthy)) << "servo " << healthy;
  }
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, OneServoFailsInEachCycle)
{
  configure(kJointCount);
  MockServo::setReadTimeout(50ms);
  for (int id = 1; id <= kJointCount; ++id) {
    MockServo::setFault(id, MockServo::Fault::Silent);
  }

  const auto start = std::chrono::steady_clock::now();
  writeEffort(1.0);

  // Two timeouts for one servo, and not for all of them
  EXPECT_LT(std::chrono::steady_clock::now() - start, 200ms);
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, LateServoMovesSlowly)
{
  configure();
  writeEffort(1.0);
  EXPECT_EQ(MockServo::lastJog(kServoId).playtime, toPlaytime(50ms));

  writeEffort(0.0);
  MockServo::setFault(kServoId, MockServo::Fault::Silent);
  writeEffort(1.0);
  MockServo::setFault(kServoId, MockServo::Fault::None);
  std::this_thread::sleep_for(a1_16_hardware_interface::kLimitsRetryInterval);
  writeEffort(1.0);
  ASSERT_TRUE(MockServo::isTorqueOn(kServoId));
  EXPECT_EQ(
    MockServo::lastJog(kServoId).playtime, toPlaytime(a1_16_hardware_interface::kCatchUpTime));

  std::this_thread::sleep_for(a1_16_hardware_interface::kCatchUpTime);
  writeEffort(1.0);
  EXPECT_EQ(MockServo::lastJog(kServoId).playtime, toPlaytime(50ms));
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, ServoThatWaitedFollowsMovingGoalSlowly)
{
  configure(kJointCount);
  for (int id = 1; id <= kJointCount; ++id) {
    MockServo::setFault(id, MockServo::Fault::Silent);
  }
  // One servo fails, and the others have to wait
  writeEffort(1.0);
  for (int id = 1; id <= kJointCount; ++id) {
    MockServo::setFault(id, MockServo::Fault::None);
  }
  writeEffort(1.0);

  int waited = 0;
  for (int id = 1; id <= kJointCount; ++id) {
    waited += MockServo::isTorqueOn(id);
  }
  ASSERT_EQ(waited, kJointCount - 1);

  const auto catch_up_half = a1_16_hardware_interface::kCatchUpTime / 2;
  std::this_thread::sleep_for(catch_up_half);
  for (int id = 1; id <= kJointCount; ++id) {
    hw_.set_command("joint" + std::to_string(id) + "/position", 1.0);
  }
  writeEffort(1.0);

  for (int id = 1; id <= kJointCount; ++id) {
    if (!MockServo::isTorqueOn(id)) {
      continue;
    }
    const IJogData jog = MockServo::lastJog(id);
    EXPECT_GT(jog.goal, 650) << "servo " << id;
    EXPECT_GT(jog.playtime, toPlaytime(50ms)) << "servo " << id;
    EXPECT_LE(jog.playtime, toPlaytime(catch_up_half)) << "servo " << id;
  }
}

TEST_F(A1_16HardwareInterfaceTorqueLimit, TorqueFromBeforeRestartIsTurnedOff)
{
  MockServo(MockServo::kBroadcastId)
    .sendJogCommand({IJogData{512, SET_POSITION_CONTROL_SERVO_ON, kServoId, 0}});
  configure();

  writeEffort(0.0);

  EXPECT_FALSE(MockServo::isTorqueOn(kServoId));
}

}  // namespace
