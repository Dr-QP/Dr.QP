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

#include <assert.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "drqp_a1_16_driver/ServoProtocol.h"
#include "drqp_a1_16_driver/XYZrobotServo.h"

class MockServo : public ServoProtocol
{
public:
  enum class Fault {
    None,
    // No power: ignores RAM writes, and reads time out
    Silent,
    // Answers, but does not take RAM writes
    IgnoresWrites,
    // The answers have a wrong checksum
    CorruptReplies,
  };

  explicit MockServo(const uint8_t id) : id_(id) {}
  ~MockServo() = default;

  XYZrobotServoStatus readStatus() override
  {
    assert(id_ != kBroadcastId);
    beginRead();
    XYZrobotServoStatus status = {};
    status.position = positions_.count(id_) ? positions_[id_] : 512;
    return status;
  }

  bool isFailed() const override
  {
    return lastReadFailed_;
  }

  // Like the real servo, load the RAM from its defaults and turn the torque off.
  void reboot() override
  {
    ram_.erase(id_);
    torqueOn_.erase(id_);
  }

  XYZrobotServoError getLastError() const override
  {
    return isFailed() ? XYZrobotServoError::Checksum1Wrong : XYZrobotServoError::None;
  }

  void sendJogCommand(const std::vector<IJogData>& commands) override
  {
    for (const auto& cmd : commands) {
      if (cmd.type == SET_TORQUE_OFF) {
        torqueOn_.erase(cmd.id);
      } else if (cmd.type == SET_POSITION_CONTROL_SERVO_ON) {
        torqueOn_.insert(cmd.id);
      }
      positions_[cmd.id] = cmd.goal;
      lastJogs_[cmd.id] = cmd;
      lastJogTimes_[cmd.id] = std::chrono::steady_clock::now();
    }
  }

  void ramRead(uint8_t startAddress, void* data, uint8_t dataSize) override
  {
    beginRead();
    assert(startAddress + dataSize <= sizeof(XYZrobotServoRAM));
    std::memcpy(data, ram(id_).data() + startAddress, dataSize);
  }

  void writeInitialPosition(uint16_t value) override
  {
    assert(id_ != kBroadcastId);
    positions_[id_] = value;
  }

  void writeMaxPwmRam(uint16_t value) override
  {
    ramWrite(offsetof(XYZrobotServoRAM, Max_PWM), value);
  }

  uint16_t readMaxPwmRam() override
  {
    uint16_t value = 0;
    ramRead(offsetof(XYZrobotServoRAM, Max_PWM), &value, sizeof(value));
    return value;
  }

  void writeMinMaxPositionRam(uint16_t min, uint16_t max) override
  {
    ramWrite(offsetof(XYZrobotServoRAM, Min_Position), min);
    ramWrite(offsetof(XYZrobotServoRAM, Max_Position), max);
  }

  // Access to the simulated servos, for tests.

  /// The fault ends after this number of reads.
  static void setFault(uint8_t id, Fault fault, int reads = std::numeric_limits<int>::max())
  {
    faults_[id] = {fault, reads};
  }

  static void setReadTimeout(std::chrono::milliseconds timeout)
  {
    readTimeout_ = timeout;
  }

  static IJogData lastJog(uint8_t id)
  {
    return lastJogs_.at(id);
  }

  static std::chrono::steady_clock::time_point lastJogTime(uint8_t id)
  {
    return lastJogTimes_.at(id);
  }

  static bool isTorqueOn(uint8_t id)
  {
    return torqueOn_.count(id) != 0;
  }

  static uint16_t maxPwm(uint8_t id)
  {
    uint16_t value = 0;
    std::memcpy(&value, ram(id).data() + offsetof(XYZrobotServoRAM, Max_PWM), sizeof(value));
    return value;
  }

private:
  using Ram = std::array<uint8_t, sizeof(XYZrobotServoRAM)>;

  static Ram& ram(uint8_t id)
  {
    const auto [entry, isNew] = ram_.try_emplace(id);
    if (isNew) {
      entry->second.fill(0xBE);
      const uint16_t minPosition = 0;
      const uint16_t maxPosition = 1023;
      const uint16_t maxPwm = 1023;
      store(entry->second, offsetof(XYZrobotServoRAM, Min_Position), minPosition);
      store(entry->second, offsetof(XYZrobotServoRAM, Max_Position), maxPosition);
      store(entry->second, offsetof(XYZrobotServoRAM, Max_PWM), maxPwm);
    }
    return entry->second;
  }

  static void store(Ram& ram, size_t address, uint16_t value)
  {
    std::memcpy(ram.data() + address, &value, sizeof(value));
  }

  Fault fault() const
  {
    const auto entry = faults_.find(id_);
    return entry == faults_.end() ? Fault::None : entry->second.fault;
  }

  // The serial port throws when it waits too long for an answer.
  void beginRead()
  {
    const Fault current = fault();
    if (current != Fault::None && --faults_[id_].reads == 0) {
      faults_.erase(id_);
    }
    lastReadFailed_ = current == Fault::CorruptReplies;
    if (current == Fault::Silent) {
      std::this_thread::sleep_for(readTimeout_);
      throw std::runtime_error("Read timed out");
    }
  }

  void ramWrite(size_t address, uint16_t value)
  {
    if (fault() != Fault::Silent && fault() != Fault::IgnoresWrites) {
      store(ram(id_), address, value);
    }
  }

  uint8_t id_;
  bool lastReadFailed_ = false;
  static std::unordered_map<uint8_t, uint16_t> positions_;
  static std::unordered_map<uint8_t, Ram> ram_;
  struct FaultState
  {
    Fault fault = Fault::None;
    int reads = 0;
  };
  static std::unordered_map<uint8_t, FaultState> faults_;
  static std::unordered_map<uint8_t, std::chrono::steady_clock::time_point> lastJogTimes_;
  static std::unordered_map<uint8_t, IJogData> lastJogs_;
  static std::chrono::milliseconds readTimeout_;
  static std::unordered_set<uint8_t> torqueOn_;
};
