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

#include <algorithm>
#include <chrono>

#include "drqp_serial/SerialProtocol.h"

/// Shortens the timeout of a serial port for as long as it exists.
/// Use it to wait for the reply of a device that answers within a few milliseconds, when a device
/// that does not answer must not hold up the others.
class ReplyTimeout
{
public:
  static constexpr std::chrono::milliseconds kLongest{100};

  /// Does nothing when there is no serial port.
  explicit ReplyTimeout(SerialProtocol* serial) : serial_(serial)
  {
    if (serial_) {
      timeout_ = serial_->getTimeout();
      serial_->setTimeout(std::min(timeout_ / 10, kLongest));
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
