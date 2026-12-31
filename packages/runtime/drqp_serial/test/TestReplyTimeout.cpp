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

#include <chrono>
#include <memory>
#include <stdexcept>
#include <utility>

#include <catch_ros2/catch.hpp>

#include "drqp_serial/ReplyTimeout.h"
#include "drqp_serial/SerialDecorator.h"

using std::chrono_literals::operator""ms;

namespace
{
class SilentSerial : public SerialProtocol
{
public:
  explicit SilentSerial(std::chrono::milliseconds timeout) : timeout_(timeout) {}

  void begin(const uint32_t, const uint8_t) override {}
  bool available() override
  {
    return false;
  }
  void flushRead() override {}
  size_t writeBytes(const void*, size_t size) override
  {
    return size;
  }
  size_t readBytes(void*, size_t) override
  {
    throw std::runtime_error("Read timed out");
  }

  void setTimeout(const std::chrono::milliseconds& timeout) override
  {
    timeout_ = timeout;
  }
  std::chrono::milliseconds getTimeout() const override
  {
    return timeout_;
  }

private:
  std::chrono::milliseconds timeout_;
};
}  // namespace

TEST_CASE("reply timeout is a tenth of the serial timeout")
{
  SilentSerial serial(500ms);
  {
    const ReplyTimeout replyTimeout(&serial);
    CHECK(serial.getTimeout() == 50ms);
  }
  CHECK(serial.getTimeout() == 500ms);
}

TEST_CASE("reply timeout has an upper limit")
{
  SilentSerial serial(5000ms);
  const ReplyTimeout replyTimeout(&serial);
  CHECK(serial.getTimeout() == ReplyTimeout::kLongest);
}

TEST_CASE("serial timeout is restored after a read that throws")
{
  SilentSerial serial(500ms);
  const auto readWithReplyTimeout = [&serial] {
    const ReplyTimeout replyTimeout(&serial);
    char data = 0;
    serial.readBytes(&data, sizeof(data));
  };
  CHECK_THROWS(readWithReplyTimeout());
  CHECK(serial.getTimeout() == 500ms);
}

TEST_CASE("reply timeout accepts a missing serial port")
{
  CHECK_NOTHROW(ReplyTimeout(nullptr));
}

TEST_CASE("decorator forwards the timeout")
{
  auto decorated = std::make_unique<SilentSerial>(500ms);
  const SilentSerial& serial = *decorated;
  SerialDecorator decorator(std::move(decorated));
  CHECK(decorator.getTimeout() == 500ms);

  decorator.setTimeout(20ms);
  CHECK(serial.getTimeout() == 20ms);
}
