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

#include "drqp_a1_16_driver/MockServo.h"

std::unordered_map<uint8_t, uint16_t> MockServo::positions_;
std::unordered_map<uint8_t, MockServo::Ram> MockServo::ram_;
std::unordered_map<uint8_t, MockServo::FaultState> MockServo::faults_;
std::unordered_map<uint8_t, std::chrono::steady_clock::time_point> MockServo::lastJogTimes_;
std::unordered_map<uint8_t, IJogData> MockServo::lastJogs_;
std::chrono::milliseconds MockServo::readTimeout_{0};
std::unordered_set<uint8_t> MockServo::torqueOn_;
