// Copyright (c) 2026 Robotiq
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <string>

namespace robotiq_controllers::reactivation_handshake {

// The value the response interface holds while the hardware has not answered.
constexpr double kPending = 2.0;
// How often the response is read while the hardware has not answered.
constexpr std::chrono::milliseconds kPollPeriod{50};

using Clock = std::chrono::steady_clock;

//! What the handshake needs from the outside world: the two interface writes,
//! the response read, a clock and a way to wait. The controller binds its
//! command interfaces and steady_clock; a test binds plain lambdas.
struct Io
{
   //! Writes the response interface; false if the write failed.
   std::function<bool(double)> write_response;
   //! Writes the request (reactivate_gripper_cmd) interface; false if the write failed.
   std::function<bool(double)> write_request;
   //! Reads the response interface; std::nullopt if the read failed.
   std::function<std::optional<double>()> read_response;
   std::function<Clock::time_point()> now;
   std::function<void(Clock::duration)> wait;
};

struct Result
{
   bool success;
   std::string message;
};

//! The reactivation handshake: mark the response as pending, raise the request,
//! then poll the response until the hardware answers or \p timeout (seconds,
//! finite and positive) runs out. A write that fails never reaches the
//! hardware, so the handshake stops there without waiting. \p gpio names the
//! interfaces in the messages.
Result run(const Io& io, const std::string& gpio, double timeout);
} // namespace robotiq_controllers::reactivation_handshake
