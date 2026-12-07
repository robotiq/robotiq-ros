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

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <robotiq_controllers/reactivation_handshake.hpp>

namespace robotiq_controllers::reactivation_handshake::test {
namespace {
constexpr const char* kGpio = "left_reactivate_gripper";
constexpr double kTimeout = 0.2;

//! Plays the hardware and the clock: records the writes, answers the reads
//! from a script and advances a fake clock on each wait, so nothing here
//! takes real time.
class FakeHardware
{
public:
   //! The response reads, in order; the last one repeats.
   std::vector<std::optional<double>> reads{kPending};
   bool response_writable = true;
   bool request_writable = true;

   std::vector<std::pair<std::string, double>> writes;
   std::size_t read_count = 0;
   std::size_t wait_count = 0;
   const Clock::time_point start{std::chrono::hours{1}};
   Clock::time_point now = start;

   Io io()
   {
      return Io{
         [this](double value) { return write("reactivate_gripper_response", value, response_writable); },
         [this](double value) { return write("reactivate_gripper_cmd", value, request_writable); },
         [this] { return reads.at(std::min(read_count++, reads.size() - 1)); },
         [this] { return now; },
         [this](Clock::duration period) {
            ++wait_count;
            now += period;
         },
      };
   }

   std::chrono::duration<double> elapsed() const { return now - start; }

private:
   bool write(const std::string& name, double value, bool writable)
   {
      if(writable)
      {
         writes.emplace_back(name, value);
      }
      return writable;
   }
};

using Writes = std::vector<std::pair<std::string, double>>;

TEST(ReactivationHandshake, MarksTheResponsePendingThenRaisesTheRequest)
{
   FakeHardware hardware;
   hardware.reads = {1.0};

   run(hardware.io(), kGpio, kTimeout);

   const Writes expected{{"reactivate_gripper_response", kPending}, {"reactivate_gripper_cmd", 1.0}};
   EXPECT_EQ(expected, hardware.writes);
}

TEST(ReactivationHandshake, SucceedsOnceTheHardwareReportsARecovery)
{
   FakeHardware hardware;
   hardware.reads = {kPending, kPending, kPending, 1.0};

   const Result result = run(hardware.io(), kGpio, kTimeout);

   EXPECT_TRUE(result.success);
   EXPECT_FALSE(result.message.empty());
   EXPECT_EQ(4U, hardware.read_count);
   EXPECT_EQ(3U, hardware.wait_count);
}

TEST(ReactivationHandshake, FailsWhenTheHardwareReportsAFailedRecovery)
{
   FakeHardware hardware;
   hardware.reads = {kPending, 0.0};

   const Result result = run(hardware.io(), kGpio, kTimeout);

   EXPECT_FALSE(result.success);
   EXPECT_NE(std::string::npos, result.message.find("hardware reported")) << result.message;
   EXPECT_EQ(1U, hardware.wait_count);
}

TEST(ReactivationHandshake, KeepsWaitingWhileTheResponseCannotBeRead)
{
   FakeHardware hardware;
   hardware.reads = {std::nullopt, std::nullopt, 1.0};

   const Result result = run(hardware.io(), kGpio, kTimeout);

   EXPECT_TRUE(result.success) << result.message;
   EXPECT_EQ(2U, hardware.wait_count);
}

TEST(ReactivationHandshake, FailsOnceTheTimeoutRunsOut)
{
   // The hardware sees the request but never reports a recovery.
   FakeHardware hardware;

   const Result result = run(hardware.io(), kGpio, kTimeout);

   EXPECT_FALSE(result.success);
   EXPECT_NE(std::string::npos, result.message.find("reactivate_timeout")) << result.message;
   EXPECT_GE(hardware.elapsed(), std::chrono::duration<double>(kTimeout));
   EXPECT_LT(hardware.elapsed(), std::chrono::duration<double>(kTimeout) + kPollPeriod);
}

TEST(ReactivationHandshake, WaitsForTheAnswerUnderAHugeTimeout)
{
   // Finite, so the parameter check accepts them, but far beyond what the
   // clock's integer ticks can hold.
   for(const double timeout : {1e300, std::numeric_limits<double>::max()})
   {
      FakeHardware hardware;
      hardware.reads = {kPending, kPending, 1.0};

      const Result result = run(hardware.io(), kGpio, timeout);

      EXPECT_TRUE(result.success) << "timeout " << timeout << ": " << result.message;
      EXPECT_EQ(2U, hardware.wait_count) << "timeout " << timeout;
   }
}

TEST(ReactivationHandshake, FailsAtOnceWhenTheResponseCannotBeWritten)
{
   FakeHardware hardware;
   hardware.response_writable = false;

   const Result result = run(hardware.io(), kGpio, kTimeout);

   EXPECT_FALSE(result.success);
   EXPECT_NE(std::string::npos, result.message.find(std::string{kGpio} + "/reactivate_gripper_response"))
      << result.message;
   // Without a pending response to report into, the request is not raised.
   EXPECT_TRUE(hardware.writes.empty());
   EXPECT_EQ(0U, hardware.read_count);
   EXPECT_EQ(0U, hardware.wait_count);
}

TEST(ReactivationHandshake, FailsAtOnceWhenTheRequestCannotBeWritten)
{
   FakeHardware hardware;
   hardware.request_writable = false;

   const Result result = run(hardware.io(), kGpio, kTimeout);

   EXPECT_FALSE(result.success);
   EXPECT_NE(std::string::npos, result.message.find(std::string{kGpio} + "/reactivate_gripper_cmd")) << result.message;
   EXPECT_EQ(0U, hardware.read_count);
   EXPECT_EQ(0U, hardware.wait_count);
}
} // namespace
} // namespace robotiq_controllers::reactivation_handshake::test
