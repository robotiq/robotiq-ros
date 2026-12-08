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

#include "robotiq_controllers/reactivation_handshake.hpp"

#include <sstream>
#include <string>

namespace robotiq_controllers::reactivation_handshake {
Result run(const Io& io, const std::string& gpio, double timeout)
{
   if(!io.write_response(kPending))
   {
      return {false, "Could not write " + gpio + "/reactivate_gripper_response; the reactivation was not requested."};
   }
   if(!io.write_request(1.0))
   {
      return {false, "Could not write " + gpio + "/reactivate_gripper_cmd; the reactivation was not requested."};
   }

   // The hardware answers 1.0 or 0.0 once the recovery ends, but a hardware
   // interface that never answers would leave it pending, so the wait needs a
   // bound. Compared in double seconds: any finite timeout fits, where a cast
   // to the clock's integer ticks would overflow.
   const Clock::time_point start = io.now();
   const std::chrono::duration<double> limit{timeout};
   std::optional<double> response = io.read_response();
   while(!response || response.value() == kPending)
   {
      if(std::chrono::duration<double>(io.now() - start) >= limit)
      {
         std::ostringstream message;
         message << "The gripper did not report a successful recovery within " << timeout
                 << " s (reactivate_timeout); see the hardware interface's log for why.";
         return {false, message.str()};
      }
      io.wait(kPollPeriod);
      response = io.read_response();
   }

   // NOTE: This was previously using get_value() and implicitly casting to bool, so keeping the old behavior.
   // However, note that the value of this result is actually a double, so this should be revised in the future.
   if(static_cast<bool>(response.value()))
   {
      return {true, "The gripper is reactivated."};
   }
   return {false, "The hardware reported that the reactivation failed."};
}
} // namespace robotiq_controllers::reactivation_handshake
