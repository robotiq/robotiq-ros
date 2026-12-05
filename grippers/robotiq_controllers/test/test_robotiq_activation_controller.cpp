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

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <robotiq_controllers/robotiq_activation_controller.hpp>
#include <robotiq_controllers/ros2_control_compat.hpp>

#include "controller_test_compat.hpp"

namespace robotiq_controllers::test {
namespace {
constexpr const char* kControllerName = "test_robotiq_activation_controller";
constexpr unsigned int kUpdateRate = 100;

//! The command interfaces the controller claims, once initialized with \p parameters.
std::vector<std::string> claimedInterfaces(const std::vector<rclcpp::Parameter>& parameters = {})
{
   RobotiqActivationController controller;
   EXPECT_EQ(controller_interface::return_type::OK,
             test_compat::init(controller, kControllerName, kUpdateRate, parameters));
   return controller.command_interface_configuration().names;
}

TEST(RobotiqActivationControllerTest, ClaimsTheUnprefixedGpioByDefault)
{
   const std::vector<std::string> expected{"reactivate_gripper/reactivate_gripper_cmd",
                                           "reactivate_gripper/reactivate_gripper_response"};
   EXPECT_EQ(expected, claimedInterfaces());
}

TEST(RobotiqActivationControllerTest, ClaimsThePrefixedGpioItIsGiven)
{
   const std::vector<std::string> expected{"left_reactivate_gripper/reactivate_gripper_cmd",
                                           "left_reactivate_gripper/reactivate_gripper_response"};
   EXPECT_EQ(expected, claimedInterfaces({rclcpp::Parameter("reactivate_gpio", "left_reactivate_gripper")}));
}

TEST(RobotiqActivationControllerTest, RejectsAnEmptyGpioName)
{
   RobotiqActivationController controller;
   EXPECT_EQ(controller_interface::return_type::ERROR,
             test_compat::init(controller, kControllerName, kUpdateRate, {rclcpp::Parameter("reactivate_gpio", "")}));
}

TEST(RobotiqActivationControllerTest, RejectsANonPositiveTimeout)
{
   for(const double timeout : {0.0, -1.0})
   {
      RobotiqActivationController controller;
      EXPECT_EQ(controller_interface::return_type::ERROR,
                test_compat::init(controller,
                                  kControllerName,
                                  kUpdateRate,
                                  {rclcpp::Parameter("reactivate_timeout", timeout)}))
         << "reactivate_timeout " << timeout;
   }
}

constexpr const char* kGpio = "reactivate_gripper";
constexpr double kAsyncWaiting = 2.0;
// How long a test waits for the service to answer. Well under the default
// reactivate_timeout, so a call that answers in time was not timed out.
constexpr std::chrono::seconds kAnswerWithin{5};

// Only handles whose set_value can fail (Jazzy and newer) expose the lock
// that makes it fail.
// Humble EOL: delete; the handles always have get_mutex.
template <typename InterfaceT, typename = void>
struct HasMutex : std::false_type
{
};

template <typename InterfaceT>
struct HasMutex<InterfaceT, std::void_t<decltype(std::declval<const InterfaceT&>().get_mutex())>> : std::true_type
{
};

//! Holds \p interface's lock, so that the controller's writes to it fail;
//! std::nullopt where a write cannot fail.
template <typename InterfaceT>
std::optional<std::unique_lock<std::shared_mutex>> lockOut(InterfaceT& interface)
{
   if constexpr(HasMutex<InterfaceT>::value)
   {
      return std::unique_lock<std::shared_mutex>(interface.get_mutex());
   }
   else
   {
      return std::nullopt;
   }
}

//! Drives the controller's ~/reactivate_gripper service against two command
//! interfaces the test owns, playing the hardware's side of the handshake.
class ReactivateGripperTest : public ::testing::Test
{
protected:
   void SetUp() override
   {
      client_node_ = std::make_shared<rclcpp::Node>("reactivate_gripper_client");
      client_ = client_node_->create_client<std_srvs::srv::Trigger>(std::string{"/"} + kControllerName
                                                                    + "/reactivate_gripper");
      executor_.add_node(client_node_);
   }

   void TearDown() override
   {
      executor_.cancel();
      if(spinner_.joinable())
      {
         spinner_.join();
      }
   }

   void bringUp(const std::vector<rclcpp::Parameter>& parameters = {})
   {
      ASSERT_EQ(controller_interface::return_type::OK,
                test_compat::init(controller_, kControllerName, kUpdateRate, parameters));
      std::vector<hardware_interface::LoanedCommandInterface> commands;
      commands.push_back(test_compat::loanCommand(cmd_.interface));
      commands.push_back(test_compat::loanCommand(response_.interface));
      controller_.assign_interfaces(std::move(commands), {});
      ASSERT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, controller_.configure().id());
      ASSERT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, controller_.get_node()->activate().id());
      executor_.add_node(controller_.get_node()->get_node_base_interface());
      // The service callback blocks while it waits, so the executor runs on
      // its own thread and the test plays the hardware on this one.
      spinner_ = std::thread([this] { executor_.spin(); });
      ASSERT_TRUE(client_->wait_for_service(kAnswerWithin));
   }

   std::shared_future<std_srvs::srv::Trigger::Response::SharedPtr> call()
   {
      return client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()).future.share();
   }

   //! The service's answer, or std::nullopt if it did not answer within
   //! kAnswerWithin. Then \p unblock and a "failed" response release the
   //! callback, so that a regression fails the test rather than hanging it.
   std::optional<std_srvs::srv::Trigger::Response::SharedPtr> answer(
      const std::shared_future<std_srvs::srv::Trigger::Response::SharedPtr>& future,
      const std::function<void()>& unblock = [] {})
   {
      if(future.wait_for(kAnswerWithin) == std::future_status::ready)
      {
         return future.get();
      }
      unblock();
      write(response_, 0.0);
      future.wait_for(kAnswerWithin);
      return std::nullopt;
   }

   template <typename BoundT>
   static void write(const BoundT& bound, double value)
   {
      // A plain write can lose to the controller's read of the same handle.
      const auto deadline = std::chrono::steady_clock::now() + kAnswerWithin;
      while(!compat::setValue(*bound.interface, value) && std::chrono::steady_clock::now() < deadline)
      {
         std::this_thread::sleep_for(std::chrono::milliseconds{1});
      }
   }

   template <typename BoundT>
   static std::optional<double> read(const BoundT& bound)
   {
      return compat::getValue(*bound.interface);
   }

   //! Waits until the controller has raised the request, as the hardware would.
   bool requestRaised()
   {
      const auto deadline = std::chrono::steady_clock::now() + kAnswerWithin;
      while(std::chrono::steady_clock::now() < deadline)
      {
         if(read(cmd_) == 1.0)
         {
            return true;
         }
         std::this_thread::sleep_for(std::chrono::milliseconds{5});
      }
      return false;
   }

   // Declared before the controller, which holds loans of them until it goes.
   double cmd_value_ = 0.0;
   double response_value_ = 0.0;
   test_compat::BoundInterface<hardware_interface::CommandInterface> cmd_ =
      test_compat::bindCommand(kGpio, "reactivate_gripper_cmd", &cmd_value_);
   test_compat::BoundInterface<hardware_interface::CommandInterface> response_ =
      test_compat::bindCommand(kGpio, "reactivate_gripper_response", &response_value_);
   RobotiqActivationController controller_;

   rclcpp::Node::SharedPtr client_node_;
   rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
   rclcpp::executors::SingleThreadedExecutor executor_;
   std::thread spinner_;
};

TEST_F(ReactivateGripperTest, SucceedsOnceTheHardwareReportsARecovery)
{
   bringUp();
   const auto future = call();

   ASSERT_TRUE(requestRaised());
   EXPECT_EQ(kAsyncWaiting, read(response_));
   write(response_, 1.0);

   const auto response = answer(future);
   ASSERT_TRUE(response) << "the service did not answer";
   EXPECT_TRUE(response.value()->success);
   EXPECT_FALSE(response.value()->message.empty());
}

TEST_F(ReactivateGripperTest, FailsOnceTheTimeoutRunsOut)
{
   constexpr double kTimeout = 0.2;
   bringUp({rclcpp::Parameter("reactivate_timeout", kTimeout)});
   const auto start = std::chrono::steady_clock::now();
   const auto future = call();

   // The hardware sees the request but never reports a recovery.
   ASSERT_TRUE(requestRaised());

   const auto response = answer(future);
   ASSERT_TRUE(response) << "the service did not answer";
   EXPECT_FALSE(response.value()->success);
   EXPECT_NE(std::string::npos, response.value()->message.find("reactivate_timeout")) << response.value()->message;
   EXPECT_GE(std::chrono::steady_clock::now() - start, std::chrono::duration<double>(kTimeout));
}

TEST_F(ReactivateGripperTest, FailsAtOnceWhenTheRequestCannotBeWritten)
{
   bringUp();
   auto lock = lockOut(*cmd_.interface);
   if(!lock)
   {
      // Humble EOL: delete this branch.
      GTEST_SKIP() << "writes to a command interface cannot fail on this distro";
   }
   const auto future = call();

   const auto response = answer(future, [&] { lock.reset(); });
   ASSERT_TRUE(response) << "the service waited despite the failed write";
   EXPECT_FALSE(response.value()->success);
   EXPECT_NE(std::string::npos, response.value()->message.find("reactivate_gripper_cmd")) << response.value()->message;
}

TEST_F(ReactivateGripperTest, FailsAtOnceWhenTheResponseCannotBeWritten)
{
   bringUp();
   auto lock = lockOut(*response_.interface);
   if(!lock)
   {
      // Humble EOL: delete this branch.
      GTEST_SKIP() << "writes to a command interface cannot fail on this distro";
   }
   const auto future = call();

   const auto response = answer(future, [&] { lock.reset(); });
   ASSERT_TRUE(response) << "the service waited despite the failed write";
   EXPECT_FALSE(response.value()->success);
   EXPECT_NE(std::string::npos, response.value()->message.find("reactivate_gripper_response"))
      << response.value()->message;
   // Without a pending response to report into, the request is not raised.
   lock.reset();
   EXPECT_EQ(0.0, read(cmd_));
}
} // namespace
} // namespace robotiq_controllers::test
