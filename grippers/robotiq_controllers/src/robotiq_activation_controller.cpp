// Copyright (c) 2022 PickNik, Inc.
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
//    * Neither the name of the {copyright_holder} nor the names of its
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

#include "robotiq_controllers/robotiq_activation_controller.hpp"

#include <cmath>
#include <string>
#include <thread>

#include "robotiq_controllers/reactivation_handshake.hpp"
// Humble EOL: delete this include and call set_value / get_optional on the
// handles directly below.
#include "robotiq_controllers/ros2_control_compat.hpp"

namespace robotiq_controllers {
namespace {
// Outlasts the driver's default activation_timeout (15 s), which bounds the
// recovery itself, by a few of its read cycles.
constexpr double kDefaultReactivateTimeout = 20.0;
} // namespace

controller_interface::InterfaceConfiguration RobotiqActivationController::command_interface_configuration() const
{
   controller_interface::InterfaceConfiguration config;
   config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

   config.names.emplace_back(reactivate_gpio_ + "/reactivate_gripper_cmd");
   config.names.emplace_back(reactivate_gpio_ + "/reactivate_gripper_response");

   return config;
}

controller_interface::InterfaceConfiguration RobotiqActivationController::state_interface_configuration() const
{
   controller_interface::InterfaceConfiguration config;
   config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

   return config;
}

controller_interface::return_type RobotiqActivationController::update(const rclcpp::Time& /*time*/,
                                                                      const rclcpp::Duration& /*period*/)
{
   return controller_interface::return_type::OK;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn RobotiqActivationController::on_activate(
   const rclcpp_lifecycle::State& /*previous_state*/)
{
   // Check command interfaces.
   if(command_interfaces_.size() != 2)
   {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Expected %d command interfaces, but got %zu.",
                   2,
                   command_interfaces_.size());
      return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
   }

   try
   {
      // Create service for re-activating the gripper.
      reactivate_gripper_srv_ = get_node()->create_service<std_srvs::srv::Trigger>(
         "~/reactivate_gripper",
         [this](std_srvs::srv::Trigger::Request::SharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr resp) {
            this->reactivateGripper(req, resp);
         });
   }
   catch(...)
   {
      return LifecycleNodeInterface::CallbackReturn::ERROR;
   }
   return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn RobotiqActivationController::on_deactivate(
   const rclcpp_lifecycle::State& /*previous_state*/)
{
   try
   {
      reactivate_gripper_srv_.reset();
   }
   catch(...)
   {
      return LifecycleNodeInterface::CallbackReturn::ERROR;
   }

   return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn RobotiqActivationController::on_init()
{
   try
   {
      reactivate_gpio_ = auto_declare<std::string>("reactivate_gpio", "reactivate_gripper");
      reactivate_timeout_ = auto_declare<double>("reactivate_timeout", kDefaultReactivateTimeout);
   }
   catch(const std::exception& e)
   {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to declare the parameters: %s", e.what());
      return LifecycleNodeInterface::CallbackReturn::ERROR;
   }
   if(reactivate_gpio_.empty())
   {
      RCLCPP_ERROR(get_node()->get_logger(), "The 'reactivate_gpio' parameter is empty.");
      return LifecycleNodeInterface::CallbackReturn::ERROR;
   }
   if(!std::isfinite(reactivate_timeout_) || reactivate_timeout_ <= 0.0)
   {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "The 'reactivate_timeout' parameter must be a positive number of seconds, got %f.",
                   reactivate_timeout_);
      return LifecycleNodeInterface::CallbackReturn::ERROR;
   }
   return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

bool RobotiqActivationController::reactivateGripper(std_srvs::srv::Trigger::Request::SharedPtr /*req*/,
                                                    std_srvs::srv::Trigger::Response::SharedPtr resp)
{
   auto& request = command_interfaces_[REACTIVATE_GRIPPER_CMD];
   auto& response = command_interfaces_[REACTIVATE_GRIPPER_RESPONSE];
   const reactivation_handshake::Io io{
      [&](double value) { return compat::setValue(response, value); },
      [&](double value) { return compat::setValue(request, value); },
      [&] { return compat::getValue(response); },
      [] { return reactivation_handshake::Clock::now(); },
      [](reactivation_handshake::Clock::duration period) { std::this_thread::sleep_for(period); },
   };
   const reactivation_handshake::Result result = reactivation_handshake::run(io, reactivate_gpio_, reactivate_timeout_);

   resp->success = result.success;
   resp->message = result.message;
   if(!result.success)
   {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", resp->message.c_str());
   }
   return resp->success;
}
} // namespace robotiq_controllers

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(robotiq_controllers::RobotiqActivationController, controller_interface::ControllerInterface)
