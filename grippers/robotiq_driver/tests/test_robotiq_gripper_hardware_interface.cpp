// Copyright (c) 2023 PickNik, Inc.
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

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <future>
#include <limits>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/resource_manager.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <hardware_interface/types/lifecycle_state_names.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp_lifecycle/state.hpp>
#if __has_include(<hardware_interface/hardware_interface/version.h>)
#include <hardware_interface/hardware_interface/version.h>
#else
#include <hardware_interface/version.h>
#endif

#include <rclcpp/node.hpp>

#include <robotiq_driver/gripper_scaling.hpp>
#include <robotiq_driver/hardware_interface.hpp>

// Humble EOL: delete this include and the compat:: calls throughout the file.
#include "ros2_control_compat.hpp"

namespace robotiq_driver::test {

namespace {
constexpr const char* kComponentName = "robotiq_driver_ros2_control";

hardware_interface::ResourceManager makeResourceManager(const std::string& urdf, [[maybe_unused]] rclcpp::Node& node)
{
#if HARDWARE_INTERFACE_VERSION_GTE(4, 13, 0)
   return hardware_interface::ResourceManager(urdf, node.get_node_clock_interface(), node.get_node_logging_interface());
#else
   return hardware_interface::ResourceManager(urdf);
#endif
}

//! One gripper's links, joint and ros2_control block, with \p prefix on the
//! links, the joint, the GPIO and the component name, as robotiq_description's
//! macro prefixes them. \p extra_hardware_params is spliced into the <hardware>
//! block, so a test can select a backend without restating the whole description.
std::string gripperElements(const std::string& extra_hardware_params, const std::string& prefix)
{
   return R"(
          <link name=")"
        + prefix + R"(robotiq_85_base_link"/>
          <link name=")"
        + prefix + R"(robotiq_85_left_knuckle_link"/>
          <joint name=")"
        + prefix + R"(robotiq_85_left_knuckle_joint" type="revolute">
            <parent link=")"
        + prefix + R"(robotiq_85_base_link" />
            <child link=")"
        + prefix + R"(robotiq_85_left_knuckle_link" />
            <axis xyz="0 -1 0" />
            <origin xyz="0.03060114 0.0 0.05490452" rpy="0 0 0" />
            <limit lower="0.0" upper="0.8" velocity="0.5" effort="50" />
          </joint>
          <ros2_control name=")"
        + prefix + kComponentName + R"(" type="system">
            <hardware>
              <plugin>robotiq_driver/RobotiqGripperHardwareInterface</plugin>
              <param name="gripper_force_multiplier">0.5</param>
              <param name="COM_port">/dev/ttyUSB0</param>
              <param name="gripper_closed_position">0.7929</param>
              )"
        + extra_hardware_params + R"(
            </hardware>
            <joint name=")"
        + prefix + R"(robotiq_85_left_knuckle_joint">
              <command_interface name="position" />
              <state_interface name="position">
                <param name="initial_value">0.7929</param>
              </state_interface>
              <state_interface name="velocity"/>
              <state_interface name="motor_current"/>
              <state_interface name="object_status"/>
              <state_interface name="gripper_fault"/>
              <state_interface name="gripper_fault_severity"/>
            </joint>
            <gpio name=")"
        + prefix + R"(reactivate_gripper">
              <command_interface name="reactivate_gripper_cmd" />
              <command_interface name="reactivate_gripper_response" />
            </gpio>
          </ros2_control>
)";
}

std::string minimalRobotUrdf(const std::string& extra_hardware_params = "", const std::string& prefix = "")
{
   return R"(
        <?xml version="1.0" encoding="utf-8"?>
        <robot name="test_robot">)"
        + gripperElements(extra_hardware_params, prefix) + R"(
        </robot>
        )";
}

//! Two prefixed grippers in one description, each with its own component.
//! urdf::Model accepts a single root only, so both bases hang off a world link.
std::string twoGripperUrdf(const std::string& extra_hardware_params = "")
{
   std::string urdf = R"(
        <?xml version="1.0" encoding="utf-8"?>
        <robot name="test_robot">
          <link name="world"/>)";
   for(const std::string prefix : {"left_", "right_"})
   {
      urdf += R"(
          <joint name=")"
            + prefix + R"(base_joint" type="fixed">
            <parent link="world" />
            <child link=")"
            + prefix + R"(robotiq_85_base_link" />
          </joint>)"
            + gripperElements(extra_hardware_params, prefix);
   }
   return urdf + R"(
        </robot>
        )";
}
} // namespace

/**
 * This test generates a minimal xacro robot configuration and loads the
 * hardware interface plugin.
 */
TEST(TestRobotiqGripperHardwareInterface, LoadsThePluginFromUrdf)
{
   const std::string urdf = minimalRobotUrdf();

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   // Check interfaces
   EXPECT_EQ(1u, rm.system_components_size());
}

/**
 * The controller configuration shipped in robotiq_description
 * (robotiq_controllers.yaml) claims these command interfaces by name; if the
 * hardware stops exporting them under these exact names the gripper controller
 * fails to activate at runtime.
 */
TEST(TestRobotiqGripperHardwareInterface, ExportsExpectedCommandInterfaces)
{
   const std::string urdf = minimalRobotUrdf();

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   const auto keys = rm.command_interface_keys();
   EXPECT_THAT(keys,
               testing::IsSupersetOf({"robotiq_85_left_knuckle_joint/position",
                                      "robotiq_85_left_knuckle_joint/set_gripper_max_velocity",
                                      "robotiq_85_left_knuckle_joint/set_gripper_max_effort",
                                      "reactivate_gripper/reactivate_gripper_cmd",
                                      "reactivate_gripper/reactivate_gripper_response"}));
}

/**
 * Neither motor_current nor object_status is a ros2_control standard interface,
 * so nothing but this test pins their spelling.
 */
TEST(TestRobotiqGripperHardwareInterface, ExportsExpectedStateInterfaces)
{
   const std::string urdf = minimalRobotUrdf();

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   std::vector<std::string> joint_keys;
   for(const std::string& key : rm.state_interface_keys())
   {
      if(key.rfind("robotiq_85_left_knuckle_joint/", 0) == 0)
      {
         joint_keys.push_back(key);
      }
   }

   EXPECT_THAT(joint_keys,
               testing::UnorderedElementsAre("robotiq_85_left_knuckle_joint/position",
                                             "robotiq_85_left_knuckle_joint/velocity",
                                             "robotiq_85_left_knuckle_joint/motor_current",
                                             "robotiq_85_left_knuckle_joint/object_status",
                                             "robotiq_85_left_knuckle_joint/gripper_fault",
                                             "robotiq_85_left_knuckle_joint/gripper_fault_severity"));
}

TEST(TestRobotiqGripperHardwareInterface, ExportsEveryStateInterfaceWhateverTheDescriptionDeclares)
{
   std::string urdf = minimalRobotUrdf();
   const std::string declared = R"(              <state_interface name="motor_current"/>
              <state_interface name="object_status"/>
              <state_interface name="gripper_fault"/>
              <state_interface name="gripper_fault_severity"/>
)";
   ASSERT_NE(std::string::npos, urdf.find(declared));
   urdf.erase(urdf.find(declared), declared.size());

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   EXPECT_THAT(rm.state_interface_keys(),
               testing::IsSupersetOf({"robotiq_85_left_knuckle_joint/motor_current",
                                      "robotiq_85_left_knuckle_joint/object_status",
                                      "robotiq_85_left_knuckle_joint/gripper_fault",
                                      "robotiq_85_left_knuckle_joint/gripper_fault_severity"}));
}

/**
 * use_dummy brings the component all the way up with no gripper and no serial
 * port, and the joint position then follows the commanded position. It is the
 * only hardware-free path that exercises the real plugin — and therefore the
 * gripper and activation controllers, which bind to interfaces the
 * ros2_control mock does not export.
 */
TEST(TestRobotiqGripperHardwareInterface, UseDummyActivatesAndFollowsCommands)
{
   const std::string urdf = minimalRobotUrdf(R"(<param name="use_dummy">true</param>)");

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   rclcpp_lifecycle::State active{lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
                                  hardware_interface::lifecycle_state_names::ACTIVE};
   ASSERT_EQ(hardware_interface::return_type::OK, rm.set_component_state(kComponentName, active))
      << "the dummy backend failed to configure and activate";

   const rclcpp::Time time{0};
   const rclcpp::Duration period = rclcpp::Duration::from_seconds(0.01);

   auto position = rm.claim_state_interface("robotiq_85_left_knuckle_joint/position");
   auto command = rm.claim_command_interface("robotiq_85_left_knuckle_joint/position");

   // Activation seeds both sides from where the fingers actually are, so a
   // controller that adopts the position state as its hold target on activation
   // holds the gripper still instead of dragging it somewhere else.
   ASSERT_TRUE(compat::readWriteOk(rm.read(time, period)));
   const auto seeded_position = compat::getValue(position);
   ASSERT_TRUE(seeded_position.has_value());
   EXPECT_DOUBLE_EQ(compat::getValue(command).value_or(-1.0), seeded_position.value())
      << "the position command must start at the measured position, not at a fixed default";

   // Half closed, in joint radians against the 0.7929 closed position.
   constexpr double kTarget = 0.4;
   ASSERT_TRUE(compat::setValue(command, kTarget));
   ASSERT_TRUE(compat::readWriteOk(rm.write(time, period)));

   // The simulated gripper teleports, but the SDK's exchange cycle still has
   // to carry the command and bring the status back.
   const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{5};
   bool reached = false;
   while(!reached && std::chrono::steady_clock::now() < deadline)
   {
      ASSERT_TRUE(compat::readWriteOk(rm.read(time, period)));
      reached = std::abs(compat::getValue(position).value_or(0.0) - kTarget) < 0.01;
      std::this_thread::sleep_for(std::chrono::milliseconds{5});
   }
   EXPECT_TRUE(reached) << "joint position never followed the command; last read "
                        << compat::getValue(position).value_or(0.0);
}

/**
 * A smoke check on the unfaulted path: both fault interfaces exist and read
 * None. It cannot say more, because the fake gripper has no fault injection —
 * the decode itself is pinned over the whole nibble in test_gripper_scaling.
 */
TEST(TestRobotiqGripperHardwareInterface, FaultInterfacesReadNoFaultOnAHealthyGripper)
{
   const std::string urdf = minimalRobotUrdf(R"(<param name="use_dummy">true</param>)");

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   rclcpp_lifecycle::State active{lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
                                  hardware_interface::lifecycle_state_names::ACTIVE};
   ASSERT_EQ(hardware_interface::return_type::OK, rm.set_component_state(kComponentName, active));

   auto gripper_fault = rm.claim_state_interface("robotiq_85_left_knuckle_joint/gripper_fault");
   auto severity = rm.claim_state_interface("robotiq_85_left_knuckle_joint/gripper_fault_severity");

   ASSERT_TRUE(compat::readWriteOk(rm.read(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01))));

   EXPECT_DOUBLE_EQ(static_cast<double>(Robotiq::GripperFault::None), compat::getValue(gripper_fault).value_or(-1.0));
   EXPECT_DOUBLE_EQ(static_cast<double>(Robotiq::FaultSeverity::None), compat::getValue(severity).value_or(-1.0));
}

/**
 * The reactivation handshake runs through command interfaces in both
 * directions: the controller raises the request, the driver clears it and
 * later reports the result.
 */
TEST(TestRobotiqGripperHardwareInterface, ReactivationRoundTripsThroughTheCommandInterfaces)
{
   const std::string urdf = minimalRobotUrdf(R"(<param name="use_dummy">true</param>)");

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   rclcpp_lifecycle::State active{lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
                                  hardware_interface::lifecycle_state_names::ACTIVE};
   ASSERT_EQ(hardware_interface::return_type::OK, rm.set_component_state(kComponentName, active));

   const rclcpp::Time time{0};
   const rclcpp::Duration period = rclcpp::Duration::from_seconds(0.01);

   auto request = rm.claim_command_interface("reactivate_gripper/reactivate_gripper_cmd");
   auto response = rm.claim_command_interface("reactivate_gripper/reactivate_gripper_response");

   ASSERT_TRUE(compat::setValue(response, 0.0));
   ASSERT_TRUE(compat::setValue(request, 1.0));
   ASSERT_TRUE(compat::readWriteOk(rm.read(time, period)));
   EXPECT_TRUE(std::isnan(compat::getValue(request).value_or(0.0))) << "the driver did not consume the request";

   const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{5};
   bool recovered = false;
   while(!recovered && std::chrono::steady_clock::now() < deadline)
   {
      ASSERT_TRUE(compat::readWriteOk(rm.read(time, period)));
      recovered = compat::getValue(response).value_or(0.0) == 1.0;
      std::this_thread::sleep_for(std::chrono::milliseconds{5});
   }
   EXPECT_TRUE(recovered) << "the recovery result never reached the response interface";
}

/**
 * The GPIO takes its name from the description, so a prefixed one exports its
 * handshake under that prefix and not under the bare name.
 */
TEST(TestRobotiqGripperHardwareInterface, ExportsTheReactivateGpioUnderTheDeclaredName)
{
   const std::string urdf = minimalRobotUrdf("", "left_");

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   const auto keys = rm.command_interface_keys();
   EXPECT_THAT(keys,
               testing::IsSupersetOf({"left_reactivate_gripper/reactivate_gripper_cmd",
                                      "left_reactivate_gripper/reactivate_gripper_response"}));
   EXPECT_THAT(keys, testing::Not(testing::Contains("reactivate_gripper/reactivate_gripper_cmd")));
}

/**
 * Two grippers in one description (issue #131): every interface name is unique,
 * and each gripper's handshake is bound to its own GPIO.
 */
TEST(TestRobotiqGripperHardwareInterface, TwoPrefixedGrippersShareOneDescription)
{
   const std::string urdf = twoGripperUrdf(R"(<param name="use_dummy">true</param>)");

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   ASSERT_EQ(2u, rm.system_components_size());
   EXPECT_THAT(rm.command_interface_keys(),
               testing::IsSupersetOf({"left_robotiq_85_left_knuckle_joint/position",
                                      "right_robotiq_85_left_knuckle_joint/position",
                                      "left_reactivate_gripper/reactivate_gripper_cmd",
                                      "left_reactivate_gripper/reactivate_gripper_response",
                                      "right_reactivate_gripper/reactivate_gripper_cmd",
                                      "right_reactivate_gripper/reactivate_gripper_response"}));

   rclcpp_lifecycle::State active{lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
                                  hardware_interface::lifecycle_state_names::ACTIVE};
   ASSERT_EQ(hardware_interface::return_type::OK,
             rm.set_component_state(std::string("right_") + kComponentName, active));

   auto request = rm.claim_command_interface("right_reactivate_gripper/reactivate_gripper_cmd");
   ASSERT_TRUE(compat::setValue(request, 1.0));
   ASSERT_TRUE(compat::readWriteOk(rm.read(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01))));

   EXPECT_TRUE(std::isnan(compat::getValue(request).value_or(0.0))) << "the right gripper missed its request";
}

namespace {
//! The component's own ros2_control block, as on_init receives it.
hardware_interface::HardwareInfo hardwareInfo(const std::string& urdf)
{
   for(const hardware_interface::HardwareInfo& info : hardware_interface::parse_control_resources_from_urdf(urdf))
   {
      if(info.name == kComponentName)
      {
         return info;
      }
   }
   return {};
}

//! A description declaring one extra state interface, by name.
std::string urdfDeclaring(const std::string& interface)
{
   std::string urdf = minimalRobotUrdf();
   const std::string anchor = R"(              <state_interface name="velocity"/>
)";
   const std::size_t at = urdf.find(anchor);
   urdf.insert(at + anchor.size(), "              <state_interface name=\"" + interface + "\"/>\n");
   return urdf;
}
} // namespace

/**
 * A description may declare a subset of the exported interfaces, but not a name
 * the driver does not write: the joint would then carry a state nothing ever
 * updates. on_init is driven directly, because the resource manager rejects
 * such a description for its own reasons and would hide this one.
 */
TEST(TestRobotiqGripperHardwareInterface, RejectsAStateInterfaceTheDriverDoesNotExport)
{
   RobotiqGripperHardwareInterface driver;

   EXPECT_EQ(hardware_interface::CallbackReturn::ERROR,
             driver.on_init(compat::onInitParams(hardwareInfo(urdfDeclaring("effort")))))
      << "on_init accepted a state interface the driver never writes";
}

/**
 * The reverse: a name the driver does export is accepted, so the rejection
 * above is about the name and not about declaring an interface at all.
 */
TEST(TestRobotiqGripperHardwareInterface, AcceptsEveryStateInterfaceItExports)
{
   RobotiqGripperHardwareInterface driver;

   EXPECT_EQ(hardware_interface::CallbackReturn::SUCCESS,
             driver.on_init(compat::onInitParams(hardwareInfo(urdfDeclaring("gripper_fault_severity")))));
}

/**
 * The driver has one GPIO, the reactivation handshake, and takes its name from
 * the description. A second one is refused rather than silently ignored.
 */
TEST(TestRobotiqGripperHardwareInterface, RejectsMoreThanOneGpio)
{
   std::string urdf = minimalRobotUrdf();
   const std::string anchor = "          </ros2_control>";
   urdf.insert(urdf.find(anchor), R"(            <gpio name="another_gpio">
              <command_interface name="another_cmd" />
            </gpio>
)");

   RobotiqGripperHardwareInterface driver;

   EXPECT_EQ(hardware_interface::CallbackReturn::ERROR, driver.on_init(compat::onInitParams(hardwareInfo(urdf))))
      << "on_init accepted a second GPIO";
}

/**
 * Every state interface reads NaN until the gripper has answered. The sentinel
 * is load-bearing for object_status and gripper_fault, where 0 is a real
 * reading: "moving" and "no fault".
 */
TEST(TestRobotiqGripperHardwareInterface, StateInterfacesReadNaNBeforeActivation)
{
   const std::string urdf = minimalRobotUrdf(R"(<param name="use_dummy">true</param>)");

   rclcpp::Node node{"test_robotiq_gripper_hardware_interface"};

   hardware_interface::ResourceManager rm = makeResourceManager(urdf, node);

   rclcpp_lifecycle::State inactive{lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                                    hardware_interface::lifecycle_state_names::INACTIVE};
   ASSERT_EQ(hardware_interface::return_type::OK, rm.set_component_state(kComponentName, inactive));

   for(const char* interface : {"motor_current", "object_status", "gripper_fault", "gripper_fault_severity"})
   {
      auto handle = rm.claim_state_interface(std::string{"robotiq_85_left_knuckle_joint/"} + interface);
      // Humble EOL: simplify to testing::IsNan, which Humble's bundled gmock does not have.
      EXPECT_TRUE(std::isnan(compat::getValue(handle).value_or(0.0))) << interface << " had a value to report";
   }
}

namespace {
//! White-box handle on the plugin: drives the lifecycle callbacks directly
//! over the SDK's fake gripper, with the exchange slowed down so the recovery
//! handshake spans many control cycles. Commands go through the exported
//! handles, as a controller's would.
class RecoveringGripper : public RobotiqGripperHardwareInterface
{
public:
   explicit RecoveringGripper(const std::string& extra_hardware_params = "")
   {
      EXPECT_EQ(CallbackReturn::SUCCESS,
                on_init(compat::onInitParams(
                   hardwareInfo(minimalRobotUrdf(R"(<param name="use_dummy">true</param>)" + extra_hardware_params)))));
      parameters_.connection.connectionFrequency = 20.0;
#ifdef ROBOTIQ_DRIVER_INTERFACES_OWN_VALUES
      std::ignore = on_export_state_interfaces();
      commands_ = on_export_command_interfaces();
#else
      // Humble EOL: delete this branch.
      commands_ = export_command_interfaces();
#endif
   }

   // An activation held at the gate would otherwise outlive the fixture's
   // members, which it reads, and the base class's destructor would wait on it
   // forever.
   ~RecoveringGripper() override
   {
      releaseActivation();
      if(activation_.valid())
      {
         activation_.wait();
      }
   }

   //! Hold every activation started from now on before it touches the gripper,
   //! until releaseActivation(): "not activated yet" and "still in flight" then
   //! hold however the threads are scheduled.
   void holdActivation()
   {
      gate_ = std::promise<void>{};
      gate_released_ = gate_.get_future().share();
      gate_held_ = true;
   }

   void releaseActivation()
   {
      if(gate_held_)
      {
         gate_.set_value();
         gate_held_ = false;
      }
   }

   //! Wait for the background activation to finish, without consuming it: the
   //! next read() does that.
   bool awaitActivation() const
   {
      return activation_.valid() && activation_.wait_for(std::chrono::seconds{30}) == std::future_status::ready;
   }

   void requestRecovery() { setCommand(kReactivateGripperGpio, kReactivateCmdInterface, 1.0); }
   void writeResponse(double value) { setCommand(kReactivateGripperGpio, kReactivateResponseInterface, value); }
   std::optional<double> response() { return command(kReactivateGripperGpio, kReactivateResponseInterface); }
   void setRecoveryTimeout(std::chrono::milliseconds timeout) { parameters_.activation_timeout = timeout; }
   void commandPosition(double position) { setCommand(joint(), hardware_interface::HW_IF_POSITION, position); }
   void commandSpeed(double speed) { setCommand(joint(), kMaxVelocityInterface, speed); }
   void commandForce(double force) { setCommand(joint(), kMaxEffortInterface, force); }
   uint8_t commandedPositionRegister() const { return gripper_->getCommand().positionRequest; }
   uint8_t commandedSpeedRegister() const { return gripper_->getCommand().speed; }
   uint8_t commandedForceRegister() const { return gripper_->getCommand().force; }
   double minSpeed() const { return parameters_.min_speed; }
   double maxSpeed() const { return parameters_.max_speed; }
   double maxForce() const { return parameters_.max_force; }
   bool recoveryInFlight() const { return recovery_.valid(); }
   bool recoveryHasFinished() const
   {
      return recovery_.valid() && recovery_.wait_for(std::chrono::seconds{0}) == std::future_status::ready;
   }
   bool gripperActivated() const { return gripper_->getStatus().gripperStatus.activated(); }
   bool activationInFlight() const { return activation_.valid(); }
   double positionState() const { return gripper_position_; }
   //! The states besides position and velocity: motor current, object status,
   //! fault code and fault severity.
   std::array<double, 4> otherStates() const
   {
      return {gripper_motor_current_, gripper_object_status_, gripper_fault_.code, gripper_fault_.severity};
   }
   std::optional<double> positionCommand() { return command(joint(), hardware_interface::HW_IF_POSITION); }
   std::optional<double> reactivationRequest() { return command(kReactivateGripperGpio, kReactivateCmdInterface); }
   //! The joint position of a fully open gripper, where an activation ends.
   double openPosition() const
   {
      return jointPositionFromRegister(parameters_.profile.openPosition,
                                       parameters_.closed_position,
                                       parameters_.profile);
   }
   //! The position register a joint position maps to.
   uint8_t positionRegister(double position) const
   {
      return registerFromJointPosition(position, parameters_.closed_position, parameters_.profile).value();
   }

protected:
   void beforeActivation() const override
   {
      if(gate_released_.valid())
      {
         gate_released_.wait();
      }
   }

private:
   std::promise<void> gate_;
   std::shared_future<void> gate_released_;
   bool gate_held_ = false;

   const std::string& joint() const { return info_.joints[0].name; }

   void setCommand(const std::string& prefix, const char* name, double value)
   {
      hardware_interface::CommandInterface* const command = findCommand(prefix, name);
      ASSERT_NE(nullptr, command);
      ASSERT_TRUE(compat::setValue(*command, value));
   }

   std::optional<double> command(const std::string& prefix, const char* name)
   {
      const hardware_interface::CommandInterface* const command = findCommand(prefix, name);
      if(command == nullptr)
      {
         return std::nullopt;
      }
      return compat::getValue(*command);
   }

   //! The exported command interface prefix/name; fails the test and returns
   //! nullptr if there is none.
   hardware_interface::CommandInterface* findCommand(const std::string& prefix, const char* name)
   {
      const std::string full_name = prefix + "/" + name;
      for(auto& command : commands_)
      {
         if(handle(command).get_name() == full_name)
         {
            return &handle(command);
         }
      }
      ADD_FAILURE() << full_name << " is not exported";
      return nullptr;
   }

#ifdef ROBOTIQ_DRIVER_INTERFACES_OWN_VALUES
   static hardware_interface::CommandInterface& handle(const hardware_interface::CommandInterface::SharedPtr& command)
   {
      return *command;
   }

   std::vector<hardware_interface::CommandInterface::SharedPtr> commands_;
#else
   // Humble EOL: delete this branch.
   static hardware_interface::CommandInterface& handle(hardware_interface::CommandInterface& command)
   {
      return command;
   }

   std::vector<hardware_interface::CommandInterface> commands_;
#endif
};
} // namespace

/**
 * A GPIO recovery runs the reset handshake on a background thread. A
 * deactivation arriving while it is in flight must wait for it: both drive
 * rACT, and racing them lets the recovery re-assert rACT after the reset,
 * leaving the gripper activated after on_deactivate reported success.
 */
TEST(TestRobotiqGripperHardwareInterface, DeactivationWaitsForAnInFlightRecovery)
{
   RecoveringGripper gripper;
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   gripper.requestRecovery();
   ASSERT_EQ(hardware_interface::return_type::OK, gripper.read(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   ASSERT_TRUE(gripper.recoveryInFlight());

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_TRUE(gripper.recoveryHasFinished()) << "on_deactivate returned while the recovery was still running";
   // on_deactivate does not return until the gripper reports the bit cleared,
   // and the recovery that could re-assert it has been awaited above.
   EXPECT_FALSE(gripper.gripperActivated());

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * write() is suppressed while a recovery is in flight: the handshake drives
 * rACT itself, and a position command landing mid-reset aborts it.
 */
TEST(TestRobotiqGripperHardwareInterface, WriteIsSuppressedDuringARecovery)
{
   RecoveringGripper gripper;
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   gripper.commandPosition(0.0);
   ASSERT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   const uint8_t before = gripper.commandedPositionRegister();

   gripper.requestRecovery();
   ASSERT_EQ(hardware_interface::return_type::OK, gripper.read(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   ASSERT_TRUE(gripper.recoveryInFlight());

   gripper.commandPosition(0.7929);
   EXPECT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   EXPECT_EQ(before, gripper.commandedPositionRegister()) << "write() reached the gripper during a recovery";

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * A recovery that fails reports 0.0 on the response, so the activation
 * controller's service answers at once instead of waiting out its timeout.
 * The recovery gets no time at all, so the SDK refuses to start the handshake
 * and the recovery times out.
 */
TEST(TestRobotiqGripperHardwareInterface, AFailedRecoveryReportsZeroOnTheResponse)
{
   RecoveringGripper gripper;
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   gripper.setRecoveryTimeout(std::chrono::milliseconds{0});
   // Pending, as the activation controller leaves it before raising the request.
   gripper.writeResponse(2.0);
   gripper.requestRecovery();

   const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{5};
   do
   {
      ASSERT_EQ(hardware_interface::return_type::OK,
                gripper.read(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
      std::this_thread::sleep_for(std::chrono::milliseconds{5});
   } while(gripper.recoveryInFlight() && std::chrono::steady_clock::now() < deadline);

   ASSERT_FALSE(gripper.recoveryInFlight()) << "the recovery never finished";
   EXPECT_EQ(0.0, gripper.response().value_or(-1.0)) << "the failed recovery was not reported";

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * A controller can write a NaN to set_gripper_max_velocity. That register then
 * has no value to compute, so it keeps the one it had while the position it
 * could compute goes through.
 */
TEST(TestRobotiqGripperHardwareInterface, AnUnmappableSpeedKeepsThePreviousOne)
{
   RecoveringGripper gripper;
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   gripper.commandPosition(0.0);
   gripper.commandSpeed(0.05);
   ASSERT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   const uint8_t speed = gripper.commandedSpeedRegister();
   const uint8_t position = gripper.commandedPositionRegister();
   ASSERT_GT(speed, 0);

   gripper.commandSpeed(std::numeric_limits<double>::quiet_NaN());
   gripper.commandPosition(0.7929);
   EXPECT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   EXPECT_EQ(speed, gripper.commandedSpeedRegister()) << "a NaN speed reached the gripper as a register";
   EXPECT_NE(position, gripper.commandedPositionRegister()) << "the position command stopped following";

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * Speed is written in SI and scales over the gripper's real speed range: rSP 0
 * is the profile's slowest speed, not a standstill, so a slower request floors there
 * rather than asking for a speed the gripper cannot do. Force spans from zero,
 * having no such floor, and half of it lands on 128 rather than 127.
 */
TEST(TestRobotiqGripperHardwareInterface, SpeedAndForceScaleOverTheirOwnRange)
{
   RecoveringGripper gripper;
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   gripper.commandPosition(0.0);
   // Three fifths of the speed span, which is not a rounding tie the way half
   // of the force scale is.
   gripper.commandSpeed(gripper.minSpeed() + 0.6 * (gripper.maxSpeed() - gripper.minSpeed()));
   gripper.commandForce(gripper.maxForce() / 2.0);
   ASSERT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   EXPECT_EQ(153, gripper.commandedSpeedRegister());
   EXPECT_EQ(128, gripper.commandedForceRegister());

   gripper.commandSpeed(gripper.minSpeed() / 2.0);
   gripper.commandForce(0.0);
   ASSERT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   EXPECT_EQ(0, gripper.commandedSpeedRegister()) << "a speed under the gripper's minimum did not floor at rSP 0";
   EXPECT_EQ(0, gripper.commandedForceRegister());

   gripper.commandSpeed(2.0 * gripper.maxSpeed());
   gripper.commandForce(2.0 * gripper.maxForce());
   ASSERT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   EXPECT_EQ(255, gripper.commandedSpeedRegister()) << "a speed beyond full scale wrapped instead of saturating";
   EXPECT_EQ(255, gripper.commandedForceRegister()) << "a force beyond full scale wrapped instead of saturating";

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * gripper_speed_multiplier is a fraction of the register range on every
 * model, so the seed spans the profile's speed range, not the 2F-85's: on a
 * Hand-E, half the 2F-85's range is above the joint's top speed.
 */
TEST(TestRobotiqGripperHardwareInterface, TheMultipliersAreFractionsOfTheirFullScales)
{
   RecoveringGripper gripper{R"(<param name="gripper_profile">hand_e</param>
                                <param name="gripper_max_force">185</param>
                                <param name="gripper_speed_multiplier">0.5</param>)"};
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   gripper.commandPosition(0.0);
   ASSERT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   EXPECT_NEAR(127.5, gripper.commandedSpeedRegister(), 0.5);
   EXPECT_EQ(128, gripper.commandedForceRegister()); // gripper_force_multiplier 0.5

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * on_cleanup with a recovery still in flight has to await it: the recovery
 * borrows the gripper it is about to destroy.
 */
TEST(TestRobotiqGripperHardwareInterface, CleanupAwaitsAnInFlightRecovery)
{
   RecoveringGripper gripper;
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   gripper.requestRecovery();
   ASSERT_EQ(hardware_interface::return_type::OK, gripper.read(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   ASSERT_TRUE(gripper.recoveryInFlight());

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
   EXPECT_FALSE(gripper.recoveryInFlight()) << "on_cleanup returned with the recovery still outstanding";
}

/**
 * on_shutdown and on_error take the same path as on_cleanup, so an error
 * transition does not leave the exchange thread running.
 */
TEST(TestRobotiqGripperHardwareInterface, ShutdownAndErrorReleaseTheGripper)
{
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   for(const bool via_error : {false, true})
   {
      RecoveringGripper gripper;
      ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
      ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

      EXPECT_EQ(CallbackReturn::SUCCESS, via_error ? gripper.on_error(state) : gripper.on_shutdown(state));
      // read() reports ERROR once the gripper is gone, which is how we know it
      // was released rather than left running.
      EXPECT_EQ(hardware_interface::return_type::ERROR,
                gripper.read(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   }
}

namespace {
constexpr const char* kAsynchronousActivation = R"(<param name="asynchronous_activation">true</param>)";

hardware_interface::return_type readOnce(RecoveringGripper& gripper)
{
   return gripper.read(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01));
}

bool allNaN(const std::array<double, 4>& values)
{
   return std::all_of(values.begin(), values.end(), [](double value) { return std::isnan(value); });
}
} // namespace

/**
 * The blocking activation fails the transition when the gripper does not
 * activate in time. It gets no time at all here, so it times out.
 */
TEST(TestRobotiqGripperHardwareInterface, AFailedActivationFailsTheTransition)
{
   RecoveringGripper gripper;
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   gripper.setRecoveryTimeout(std::chrono::milliseconds{0});
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   EXPECT_EQ(CallbackReturn::ERROR, gripper.on_activate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * With asynchronous_activation, on_activate returns before the gripper has
 * activated, so the transition does not block the controller manager for the
 * calibration sweep. read() completes the activation.
 */
TEST(TestRobotiqGripperHardwareInterface, AsynchronousActivationReturnsBeforeTheGripperActivates)
{
   RecoveringGripper gripper{kAsynchronousActivation};
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   gripper.holdActivation();
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));
   EXPECT_TRUE(gripper.activationInFlight());
   EXPECT_FALSE(gripper.gripperActivated()) << "on_activate waited for the activation";

   gripper.releaseActivation();
   ASSERT_TRUE(gripper.awaitActivation());
   EXPECT_EQ(hardware_interface::return_type::OK, readOnce(gripper));
   EXPECT_FALSE(gripper.activationInFlight()) << "read() did not complete the activation";
   EXPECT_TRUE(gripper.gripperActivated());

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * While the activation runs, the position state and command read the open
 * position the activation ends at, a placeholder rather than a reading: a
 * controller activated meanwhile seeds its hold target from it. The other
 * states read NaN, "no reading". Once the activation completes, the position
 * command is seeded from the settled reading, replacing whatever was written
 * meanwhile.
 */
TEST(TestRobotiqGripperHardwareInterface, AsynchronousActivationPublishesThePositionItEndsAt)
{
   RecoveringGripper gripper{kAsynchronousActivation};
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   gripper.holdActivation();
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   for(int cycle = 0; cycle < 5; ++cycle)
   {
      ASSERT_EQ(hardware_interface::return_type::OK, readOnce(gripper));
      ASSERT_TRUE(gripper.activationInFlight());
      EXPECT_DOUBLE_EQ(gripper.openPosition(), gripper.positionState());
      EXPECT_DOUBLE_EQ(gripper.openPosition(), gripper.positionCommand().value_or(-1.0));
      EXPECT_TRUE(allNaN(gripper.otherStates())) << "a state other than position reported a reading";
   }

   constexpr double kClosed = 0.7929;
   gripper.commandPosition(kClosed);
   gripper.releaseActivation();
   ASSERT_TRUE(gripper.awaitActivation());
   ASSERT_EQ(hardware_interface::return_type::OK, readOnce(gripper));
   ASSERT_FALSE(gripper.activationInFlight());

   EXPECT_DOUBLE_EQ(gripper.positionState(), gripper.positionCommand().value_or(-1.0))
      << "the position command was not seeded from the settled reading";
   EXPECT_NE(kClosed, gripper.positionCommand().value_or(kClosed))
      << "a command written during the activation survived it";

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * Reactivating after a deactivation: the states other than position do not
 * keep the last reading of the previous activation through the new one. A
 * controller would take it as current; the gripper controller, for one, would
 * record a stale object status as its baseline.
 */
TEST(TestRobotiqGripperHardwareInterface, AnAsynchronousReactivationPublishesNoStaleReading)
{
   RecoveringGripper gripper{kAsynchronousActivation};
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));
   ASSERT_TRUE(gripper.awaitActivation());
   ASSERT_EQ(hardware_interface::return_type::OK, readOnce(gripper));
   ASSERT_FALSE(allNaN(gripper.otherStates())) << "the first activation left no reading to go stale";
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));

   gripper.holdActivation();
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));
   ASSERT_EQ(hardware_interface::return_type::OK, readOnce(gripper));
   ASSERT_TRUE(gripper.activationInFlight());
   EXPECT_TRUE(allNaN(gripper.otherStates())) << "a reading from the previous activation was published as current";

   gripper.releaseActivation();
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * write() is suppressed while the activation runs, as during a recovery, and
 * reaches the gripper again once it completes.
 */
TEST(TestRobotiqGripperHardwareInterface, WriteIsSuppressedDuringAnAsynchronousActivation)
{
   RecoveringGripper gripper{kAsynchronousActivation};
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   gripper.holdActivation();
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   constexpr double kClosed = 0.7929;
   gripper.commandPosition(kClosed);
   EXPECT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   EXPECT_NE(gripper.positionRegister(kClosed), gripper.commandedPositionRegister())
      << "write() reached the gripper during the activation";

   gripper.releaseActivation();
   ASSERT_TRUE(gripper.awaitActivation());
   ASSERT_EQ(hardware_interface::return_type::OK, readOnce(gripper));
   ASSERT_FALSE(gripper.activationInFlight());
   gripper.commandPosition(kClosed);
   EXPECT_EQ(hardware_interface::return_type::OK, gripper.write(rclcpp::Time{0}, rclcpp::Duration::from_seconds(0.01)));
   EXPECT_EQ(gripper.positionRegister(kClosed), gripper.commandedPositionRegister())
      << "write() did not resume after the activation";

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * A reactivation request arriving while the activation runs starts no
 * recovery, since both handshakes drive rACT. The activation is the same reset
 * handshake, so its result answers the request: the activation controller's
 * service returns then, rather than waiting out its timeout.
 */
TEST(TestRobotiqGripperHardwareInterface, AReactivationRequestDuringAnAsynchronousActivationIsAnsweredByIt)
{
   RecoveringGripper gripper{kAsynchronousActivation};
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   gripper.holdActivation();
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));

   // Pending, as the activation controller leaves it before raising the request.
   gripper.writeResponse(2.0);
   gripper.requestRecovery();
   ASSERT_EQ(hardware_interface::return_type::OK, readOnce(gripper));
   ASSERT_TRUE(gripper.activationInFlight());
   EXPECT_FALSE(gripper.recoveryInFlight());
   // Humble EOL: simplify to testing::IsNan, which Humble's bundled gmock does not have.
   EXPECT_TRUE(std::isnan(gripper.reactivationRequest().value_or(0.0))) << "the request was not cleared";
   EXPECT_EQ(2.0, gripper.response().value_or(-1.0)) << "the request was answered before the activation completed";

   gripper.releaseActivation();
   ASSERT_TRUE(gripper.awaitActivation());
   ASSERT_EQ(hardware_interface::return_type::OK, readOnce(gripper));
   EXPECT_EQ(1.0, gripper.response().value_or(-1.0)) << "the activation did not answer the request";
   EXPECT_FALSE(gripper.recoveryInFlight());

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
}

/**
 * An activation that fails can no longer fail the transition, which has
 * returned; read() reports it instead, so the controller manager takes the
 * component down as for any failed read. A reactivation request it was to
 * answer reads 0.0. It gets no time at all here, so it times out.
 */
TEST(TestRobotiqGripperHardwareInterface, AFailedAsynchronousActivationFailsTheNextRead)
{
   RecoveringGripper gripper{kAsynchronousActivation};
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   gripper.setRecoveryTimeout(std::chrono::milliseconds{0});
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
   gripper.holdActivation();
   ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));
   gripper.writeResponse(2.0);
   gripper.requestRecovery();
   ASSERT_EQ(hardware_interface::return_type::OK, readOnce(gripper));

   gripper.releaseActivation();
   ASSERT_TRUE(gripper.awaitActivation());
   EXPECT_EQ(hardware_interface::return_type::ERROR, readOnce(gripper));
   EXPECT_FALSE(gripper.activationInFlight());
   EXPECT_EQ(0.0, gripper.response().value_or(-1.0)) << "the failed activation did not answer the request";

   EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_error(state));
}

/**
 * A deactivation or cleanup arriving while the activation runs waits for it:
 * it borrows the gripper, and racing the reset could leave the gripper
 * activated after on_deactivate reported success. A reactivation request the
 * activation was to answer reads 0.0, since the reset undoes the activation.
 */
TEST(TestRobotiqGripperHardwareInterface, DeactivationAndCleanupAwaitAnInFlightActivation)
{
   const rclcpp_lifecycle::State state;
   using CallbackReturn = RobotiqGripperHardwareInterface::CallbackReturn;

   for(const bool deactivate : {true, false})
   {
      RecoveringGripper gripper{kAsynchronousActivation};
      ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_configure(state));
      gripper.holdActivation();
      ASSERT_EQ(CallbackReturn::SUCCESS, gripper.on_activate(state));
      gripper.writeResponse(2.0);
      gripper.requestRecovery();
      ASSERT_EQ(hardware_interface::return_type::OK, readOnce(gripper));
      ASSERT_TRUE(gripper.activationInFlight());

      // Released, not finished: the transitions below have to wait for it.
      gripper.releaseActivation();
      if(deactivate)
      {
         EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_deactivate(state));
         EXPECT_FALSE(gripper.activationInFlight()) << "on_deactivate returned with the activation outstanding";
         EXPECT_FALSE(gripper.gripperActivated());
         EXPECT_EQ(0.0, gripper.response().value_or(-1.0)) << "the deactivation did not answer the request";
      }
      EXPECT_EQ(CallbackReturn::SUCCESS, gripper.on_cleanup(state));
      EXPECT_FALSE(gripper.activationInFlight()) << "on_cleanup returned with the activation outstanding";
   }
}

namespace {
// pluginlib finds the hardware interface through the ament index in the install
// tree, so the tests that load it by name need this build's install prefix on
// AMENT_PREFIX_PATH. Nothing else provides it — not ctest, not an IDE, not a
// shell — and prepending a prefix that is already there costs nothing. Done at
// static initialization: once per process, before the shared main() from
// robotiq_test_support starts rclcpp.
[[maybe_unused]] const bool installed_plugin_announced = [] {
   const char* const search_path = std::getenv("AMENT_PREFIX_PATH");
   const std::string prefix = ROBOTIQ_DRIVER_INSTALL_PREFIX;
   setenv("AMENT_PREFIX_PATH", (search_path ? prefix + ":" + search_path : prefix).c_str(), 1);
   return true;
}();
} // namespace
} // namespace robotiq_driver::test
