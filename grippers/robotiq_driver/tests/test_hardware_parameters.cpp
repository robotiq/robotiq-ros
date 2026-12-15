// Copyright (c) 2026 Robotiq, Inc.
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

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

#include <robotiq_driver/gripper_scaling.hpp>
#include <robotiq_driver/hardware_parameters.hpp>

#include <rclcpp/logger.hpp>

namespace robotiq_driver::test {
namespace {
const rclcpp::Logger& logger()
{
   static const rclcpp::Logger instance = rclcpp::get_logger("test_hardware_parameters");
   return instance;
}

//! A HardwareInfo carrying only the mandatory closed position, plus whatever
//! the test adds on top.
hardware_interface::HardwareInfo info_with(std::map<std::string, std::string> parameters = {})
{
   hardware_interface::HardwareInfo info;
   info.hardware_parameters.emplace("gripper_closed_position", "0.7929");
   for(auto& [name, value] : parameters)
   {
      info.hardware_parameters.insert_or_assign(name, value);
   }
   return info;
}
} // namespace

TEST(HardwareParameters, DefaultsMatchTheSdkConnectionDefaults)
{
   const GripperParameters parameters = parseParameters(info_with(), logger());

   // Spelled out rather than compared against the kDefault constants: this
   // test pins the values themselves, and against the constants it would pass
   // whatever they drifted to.
   EXPECT_EQ("/dev/ttyUSB0", parameters.connection.serial.port);
   EXPECT_EQ(115200u, parameters.connection.serial.baudrate);
   EXPECT_EQ(std::chrono::milliseconds{500}, parameters.connection.serial.timeout);
   EXPECT_EQ(0x09, parameters.connection.modbusSlaveAddress);
   EXPECT_DOUBLE_EQ(100.0, parameters.connection.connectionFrequency);
   EXPECT_EQ(std::chrono::milliseconds{15000}, parameters.activation_timeout);
}

TEST(HardwareParameters, ReadsTheConnectionParameters)
{
   const GripperParameters parameters =
      parseParameters(info_with({{"COM_port", "/dev/ttyUSB7"}, {"baudrate", "57600"}, {"connection_frequency", "50"}}),
                      logger());

   EXPECT_EQ("/dev/ttyUSB7", parameters.connection.serial.port);
   EXPECT_EQ(57600u, parameters.connection.serial.baudrate);
   EXPECT_DOUBLE_EQ(50.0, parameters.connection.connectionFrequency);
}

TEST(HardwareParameters, ABaudrateTheSerialPortCannotUseKeepsTheDefault)
{
   // Now that a launch argument feeds this, the ways someone writes the rate
   // wrong matter: std::stoul alone reads "115200bps" as 115200 and "1.152e5"
   // as 1, and 0 or a wrapped negative is no rate at all.
   for(const char* unusable : {"115200bps", "1.152e5", "115 200", "0", "-1", "2000000", ""})
   {
      EXPECT_EQ(kBaudrateDefault,
                parseParameters(info_with({{"baudrate", unusable}}), logger()).connection.serial.baudrate)
         << "baudrate '" << unusable << "'";
   }
}

TEST(HardwareParameters, ASlaveAddressWithTrailingCharactersKeepsTheDefault)
{
   EXPECT_EQ(kSlaveAddressDefault,
             parseParameters(info_with({{"slave_address", "0x9 (default)"}}), logger()).connection.modbusSlaveAddress);
}

TEST(HardwareParameters, AClosedPositionItCannotDivideByIsFatal)
{
   // on_init turns this into CallbackReturn::ERROR. PickNik accepted it and
   // then produced an undefined register from the division.
   EXPECT_THROW(static_cast<void>(parseParameters(info_with({{"gripper_closed_position", "0"}}), logger())),
                std::invalid_argument);
   EXPECT_THROW(static_cast<void>(parseParameters(info_with({{"gripper_closed_position", "nan"}}), logger())),
                std::invalid_argument);
   EXPECT_THROW(static_cast<void>(parseParameters(info_with({{"gripper_closed_position", "inf"}}), logger())),
                std::invalid_argument);
}

TEST(HardwareParameters, ANegativeClosedPositionIsSupported)
{
   // A joint whose closed direction is negative: the mapping inverts and works,
   // as it did under PickNik.
   EXPECT_DOUBLE_EQ(-0.7929,
                    parseParameters(info_with({{"gripper_closed_position", "-0.7929"}}), logger()).closed_position);
}

TEST(HardwareParameters, SlaveAddressTakesTheManualsHexOrPlainDecimal)
{
   // The manual prints the address in hex and a description may pass it through
   // verbatim; a bare number is the decimal it looks like. PickNik read
   // everything as hex, so "10" meant 16.
   EXPECT_EQ(0x12, parseParameters(info_with({{"slave_address", "0x12"}}), logger()).connection.modbusSlaveAddress);
   EXPECT_EQ(9, parseParameters(info_with({{"slave_address", "9"}}), logger()).connection.modbusSlaveAddress);
   EXPECT_EQ(10, parseParameters(info_with({{"slave_address", "10"}}), logger()).connection.modbusSlaveAddress);
}

TEST(HardwareParameters, ASlaveAddressBeyondAByteKeepsTheDefault)
{
   EXPECT_EQ(kSlaveAddressDefault,
             parseParameters(info_with({{"slave_address", "0x1FF"}}), logger()).connection.modbusSlaveAddress);
}

TEST(HardwareParameters, TimeoutsAreSecondsInTheUrdfAndMillisecondsInTheConfig)
{
   const GripperParameters parameters =
      parseParameters(info_with({{"timeout", "0.25"}, {"activation_timeout", "30"}}), logger());

   EXPECT_EQ(std::chrono::milliseconds{250}, parameters.connection.serial.timeout);
   EXPECT_EQ(std::chrono::milliseconds{30000}, parameters.activation_timeout);
}

TEST(HardwareParameters, ReadsTheScalingParameters)
{
   const GripperParameters parameters = parseParameters(info_with({{"gripper_max_speed", "0.2"},
                                                                   {"gripper_max_force", "185"},
                                                                   {"gripper_speed_multiplier", "0.75"},
                                                                   {"gripper_force_multiplier", "0.5"}}),
                                                        logger());

   EXPECT_DOUBLE_EQ(0.7929, parameters.closed_position);
   EXPECT_DOUBLE_EQ(0.2, parameters.max_speed);
   EXPECT_DOUBLE_EQ(185.0, parameters.max_force);
   EXPECT_DOUBLE_EQ(0.75, parameters.speed_multiplier);
   EXPECT_DOUBLE_EQ(0.5, parameters.force_multiplier);
}

TEST(HardwareParameters, AMalformedParameterFallsBackToItsDefault)
{
   // One unparsable string in the description must not take the gripper
   // down at startup — it is reported and the default stands.
   const GripperParameters parameters =
      parseParameters(info_with({{"baudrate", "fast"}, {"gripper_max_force", ""}}), logger());

   EXPECT_EQ(kBaudrateDefault, parameters.connection.serial.baudrate);
   EXPECT_DOUBLE_EQ(kMaxForceDefault, parameters.max_force);
}

TEST(HardwareParameters, AnUnusableScaleFallsBackToItsDefault)
{
   // Both are divisors of the register arithmetic, so a bad value is caught
   // here rather than at each use.
   for(const char* unusable : {"0", "-1", "-235", "nan", "-inf"})
   {
      const GripperParameters parameters =
         parseParameters(info_with({{"gripper_max_force", unusable}, {"gripper_max_speed", unusable}}), logger());

      EXPECT_DOUBLE_EQ(kMaxForceDefault, parameters.max_force) << "gripper_max_force '" << unusable << "'";
      EXPECT_DOUBLE_EQ(kMaxSpeedDefault, parameters.max_speed) << "gripper_max_speed '" << unusable << "'";
   }
}

TEST(HardwareParameters, ParseFullScaleTakesWhatTheParserKeeps)
{
   EXPECT_EQ(0.075, parseFullScale("0.075"));
   for(const char* unusable : {"0", "-1", "nan", "-inf", "inf", "fast", ""})
   {
      EXPECT_FALSE(parseFullScale(unusable).has_value()) << "'" << unusable << "'";
   }
}

TEST(HardwareParameters, TheSpeedRangeDefaultsToTheProfiles)
{
   EXPECT_DOUBLE_EQ(Robotiq::profiles::k2F85.minSpeed, parseParameters(info_with(), logger()).min_speed);
   EXPECT_DOUBLE_EQ(Robotiq::profiles::k2F85.maxSpeed, parseParameters(info_with(), logger()).max_speed);

   const GripperParameters c10 = parseParameters(info_with({{"gripper_profile", "hand_e_c10"}}), logger());
   EXPECT_DOUBLE_EQ(Robotiq::profiles::kHandEC10.minSpeed / 2.0, c10.min_speed) << "the joint is one finger";
   EXPECT_DOUBLE_EQ(Robotiq::profiles::kHandEC10.maxSpeed / 2.0, c10.max_speed);

   const GripperParameters overridden =
      parseParameters(info_with({{"gripper_profile", "hand_e_c10"}, {"gripper_max_speed", "0.05"}}), logger());
   EXPECT_DOUBLE_EQ(Robotiq::profiles::kHandEC10.minSpeed / 2.0, overridden.min_speed);
   EXPECT_DOUBLE_EQ(0.05, overridden.max_speed);
}

TEST(HardwareParameters, OnlyTheHandEFamilysSpeedIsOneFingers)
{
   for(const auto& [name, share] : {std::pair{"2f_85", 1.0},
                                    std::pair{"2f_140", 1.0},
                                    std::pair{"hand_e", 0.5},
                                    std::pair{"hand_e_100", 0.5},
                                    std::pair{"hand_e_c10", 0.5}})
   {
      const Robotiq::DeviceProfile profile = profileNamed(name).value();
      EXPECT_DOUBLE_EQ(share * profile.maxSpeed, commandSpeedRange(profile).max_speed) << name;
   }
}

TEST(HardwareParameters, AMaxSpeedNotAboveTheFloorScalesFromZero)
{
   const GripperParameters parameters = parseParameters(info_with({{"gripper_max_speed", "0.015"}}), logger());
   EXPECT_DOUBLE_EQ(0.0, parameters.min_speed) << "the profile's floor is above this scale";
   EXPECT_DOUBLE_EQ(0.015, parameters.max_speed);
}

TEST(HardwareParameters, AMissingClosedPositionIsFatal)
{
   // Unlike every other parameter this one has no defensible default: a
   // guessed value mis-scales every position the gripper is ever given.
   hardware_interface::HardwareInfo info;
   EXPECT_THROW(static_cast<void>(parseParameters(info, logger())), std::out_of_range);
}

TEST(HardwareParameters, TheProfileDefaultsToThe2F85)
{
   EXPECT_EQ(Robotiq::profiles::k2F85.closedPosition, parseParameters(info_with(), logger()).profile.closedPosition);
}

TEST(HardwareParameters, ReadsTheProfile)
{
   const GripperParameters hand_e = parseParameters(info_with({{"gripper_profile", "hand_e"}}), logger());
   EXPECT_EQ(Robotiq::profiles::kHandE.openPosition, hand_e.profile.openPosition);
   EXPECT_EQ(Robotiq::profiles::kHandE.closedPosition, hand_e.profile.closedPosition);
   const GripperParameters two_finger = parseParameters(info_with({{"gripper_profile", "2f_85"}}), logger());
   EXPECT_EQ(Robotiq::profiles::k2F85.maxOpening, two_finger.profile.maxOpening);
   const GripperParameters wide = parseParameters(info_with({{"gripper_profile", "2f_140"}}), logger());
   EXPECT_EQ(Robotiq::profiles::k2F140.maxOpening, wide.profile.maxOpening);
   // The C10 shares the Hand-E's register band, so its opening tells the two apart.
   const GripperParameters hand_e_c10 = parseParameters(info_with({{"gripper_profile", "hand_e_c10"}}), logger());
   EXPECT_EQ(Robotiq::profiles::kHandEC10.maxOpening, hand_e_c10.profile.maxOpening);
   EXPECT_NE(Robotiq::profiles::kHandE.maxOpening, hand_e_c10.profile.maxOpening);
   // Likewise the Hand-E 100.
   const GripperParameters hand_e_100 = parseParameters(info_with({{"gripper_profile", "hand_e_100"}}), logger());
   EXPECT_EQ(Robotiq::profiles::kHandE100.maxOpening, hand_e_100.profile.maxOpening);
   EXPECT_NE(Robotiq::profiles::kHandE.maxOpening, hand_e_100.profile.maxOpening);
}

TEST(HardwareParameters, ReadsAProfileSurroundedByWhitespace)
{
   const GripperParameters hand_e = parseParameters(info_with({{"gripper_profile", "\n  hand_e\n"}}), logger());
   EXPECT_EQ(Robotiq::profiles::kHandE.closedPosition, hand_e.profile.closedPosition);
}

TEST(HardwareParameters, AnUnknownProfileIsFatal)
{
   EXPECT_THROW(static_cast<void>(parseParameters(info_with({{"gripper_profile", "hand-e"}}), logger())),
                std::invalid_argument);
   EXPECT_THROW(static_cast<void>(parseParameters(info_with({{"gripper_profile", ""}}), logger())),
                std::invalid_argument);
   EXPECT_THROW(static_cast<void>(parseParameters(info_with({{"gripper_profile", " \n "}}), logger())),
                std::invalid_argument);
}

// The spellings a flag parameter reads as off and as on, shared by every flag
// so that they cannot drift apart.
constexpr std::array<const char*, 7> kFalseLikeSpellings{"false", "False", "FALSE", "0", "no", "off", ""};
constexpr std::array<const char*, 4> kNotFalseLikeSpellings{"true", "True", "1", "yes"};

TEST(HardwareParameters, UseDummyDefaultsOff)
{
   EXPECT_FALSE(parseParameters(info_with(), logger()).use_dummy);
}

TEST(HardwareParameters, WhenUseDummyIsFalseLike_thenTheRealGripperIsUsed)
{
   for(const char* spelling : kFalseLikeSpellings)
   {
      EXPECT_FALSE(parseParameters(info_with({{"use_dummy", spelling}}), logger()).use_dummy)
         << "'" << spelling << "' should not select the fake gripper";
   }
}

TEST(HardwareParameters, WhenUseDummyIsNotFalseLike_thenTheDummyIsUsed)
{
   for(const char* spelling : kNotFalseLikeSpellings)
   {
      EXPECT_TRUE(parseParameters(info_with({{"use_dummy", spelling}}), logger()).use_dummy)
         << "'" << spelling << "' should select the fake gripper";
   }
}

TEST(HardwareParameters, AsynchronousActivationDefaultsOff)
{
   EXPECT_FALSE(parseParameters(info_with(), logger()).asynchronous_activation);
}

TEST(HardwareParameters, AsynchronousActivationIsOffWhenParameterIsFalseLike)
{
   for(const char* spelling : kFalseLikeSpellings)
   {
      EXPECT_FALSE(
         parseParameters(info_with({{"asynchronous_activation", spelling}}), logger()).asynchronous_activation)
         << "'" << spelling << "' should keep the activation blocking";
   }
}

TEST(HardwareParameters, AsynchronousActivationIsOnWhenParameterIsNotFalseLike)
{
   for(const char* spelling : kNotFalseLikeSpellings)
   {
      EXPECT_TRUE(parseParameters(info_with({{"asynchronous_activation", spelling}}), logger()).asynchronous_activation)
         << "'" << spelling << "' should activate asynchronously";
   }
}
} // namespace robotiq_driver::test
