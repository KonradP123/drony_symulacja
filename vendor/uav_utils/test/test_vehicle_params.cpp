// Copyright 2026 Hubert Szolc, EPAS Group, AGH University of Krakow

// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:

// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.

// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <gtest/gtest.h>

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "uav_utils/vehicle_params.hpp"

namespace
{

constexpr double kThrustCoefficient = 8.38755e-06;
constexpr double kTorqueRatio = 0.016;
constexpr double kMaxRotorSpeed = 1000.0;
constexpr double kArmLength = 0.174;

std::vector<rclcpp::Parameter> x500_parameters()
{
  return {
    rclcpp::Parameter("vehicle.mass", 2.1),
    rclcpp::Parameter("vehicle.gravity", 9.81),
    rclcpp::Parameter("vehicle.inertia", std::vector<double>{0.02167, 0.02168, 0.04}),
    rclcpp::Parameter("vehicle.arm_length", kArmLength),
    rclcpp::Parameter("vehicle.thrust_coefficient", kThrustCoefficient),
    rclcpp::Parameter("vehicle.torque_coefficient", kTorqueRatio),
    rclcpp::Parameter("vehicle.max_rotor_speed", kMaxRotorSpeed),
    rclcpp::Parameter("vehicle.motor_time_constant", 0.0125),
  };
}

std::vector<rclcpp::Parameter> replace(
  std::vector<rclcpp::Parameter> parameters, const rclcpp::Parameter & replacement)
{
  for (auto & parameter : parameters) {
    if (parameter.get_name() == replacement.get_name()) {
      parameter = replacement;
    }
  }
  return parameters;
}

std::vector<rclcpp::Parameter> remove(
  std::vector<rclcpp::Parameter> parameters, const std::string & name)
{
  std::vector<rclcpp::Parameter> result;
  for (const auto & parameter : parameters) {
    if (parameter.get_name() != name) {
      result.push_back(parameter);
    }
  }
  return result;
}

epas::VehicleParams load(const std::vector<rclcpp::Parameter> & parameters)
{
  auto node = std::make_shared<rclcpp::Node>(
    "vehicle_params_test", rclcpp::NodeOptions().parameter_overrides(parameters));
  return epas::declare_vehicle_params(*node);
}

}  // namespace

class VehicleParamsTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(VehicleParamsTest, MaxThrustMatchesRotorModel)
{
  const auto vehicle = load(x500_parameters());
  EXPECT_NEAR(vehicle.max_thrust(), 4.0 * kThrustCoefficient * 1e6, 1e-9);
}

TEST_F(VehicleParamsTest, MaxTorqueUsesTwoRotorsPerAxis)
{
  const auto vehicle = load(x500_parameters());
  const double max_rotor_thrust = kThrustCoefficient * kMaxRotorSpeed * kMaxRotorSpeed;
  EXPECT_NEAR(vehicle.max_torque().x(), 2.0 * kArmLength * max_rotor_thrust, 1e-9);
  EXPECT_NEAR(vehicle.max_torque().y(), 2.0 * kArmLength * max_rotor_thrust, 1e-9);
  EXPECT_NEAR(vehicle.max_torque().z(), 2.0 * kTorqueRatio * max_rotor_thrust, 1e-9);
}

TEST_F(VehicleParamsTest, ReadsInertiaVector)
{
  const auto vehicle = load(x500_parameters());
  EXPECT_DOUBLE_EQ(vehicle.inertia.x(), 0.02167);
  EXPECT_DOUBLE_EQ(vehicle.inertia.y(), 0.02168);
  EXPECT_DOUBLE_EQ(vehicle.inertia.z(), 0.04);
}

TEST_F(VehicleParamsTest, RejectsNonPositiveMass)
{
  EXPECT_THROW(
    load(replace(x500_parameters(), rclcpp::Parameter("vehicle.mass", 0.0))),
    std::invalid_argument);
}

TEST_F(VehicleParamsTest, RejectsWrongInertiaSize)
{
  EXPECT_THROW(
    load(replace(
      x500_parameters(), rclcpp::Parameter("vehicle.inertia", std::vector<double>{0.1, 0.1}))),
    std::invalid_argument);
}

TEST_F(VehicleParamsTest, MissingParameterThrows)
{
  EXPECT_THROW(load(remove(x500_parameters(), "vehicle.arm_length")), std::invalid_argument);
}

TEST_F(VehicleParamsTest, MotorTimeConstantMayBeZero)
{
  const auto vehicle =
    load(replace(x500_parameters(), rclcpp::Parameter("vehicle.motor_time_constant", 0.0)));
  EXPECT_DOUBLE_EQ(vehicle.motor_time_constant, 0.0);
}
