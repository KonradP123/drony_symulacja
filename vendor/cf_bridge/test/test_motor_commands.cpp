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

#include <cmath>
#include <limits>

#include "cf_bridge/motor_commands.hpp"

namespace
{

using epas::crazyflie::motor_command_from_thrusts;
using epas::crazyflie::motor_command_from_wrench;

constexpr double kThrustMax = 0.12;  // [N] per motor, firmware THRUST_MAX (legacy propellers)

epas::VehicleParams crazyflie()
{
  epas::VehicleParams vehicle;
  vehicle.mass = 0.031;
  vehicle.gravity = 9.81;
  vehicle.inertia = Eigen::Vector3d(1.66e-5, 1.66e-5, 2.93e-5);
  vehicle.arm_length = 0.0325;
  vehicle.thrust_coefficient = 3.0e-8;
  vehicle.torque_coefficient = 0.00735;
  vehicle.max_rotor_speed = 2000.0;
  vehicle.motor_time_constant = 0.03;
  return vehicle;
}

// Motor command of a hover wrench plus a small torque about one body axis
epas::crazyflie::MotorCommand with_torque(const Eigen::Vector3d & torque)
{
  const epas::VehicleParams vehicle = crazyflie();
  Eigen::Vector4d wrench;
  wrench << vehicle.mass * vehicle.gravity, torque;
  return motor_command_from_wrench(vehicle, wrench).value();
}

}  // namespace

TEST(MotorCommandsTest, ReordersToCrazyflie)
{
  const auto command = motor_command_from_thrusts(Eigen::Vector4d(0.1, 0.2, 0.3, 0.4));
  ASSERT_TRUE(command.has_value());
  // M1 front-right, M2 rear-right, M3 rear-left, M4 front-left
  EXPECT_FLOAT_EQ((*command)[0], 0.1f);
  EXPECT_FLOAT_EQ((*command)[1], 0.4f);
  EXPECT_FLOAT_EQ((*command)[2], 0.2f);
  EXPECT_FLOAT_EQ((*command)[3], 0.3f);
}

TEST(MotorCommandsTest, ClampsToUnitRange)
{
  const auto command = motor_command_from_thrusts(Eigen::Vector4d(-0.2, 1.3, 0.5, 0.5));
  ASSERT_TRUE(command.has_value());
  EXPECT_FLOAT_EQ((*command)[0], 0.0f);
  EXPECT_FLOAT_EQ((*command)[1], 0.5f);
  EXPECT_FLOAT_EQ((*command)[2], 1.0f);
  EXPECT_FLOAT_EQ((*command)[3], 0.5f);
}

TEST(MotorCommandsTest, NanIsRejected)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(motor_command_from_thrusts(Eigen::Vector4d(0.5, nan, 0.5, 0.5)).has_value());
  EXPECT_FALSE(motor_command_from_wrench(crazyflie(), Eigen::Vector4d(nan, 0, 0, 0)).has_value());
}

TEST(MotorCommandsTest, HoverWrenchGivesEqualThrusts)
{
  const epas::VehicleParams vehicle = crazyflie();
  const auto command = with_torque(Eigen::Vector3d::Zero());
  const float expected = vehicle.mass * vehicle.gravity / 4.0 / kThrustMax;
  for (const float value : command) {
    EXPECT_NEAR(value, expected, 1e-5f);
  }
}

// Signs of the firmware's force-torque mixer (power_distribution_quadrotor.c)
TEST(MotorCommandsTest, PositiveRollTorqueSpinsUpM3M4)
{
  const auto command = with_torque(Eigen::Vector3d(1e-4, 0.0, 0.0));
  EXPECT_GT(command[2], command[0]);
  EXPECT_GT(command[3], command[1]);
}

TEST(MotorCommandsTest, PositivePitchTorqueSpinsUpM2M3)
{
  const auto command = with_torque(Eigen::Vector3d(0.0, 1e-4, 0.0));
  EXPECT_GT(command[1], command[0]);
  EXPECT_GT(command[2], command[3]);
}

TEST(MotorCommandsTest, PositiveYawTorqueSpinsUpM2M4)
{
  const auto command = with_torque(Eigen::Vector3d(0.0, 0.0, 1e-5));
  EXPECT_GT(command[1], command[0]);
  EXPECT_GT(command[3], command[2]);
}
