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

#include "cf_bridge/acceleration_commands.hpp"

namespace
{

using epas::crazyflie::acceleration_command_from_setpoint;
using epas::crazyflie::acceleration_command_from_wrench;
using epas::crazyflie::AccelerationSettings;
using epas::crazyflie::predict_attitude;

epas::VehicleParams crazyflie()
{
  epas::VehicleParams vehicle{};
  vehicle.mass = 0.031;
  vehicle.gravity = 9.81;
  vehicle.inertia = Eigen::Vector3d(1.66e-5, 1.66e-5, 2.93e-5);
  vehicle.arm_length = 0.0325;
  vehicle.thrust_coefficient = 3.0e-8;
  vehicle.torque_coefficient = 0.00735;
  vehicle.max_rotor_speed = 2000.0;  // 0.12 N per rotor
  return vehicle;
}

const Eigen::Quaterniond kLevel = Eigen::Quaterniond::Identity();
const double kWeight = 0.031 * 9.81;

}  // namespace

TEST(AccelerationCommandsTest, HoverWrenchGivesZeroAcceleration)
{
  const auto command = acceleration_command_from_wrench(
    crazyflie(), Eigen::Vector4d(kWeight, 0, 0, 0), kLevel, Eigen::Vector3d::Zero(), {});
  ASSERT_TRUE(command);
  EXPECT_TRUE(command->acceleration.isZero(1e-12));
  EXPECT_TRUE(command->orientation.isApprox(kLevel));
  EXPECT_TRUE(command->angular_velocity.isZero());
}

TEST(AccelerationCommandsTest, ThrustOfATiltedVehicleAcceleratesAlongItsZAxis)
{
  // Rolled 30 degrees about +x, without torque: the attitude is kept and the thrust T points
  // along the body z axis (0, -sin 30, cos 30)
  const Eigen::Quaterniond rolled(Eigen::AngleAxisd(M_PI / 6.0, Eigen::Vector3d::UnitX()));
  const double thrust = kWeight / std::cos(M_PI / 6.0);
  const auto command = acceleration_command_from_wrench(
    crazyflie(), Eigen::Vector4d(thrust, 0, 0, 0), rolled, Eigen::Vector3d::Zero(), {});
  ASSERT_TRUE(command);
  EXPECT_NEAR(command->acceleration.x(), 0.0, 1e-12);
  EXPECT_NEAR(command->acceleration.y(), -9.81 * std::tan(M_PI / 6.0), 1e-9);
  EXPECT_NEAR(command->acceleration.z(), 0.0, 1e-9);  // the weight is carried
  EXPECT_TRUE(command->orientation.isApprox(rolled));
}

TEST(AccelerationCommandsTest, TorqueRotatesThePredictedAttitude)
{
  // A constant torque from rest: w = tau / J t and the angle tau / J t^2 / 2 after the lead time
  const auto vehicle = crazyflie();
  const double torque = 2e-5, lead = 0.04;
  const auto [attitude, rates] =
    predict_attitude(vehicle, kLevel, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, torque, 0), lead);
  const double alpha = torque / vehicle.inertia.y();
  EXPECT_NEAR(rates.y(), alpha * lead, 1e-9);
  EXPECT_NEAR(Eigen::AngleAxisd(attitude).angle(), 0.5 * alpha * lead * lead, 1e-9);
  EXPECT_GT(Eigen::AngleAxisd(attitude).axis().y(), 0.999);
  // +y pitch tilts the thrust to +x
  AccelerationSettings settings;
  settings.lead_time = lead;
  const auto command = acceleration_command_from_wrench(
    vehicle, Eigen::Vector4d(kWeight, 0, torque, 0), kLevel, Eigen::Vector3d::Zero(), settings);
  ASSERT_TRUE(command);
  EXPECT_GT(command->acceleration.x(), 0.0);
  EXPECT_NEAR(command->acceleration.y(), 0.0, 1e-12);
}

TEST(AccelerationCommandsTest, ZeroLeadTimeKeepsTheMeasuredAttitude)
{
  AccelerationSettings settings;
  settings.lead_time = 0.0;
  const Eigen::Vector3d rates(0.3, -0.2, 0.1);
  const auto command = acceleration_command_from_wrench(
    crazyflie(), Eigen::Vector4d(kWeight, 1e-4, 1e-4, 1e-5), kLevel, rates, settings);
  ASSERT_TRUE(command);
  EXPECT_TRUE(command->orientation.isApprox(kLevel));
  EXPECT_TRUE(command->angular_velocity.isApprox(rates));
}

TEST(AccelerationCommandsTest, GyroscopicTermCouplesTheAxes)
{
  // Spinning about z and rolling: (J_zz - J_yy) w_x w_z acts on y even without torque
  const auto vehicle = crazyflie();
  const auto [attitude, rates] = predict_attitude(
    vehicle, kLevel, Eigen::Vector3d(1.0, 0.0, 2.0), Eigen::Vector3d::Zero(), 0.01);
  const double w_y_dot =
    -(vehicle.inertia.x() - vehicle.inertia.z()) * 1.0 * 2.0 / vehicle.inertia.y();
  EXPECT_NEAR(rates.y(), w_y_dot * 0.01, 0.02 * std::abs(w_y_dot * 0.01));
}

TEST(AccelerationCommandsTest, ThrustIsClampedToTheVehicle)
{
  const auto vehicle = crazyflie();
  // Zero thrust would make m (a + g) vanish onboard: kept at min_thrust_to_weight of the weight
  const auto low = acceleration_command_from_wrench(
    vehicle, Eigen::Vector4d(0.0, 0, 0, 0), kLevel, Eigen::Vector3d::Zero(), {});
  ASSERT_TRUE(low);
  EXPECT_NEAR(low->acceleration.z(), 0.1 * 9.81 - 9.81, 1e-9);
  const auto high = acceleration_command_from_wrench(
    vehicle, Eigen::Vector4d(10.0, 0, 0, 0), kLevel, Eigen::Vector3d::Zero(), {});
  ASSERT_TRUE(high);
  EXPECT_NEAR(high->acceleration.z(), 4 * 0.12 / 0.031 - 9.81, 1e-9);
}

TEST(AccelerationCommandsTest, NonFiniteInputsAreRejected)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(acceleration_command_from_wrench(
    crazyflie(), Eigen::Vector4d(nan, 0, 0, 0), kLevel, Eigen::Vector3d::Zero(), {}));
  EXPECT_FALSE(acceleration_command_from_wrench(
    crazyflie(), Eigen::Vector4d(kWeight, 0, 0, 0), kLevel, Eigen::Vector3d(nan, 0, 0), {}));
}

TEST(AccelerationCommandsTest, ControllerSetpointPassesThrough)
{
  const Eigen::Quaterniond rolled(Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX()));
  const auto command = acceleration_command_from_setpoint(
    crazyflie(), Eigen::Vector3d(0.5, -1.0, 0.3), rolled, Eigen::Vector3d(0.1, 0.2, 0.3), {});
  ASSERT_TRUE(command);
  EXPECT_TRUE(command->acceleration.isApprox(Eigen::Vector3d(0.5, -1.0, 0.3), 1e-12));
  EXPECT_TRUE(command->orientation.isApprox(rolled));
  EXPECT_TRUE(command->angular_velocity.isApprox(Eigen::Vector3d(0.1, 0.2, 0.3)));
}

TEST(AccelerationCommandsTest, ControllerSetpointThrustIsClampedAlongItsDirection)
{
  // m (a + g e_z) is kept within [min_thrust_to_weight m g, max thrust], its direction kept
  const auto vehicle = crazyflie();
  const auto falling = acceleration_command_from_setpoint(
    vehicle, Eigen::Vector3d(0.0, 0.0, -9.81), kLevel, Eigen::Vector3d::Zero(), {});
  ASSERT_TRUE(falling);
  EXPECT_NEAR(falling->acceleration.z(), 0.1 * 9.81 - 9.81, 1e-9);
  const auto sideways = acceleration_command_from_setpoint(
    vehicle, Eigen::Vector3d(100.0, 0.0, 0.0), kLevel, Eigen::Vector3d::Zero(), {});
  ASSERT_TRUE(sideways);
  const Eigen::Vector3d force = sideways->acceleration + 9.81 * Eigen::Vector3d::UnitZ();
  EXPECT_NEAR(force.norm(), 4 * 0.12 / 0.031, 1e-9);
  EXPECT_NEAR(force.z() / force.x(), 9.81 / 100.0, 1e-9);
}

TEST(AccelerationCommandsTest, NonFiniteControllerSetpointsAreRejected)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(acceleration_command_from_setpoint(
    crazyflie(), Eigen::Vector3d(nan, 0, 0), kLevel, Eigen::Vector3d::Zero(), {}));
  EXPECT_FALSE(acceleration_command_from_setpoint(
    crazyflie(), Eigen::Vector3d::Zero(), Eigen::Quaterniond(0, 0, 0, 0), Eigen::Vector3d::Zero(),
    {}));
}

TEST(AccelerationCommandsTest, ArrayLayoutOfTheTopic)
{
  epas::crazyflie::AccelerationCommand command;
  command.acceleration = Eigen::Vector3d(1, 2, 3);
  command.orientation = Eigen::Quaterniond(0.5, 0.5, -0.5, 0.5);  // (w, x, y, z)
  command.angular_velocity = Eigen::Vector3d(7, 8, 9);
  const std::array<float, 10> expected{1, 2, 3, 0.5f, -0.5f, 0.5f, 0.5f, 7, 8, 9};
  EXPECT_EQ(command.to_array(), expected);
}
