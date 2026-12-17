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

#include "uav_utils/rotor_allocation.hpp"

namespace
{

epas::VehicleParams gp_quad()
{
  epas::VehicleParams vehicle{};
  vehicle.mass = 1.0;
  vehicle.gravity = 9.81;
  vehicle.inertia = Eigen::Vector3d(0.03, 0.03, 0.06);
  vehicle.arm_length = 0.1645;
  vehicle.thrust_coefficient = 2.0e-05;
  vehicle.torque_coefficient = 0.013;
  vehicle.max_rotor_speed = 1000.0;
  return vehicle;
}

}  // namespace

TEST(RotorAllocationTest, HoverSplitsEvenly)
{
  const Eigen::Vector4d thrusts =
    epas::rotor_thrusts_from_wrench(gp_quad(), Eigen::Vector4d(9.81, 0.0, 0.0, 0.0));
  EXPECT_TRUE(thrusts.isApprox(Eigen::Vector4d::Constant(9.81 / 4.0)));
}

TEST(RotorAllocationTest, RoundTrips)
{
  const auto vehicle = gp_quad();
  const Eigen::Vector4d wrench(12.0, 0.3, -0.2, 0.05);
  EXPECT_TRUE(
    epas::wrench_from_rotor_thrusts(vehicle, epas::rotor_thrusts_from_wrench(vehicle, wrench))
      .isApprox(wrench));
}

TEST(RotorAllocationTest, MatchesMotorControlAllocation)
{
  // Allocation matrix of the motor_control MPC node (wrench -> rotor thrusts)
  const auto vehicle = gp_quad();
  const double inv_l = 1.0 / vehicle.arm_length;
  const double inv_c = 1.0 / vehicle.torque_coefficient;
  Eigen::Matrix4d motor_control;
  motor_control << 1.0, -inv_l, -inv_l, -inv_c,  //
    1.0, inv_l, inv_l, -inv_c,                   //
    1.0, inv_l, -inv_l, inv_c,                   //
    1.0, -inv_l, inv_l, inv_c;
  motor_control /= 4.0;
  const Eigen::Vector4d wrench(12.0, 0.3, -0.2, 0.05);
  EXPECT_TRUE(
    epas::rotor_thrusts_from_wrench(vehicle, wrench).isApprox(motor_control * wrench, 1e-12));
}

TEST(RotorAllocationTest, LeftRotorsRollRight)
{
  // Positive roll torque (FLU, about +x) comes from the left rotors 2 and 3
  const Eigen::Vector4d wrench =
    epas::wrench_from_rotor_thrusts(gp_quad(), Eigen::Vector4d(0.0, 1.0, 1.0, 0.0));
  EXPECT_GT(wrench(1), 0.0);
  EXPECT_NEAR(wrench(2), 0.0, 1e-12);
}
