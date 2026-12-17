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

#include "cf_bridge/rate_commands.hpp"

using epas::crazyflie::rate_command_from_thrust_and_rates;
using epas::crazyflie::RateSettings;

namespace
{
constexpr double kMass = 0.034;
constexpr double kGravity = 9.81;
}  // namespace

TEST(RateCommands, HoverThrustIsTheShareOfEveryMotorInCommandUnits)
{
  RateSettings settings;
  settings.thrust_max = 0.12;
  const double weight = kMass * kGravity;
  const auto command =
    rate_command_from_thrust_and_rates(weight, Eigen::Vector3d::Zero(), kMass, kGravity, settings);
  ASSERT_TRUE(command);
  EXPECT_NEAR(command->thrust, std::round(weight / 4.0 / 0.12 * 65535.0), 0.5);
  EXPECT_FLOAT_EQ(command->roll_rate, 0.0f);
}

TEST(RateCommands, RatesInDegreesWithThePitchSignOfTheFirmware)
{
  const auto command = rate_command_from_thrust_and_rates(
    0.3, Eigen::Vector3d(M_PI, M_PI / 2.0, -M_PI / 4.0), kMass, kGravity, RateSettings{});
  ASSERT_TRUE(command);
  EXPECT_NEAR(command->roll_rate, 180.0f, 1e-3);
  EXPECT_NEAR(command->pitch_rate, -90.0f, 1e-3);  // the rate PID tracks it against -gyro.y
  EXPECT_NEAR(command->yaw_rate, -45.0f, 1e-3);
  const auto values = command->to_array();
  EXPECT_FLOAT_EQ(values[1], command->pitch_rate);
  EXPECT_FLOAT_EQ(values[3], command->thrust);
}

TEST(RateCommands, ThrustIsKeptAboveTheMinimumAndBelowTheMaximum)
{
  RateSettings settings;
  settings.min_thrust_to_weight = 0.2;
  const auto low =
    rate_command_from_thrust_and_rates(-1.0, Eigen::Vector3d::Zero(), kMass, kGravity, settings);
  ASSERT_TRUE(low);
  EXPECT_NEAR(low->thrust, std::round(0.2 * kMass * kGravity / 4.0 / 0.12 * 65535.0), 0.5);
  const auto high =
    rate_command_from_thrust_and_rates(10.0, Eigen::Vector3d::Zero(), kMass, kGravity, settings);
  ASSERT_TRUE(high);
  EXPECT_FLOAT_EQ(high->thrust, 65535.0f);
}

TEST(RateCommands, NonFiniteCommandsAreRejected)
{
  EXPECT_FALSE(rate_command_from_thrust_and_rates(
    NAN, Eigen::Vector3d::Zero(), kMass, kGravity, RateSettings{}));
  EXPECT_FALSE(rate_command_from_thrust_and_rates(
    0.3, Eigen::Vector3d(0.0, INFINITY, 0.0), kMass, kGravity, RateSettings{}));
}
