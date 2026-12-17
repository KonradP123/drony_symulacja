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

#include "cf_bridge/motor_log.hpp"

namespace
{

using epas::crazyflie::MotorModel;

// Legacy propellers, crazyflie-firmware platform_defaults_cf2.h
const MotorModel kLegacy{
  0.12,
  0.012817578393224994,
  true,
  {-0.014830744918356092, 0.04724465241828281, -0.01847364358025878, 0.005960923942142}};
// CrazySim's SITL: no battery compensation, PWM 65535 = 0.18 N (no dead band, for simple numbers)
const MotorModel kSitl{0.18, 0.0, false, {0.0, 0.0, 0.0, 0.0}};

constexpr double kCount = 0.12 / 65535.0;  // [N] per integer thrust unit, legacy

// The firmware's battery compensation (motors.c motorsCompensateBatteryVoltage): the PWM of the
// integer thrust `count` at `supply` volts, by the closed-form inverse of the cubic
double firmware_pwm(double count, double supply, const MotorModel & model)
{
  const auto & c = model.voltage_to_thrust;
  const double thrust = count / 65535.0 * model.thrust_max;
  if (thrust < model.thrust_min) {
    return 0.0;
  }
  const double p = -c[2] / (3.0 * c[3]);
  const double q = p * p * p + (c[2] * c[1] - 3.0 * c[3] * (c[0] - thrust)) / (6.0 * c[3] * c[3]);
  const double r = c[1] / (3.0 * c[3]);
  const double qrp = std::sqrt(q * q + std::pow(r - p * p, 3));
  const double voltage = std::cbrt(q + qrp) + std::cbrt(q - qrp) + p;
  return 65535.0 * voltage / supply;
}

}  // namespace

TEST(MotorLogTest, FirmwareMotorOrderBecomesStackRotorOrder)
{
  // M1 front-right, M2 rear-right, M3 rear-left, M4 front-left ->
  // 1 front-right, 2 rear-left, 3 front-left, 4 rear-right
  const Eigen::Vector4d rotors = epas::crazyflie::stack_rotor_order({1.0, 2.0, 3.0, 4.0});
  EXPECT_EQ(rotors, Eigen::Vector4d(1.0, 3.0, 4.0, 2.0));
}

TEST(MotorLogTest, RequestedThrustsOfACollectiveCommandAreEqual)
{
  const Eigen::Vector4d thrusts =
    epas::crazyflie::requested_rotor_thrusts(40000.0, 0.0, 0.0, 0.0, kLegacy);
  EXPECT_TRUE(thrusts.isApprox(Eigen::Vector4d::Constant(40000.0 * kCount), 1e-12));
}

TEST(MotorLogTest, RequestedThrustsFollowTheFirmwareLegacyMixing)
{
  // r = (int16) (roll / 2), p = (int16) (pitch / 2), truncated towards zero;
  // M1 = T - r + p + yaw, M2 = T - r - p - yaw, M3 = T + r - p + yaw, M4 = T + r + p - yaw
  const double T = 40000.0;
  const Eigen::Vector4d thrusts =
    epas::crazyflie::requested_rotor_thrusts(T, 1001.0, -301.0, 100.0, kLegacy);
  const double r = 500.0;
  const double p = -150.0;
  const double yaw = 100.0;
  const Eigen::Vector4d motors(T - r + p + yaw, T - r - p - yaw, T + r - p + yaw, T + r + p - yaw);
  const Eigen::Vector4d expected(motors(0), motors(2), motors(3), motors(1));  // stack order
  EXPECT_TRUE(thrusts.isApprox(expected * kCount, 1e-12)) << thrusts.transpose();
}

TEST(MotorLogTest, RequestedThrustsTruncateLikeTheFirmware)
{
  // The motor value is an int32: T = 40000.7 gives 40000
  const Eigen::Vector4d thrusts =
    epas::crazyflie::requested_rotor_thrusts(40000.7, 0.0, 0.0, 0.0, kLegacy);
  EXPECT_DOUBLE_EQ(thrusts(0), 40000.0 * kCount);
}

TEST(MotorLogTest, RequestedThrustsBelowTheMinimumStopTheMotor)
{
  // 0.0128 N is 7000 units: battery compensation sends PWM 0 below it
  const Eigen::Vector4d thrusts =
    epas::crazyflie::requested_rotor_thrusts(6000.0, 0.0, 0.0, 0.0, kLegacy);
  EXPECT_TRUE(thrusts.isZero());
  // Without battery compensation (SITL) small thrusts pass
  const Eigen::Vector4d sitl =
    epas::crazyflie::requested_rotor_thrusts(6000.0, 0.0, 0.0, 0.0, kSitl);
  EXPECT_NEAR(sitl(0), 6000.0 / 65535.0 * 0.18, 1e-12);
}

TEST(MotorLogTest, WithoutBatteryCompensationThrustsBelowTheMinimumAreZeroToo)
{
  // CrazySim's plugin stops a motor below PWM 7000
  MotorModel dead_band = kSitl;
  dead_band.thrust_min = 7000.0 / 65535.0 * 0.18;
  EXPECT_TRUE(epas::crazyflie::requested_rotor_thrusts(6000.0, 0.0, 0.0, 0.0, dead_band).isZero());
  EXPECT_TRUE(
    epas::crazyflie::applied_rotor_thrusts({6000.0, 6000.0, 6000.0, 6000.0}, 4.0, dead_band)
      .isZero());
  EXPECT_NEAR(
    epas::crazyflie::applied_rotor_thrusts({8000.0, 0.0, 0.0, 0.0}, 4.0, dead_band)(0),
    8000.0 / 65535.0 * 0.18, 1e-12);
}

TEST(MotorLogTest, RequestedThrustsAreClippedToTheMotorRange)
{
  // Roll 40000 -> r 20000: M1 / M2 = 50000 - 20000, M3 / M4 = 70000 (above 65535)
  const Eigen::Vector4d thrusts =
    epas::crazyflie::requested_rotor_thrusts(50000.0, 40000.0, 0.0, 0.0, kLegacy);
  EXPECT_NEAR(thrusts(0), 30000.0 * kCount, 1e-12);
  EXPECT_DOUBLE_EQ(thrusts(1), 0.12);
  EXPECT_DOUBLE_EQ(thrusts(2), 0.12);
  // Negative motor values are no thrust
  const Eigen::Vector4d negative =
    epas::crazyflie::requested_rotor_thrusts(10000.0, 40000.0, 0.0, 0.0, kSitl);
  EXPECT_DOUBLE_EQ(negative(0), 0.0);
}

TEST(MotorLogTest, AppliedThrustsInvertTheFirmwareBatteryCompensation)
{
  // The PWM the firmware computes for a requested thrust gives that thrust back at any voltage
  for (const double supply : {4.15, 3.9, 3.6}) {
    for (const double count : {9000.0, 30000.0, 45000.0, 60000.0}) {
      const double pwm = firmware_pwm(count, supply, kLegacy);
      ASSERT_LT(pwm, 65535.0) << count << " at " << supply << " V";
      const Eigen::Vector4d thrusts =
        epas::crazyflie::applied_rotor_thrusts({pwm, pwm, pwm, pwm}, supply, kLegacy);
      EXPECT_NEAR(thrusts(0), count * kCount, 1e-9) << count << " at " << supply << " V";
    }
  }
}

TEST(MotorLogTest, AppliedThrustsUseTheStackRotorOrder)
{
  const double supply = 3.9;
  const std::array<double, 4> pwm{
    firmware_pwm(20000.0, supply, kLegacy), firmware_pwm(30000.0, supply, kLegacy),
    firmware_pwm(40000.0, supply, kLegacy), firmware_pwm(50000.0, supply, kLegacy)};
  const Eigen::Vector4d thrusts = epas::crazyflie::applied_rotor_thrusts(pwm, supply, kLegacy);
  EXPECT_TRUE(thrusts.isApprox(Eigen::Vector4d(20000.0, 40000.0, 50000.0, 30000.0) * kCount, 1e-9))
    << thrusts.transpose();
}

TEST(MotorLogTest, AppliedThrustOfAStoppedMotorIsZero)
{
  const Eigen::Vector4d thrusts =
    epas::crazyflie::applied_rotor_thrusts({0.0, 0.0, 0.0, 0.0}, 4.0, kLegacy);
  EXPECT_TRUE(thrusts.isZero());
}

TEST(MotorLogTest, AppliedThrustsWithoutBatteryCompensationAreLinearInThePwm)
{
  const Eigen::Vector4d thrusts =
    epas::crazyflie::applied_rotor_thrusts({65535.0, 32767.5, 0.0, 13107.0}, 4.0, kSitl);
  EXPECT_TRUE(thrusts.isApprox(Eigen::Vector4d(0.18, 0.0, 0.036, 0.09), 1e-12))
    << thrusts.transpose();
}

TEST(MotorLogTest, SupplyVoltageFilterIsTheFirmwareLowPass)
{
  // The first sample sets it: the firmware's filter has long converged when logging starts
  epas::crazyflie::SupplyVoltageFilter filter;
  EXPECT_DOUBLE_EQ(filter.update(4.0, 0.0), 4.0);
  // 10 ms = 10 stabilizer ticks of v += 0.01 (vbat - v)
  const double expected = 3.7 + (4.0 - 3.7) * std::pow(0.99, 10);
  EXPECT_NEAR(filter.update(3.7, 0.01), expected, 1e-12);
  EXPECT_NEAR(filter.voltage(), expected, 1e-12);
  // Converges to a constant battery voltage
  for (int i = 0; i < 200; ++i) {
    filter.update(3.7, 0.01);
  }
  EXPECT_NEAR(filter.voltage(), 3.7, 1e-6);
}
