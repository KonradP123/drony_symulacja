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

#include "cf_bridge/motor_log.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace epas::crazyflie
{

namespace
{

constexpr double kMotorRange = 65535.0;  // UINT16_MAX: the integer thrust and the PWM

}  // namespace

Eigen::Vector4d stack_rotor_order(const std::array<double, 4> & motors)
{
  // Stack rotor 1 = M1 (front-right), 2 = M3 (rear-left), 3 = M4 (front-left), 4 = M2 (rear-right)
  return Eigen::Vector4d(motors[0], motors[2], motors[3], motors[1]);
}

Eigen::Vector4d requested_rotor_thrusts(
  double cmd_thrust, double cmd_roll, double cmd_pitch, double cmd_yaw, const MotorModel & model)
{
  // power_distribution_quadrotor.c, powerDistributionLegacy(): int16 r = roll / 2,
  // p = pitch / 2; the motor values are int32 (truncated towards zero)
  const auto r = static_cast<std::int16_t>(cmd_roll / 2.0);
  const auto p = static_cast<std::int16_t>(cmd_pitch / 2.0);
  const auto yaw = static_cast<std::int16_t>(cmd_yaw);
  const std::array<double, 4> motors{
    static_cast<double>(static_cast<std::int32_t>(cmd_thrust - r + p + yaw)),
    static_cast<double>(static_cast<std::int32_t>(cmd_thrust - r - p - yaw)),
    static_cast<double>(static_cast<std::int32_t>(cmd_thrust + r - p + yaw)),
    static_cast<double>(static_cast<std::int32_t>(cmd_thrust + r + p - yaw))};
  Eigen::Vector4d thrusts = stack_rotor_order(motors) / kMotorRange * model.thrust_max;
  for (double & thrust : thrusts) {
    // motorsCompensateBatteryVoltage() stops a motor below THRUST_MIN (CrazySim: its plugin)
    if (thrust < model.thrust_min) {
      thrust = 0.0;
    }
    thrust = std::clamp(thrust, 0.0, model.thrust_max);
  }
  return thrusts;
}

Eigen::Vector4d applied_rotor_thrusts(
  const std::array<double, 4> & pwm, double supply_voltage, const MotorModel & model)
{
  const auto & c = model.voltage_to_thrust;
  std::array<double, 4> motors{};
  for (std::size_t i = 0; i < pwm.size(); ++i) {
    const double ratio = std::clamp(pwm[i], 0.0, kMotorRange) / kMotorRange;
    if (!model.battery_compensated) {
      const double thrust = ratio * model.thrust_max;
      motors[i] = thrust < model.thrust_min ? 0.0 : thrust;
    } else if (ratio > 0.0) {
      // The thrust curve of the motor voltage (platform_defaults_cf2.h)
      const double v = supply_voltage * ratio;
      motors[i] = std::max(0.0, c[0] + v * (c[1] + v * (c[2] + v * c[3])));
    }
  }
  return stack_rotor_order(motors);
}

double SupplyVoltageFilter::update(double vbat, double elapsed)
{
  if (!voltage_) {
    voltage_ = vbat;
    return vbat;
  }
  // n ticks of v += b (vbat - v) with a constant vbat: v = vbat + (v - vbat) (1 - b)^n
  const double ticks = std::max(0.0, elapsed) * kTickRate;
  voltage_ = vbat + (*voltage_ - vbat) * std::pow(1.0 - kGainPerTick, ticks);
  return *voltage_;
}

double SupplyVoltageFilter::voltage() const
{
  return voltage_.value_or(std::numeric_limits<double>::quiet_NaN());
}

}  // namespace epas::crazyflie
