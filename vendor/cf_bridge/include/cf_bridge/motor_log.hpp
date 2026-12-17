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

#ifndef CF_BRIDGE__MOTOR_LOG_HPP_
#define CF_BRIDGE__MOTOR_LOG_HPP_

#include <Eigen/Dense>
#include <array>
#include <optional>

namespace epas::crazyflie
{

/// The firmware's motor model: per-motor thrust of the integer motor values (65535 = THRUST_MAX)
/// and, with battery compensation (CONFIG_ENABLE_THRUST_BAT_COMPENSATED), the voltage-to-thrust
/// curve that turns them into motor PWM (src/platform/interface/platform_defaults_cf2.h).
struct MotorModel
{
  double thrust_max;         ///< [N] per motor at 65535 (THRUST_MAX)
  double thrust_min;         ///< [N] a motor stops below it (THRUST_MIN; CrazySim: PWM 7000)
  bool battery_compensated;  ///< false: the PWM is the integer thrust, linear in N (SITL)
  /// Thrust [N] = c0 + c1 v + c2 v^2 + c3 v^3 of the motor voltage v = V_battery PWM / 65535
  /// (VMOTOR2THRUST0 ... 3)
  std::array<double, 4> voltage_to_thrust;
};

/// Firmware motor values M1 (front-right), M2 (rear-right), M3 (rear-left), M4 (front-left) in
/// the stack's rotor order (1 front-right, 2 rear-left, 3 front-left, 4 rear-right).
Eigen::Vector4d stack_rotor_order(const std::array<double, 4> & motors);

/// Option A: the rotor thrusts [N] (stack order) the onboard Mellinger controller requests, from
/// its log ctrlMel.cmd_thrust, cmd_roll, cmd_pitch, cmd_yaw (legacy control mode) through the
/// firmware's legacy power distribution. A thrust below thrust_min is 0 (the motor is stopped). Clipped to [0, thrust_max]: the firmware caps the PWM after battery
/// compensation, so when a motor saturates only applied_rotor_thrusts() is exact.
Eigen::Vector4d requested_rotor_thrusts(
  double cmd_thrust, double cmd_roll, double cmd_pitch, double cmd_yaw, const MotorModel & model);

/// Option B: the rotor thrusts [N] (stack order) of the applied motor PWM (log motor.m1 ... m4,
/// firmware order) at the supply voltage the firmware compensated with (SupplyVoltageFilter).
Eigen::Vector4d applied_rotor_thrusts(
  const std::array<double, 4> & pwm, double supply_voltage, const MotorModel & model);

/// The firmware's low-pass of the battery voltage used by battery compensation (stabilizer.c:
/// v += 0.01 (vbat - v) every stabilizer tick, 1 kHz), fed with the logged pm.vbat. It starts at
/// the first sample: the firmware's filter has long converged when the logging starts.
class SupplyVoltageFilter
{
public:
  /// The filtered voltage after `elapsed` seconds [s] of the battery voltage `vbat` [V].
  double update(double vbat, double elapsed);
  /// The filtered voltage [V]; NaN before the first update
  double voltage() const;

private:
  static constexpr double kGainPerTick = 0.01;
  static constexpr double kTickRate = 1000.0;  // [Hz]
  std::optional<double> voltage_;
};

}  // namespace epas::crazyflie

#endif  // CF_BRIDGE__MOTOR_LOG_HPP_
