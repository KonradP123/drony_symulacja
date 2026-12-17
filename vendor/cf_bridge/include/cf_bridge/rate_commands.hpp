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
#ifndef CF_BRIDGE__RATE_COMMANDS_HPP_
#define CF_BRIDGE__RATE_COMMANDS_HPP_

#include <Eigen/Dense>
#include <array>
#include <optional>

namespace epas::crazyflie
{

/// Setpoint of the stock PID controller in rate mode (stabilizer.controller 1), sent by the
/// crazyflie server as a generic commander "manual" packet (type 11) with rate = true, in the
/// firmware's units and signs.
struct RateCommand
{
  float roll_rate;   ///< [deg/s] = +w_x (FLU)
  float pitch_rate;  ///< [deg/s] = -w_y: the firmware's rate PID tracks it against -gyro.y
  float yaw_rate;    ///< [deg/s] = +w_z; the PID integrates it into its yaw setpoint
  float thrust;      ///< base thrust of every motor, 0 ... 65535 (the packet's uint16)

  /// [roll_rate, pitch_rate, yaw_rate, thrust], the layout of `<cf_name>/cmd_thrust_rates`.
  std::array<float, 4> to_array() const;
};

struct RateSettings
{
  /// Thrust of one motor at 65535 [N]: the firmware's THRUST_MAX with battery compensation
  /// (motor_log.thrust_max), linear in the command word.
  double thrust_max = 0.12;
  /// The collective thrust is kept at least this fraction of the weight [-] (zero thrust resets the
  /// onboard PID).
  double min_thrust_to_weight = 0.1;
};

/// The firmware setpoint of a collective thrust [N] and body (FLU) rates [rad/s] for a vehicle of
/// `mass` [kg] under `gravity`; std::nullopt if not finite.
std::optional<RateCommand> rate_command_from_thrust_and_rates(
  double collective_thrust, const Eigen::Vector3d & body_rates, double mass, double gravity,
  const RateSettings & settings);

}  // namespace epas::crazyflie

#endif  // CF_BRIDGE__RATE_COMMANDS_HPP_
