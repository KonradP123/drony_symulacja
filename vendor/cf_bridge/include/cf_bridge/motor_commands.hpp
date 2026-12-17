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

#ifndef CF_BRIDGE__MOTOR_COMMANDS_HPP_
#define CF_BRIDGE__MOTOR_COMMANDS_HPP_

#include <Eigen/Dense>
#include <array>
#include <optional>

#include "uav_utils/vehicle_params.hpp"

namespace epas::crazyflie
{

/// Normalised thrusts of motors M1 (front-right), M2 (rear-right), M3 (rear-left), M4 (front-left),
/// as the motor thrust firmware takes them (fractions of its THRUST_MAX).
using MotorCommand = std::array<float, 4>;

/// Motor command from the stack's normalised rotor thrusts (uav_interfaces/MotorThrusts order:
/// 1 front-right, 2 rear-left, 3 front-left, 4 rear-right), clamped to [0, 1].
/// The vehicle YAML sets the stack's maximum rotor thrust to the firmware's THRUST_MAX, so the
/// values are not rescaled. std::nullopt if any value is not finite.
std::optional<MotorCommand> motor_command_from_thrusts(const Eigen::Vector4d & normalised_thrusts);

/// Motor command from a wrench [collective thrust [N]; body torque (FLU) [N*m]]
/// (uav_interfaces/ThrustAndTorque), allocated with uav_utils' rotor allocation.
std::optional<MotorCommand> motor_command_from_wrench(
  const VehicleParams & vehicle, const Eigen::Vector4d & wrench);

}  // namespace epas::crazyflie

#endif  // CF_BRIDGE__MOTOR_COMMANDS_HPP_
