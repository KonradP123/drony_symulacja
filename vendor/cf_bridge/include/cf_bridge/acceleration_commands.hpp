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

#ifndef CF_BRIDGE__ACCELERATION_COMMANDS_HPP_
#define CF_BRIDGE__ACCELERATION_COMMANDS_HPP_

#include <Eigen/Dense>
#include <array>
#include <optional>
#include <utility>

#include "uav_utils/vehicle_params.hpp"

namespace epas::crazyflie
{

/// Setpoint of the Crazyflie's geometric (Mellinger) controller, sent as a full-state setpoint
/// by cf_autonomy's crazyflie server (`<cf_name>/cmd_acceleration`).
struct AccelerationCommand
{
  /// World (ENU, the frame of the onboard estimate) acceleration without gravity [m/s^2]: the
  /// controller's feedforward m (a + g e_z).
  Eigen::Vector3d acceleration;
  /// Attitude body (FLU) to world; the controller takes its yaw.
  Eigen::Quaterniond orientation;
  /// Body (FLU) angular velocity [rad/s], the feedforward of the attitude rate loop.
  Eigen::Vector3d angular_velocity;

  /// [ax, ay, az, qx, qy, qz, qw, wx, wy, wz], the layout of `<cf_name>/cmd_acceleration`.
  std::array<float, 10> to_array() const;
};

/// Settings of the wrench -> acceleration conversion (cf_bridge parameters `acceleration.*`).
struct AccelerationSettings
{
  /// The attitude is predicted this far ahead [s]: the command acts after the radio round trip
  /// (the odometry's age plus the uplink).
  double lead_time = 0.04;
  /// The collective thrust is kept at least this fraction of the weight [-]: the onboard
  /// controller normalises m (a + g e_z), which must not vanish.
  double min_thrust_to_weight = 0.1;
};

/// Body attitude and angular velocity after `duration` [s] of the body torque [N*m] from
/// (`orientation`, `angular_velocity`): the rigid-body (Euler) equations of the vehicle's
/// inertia, integrated with RK4 in steps of at most 1 ms.
std::pair<Eigen::Quaterniond, Eigen::Vector3d> predict_attitude(
  const VehicleParams & vehicle, const Eigen::Quaterniond & orientation,
  const Eigen::Vector3d & angular_velocity, const Eigen::Vector3d & torque, double duration);

/// The geometric controller's setpoint of a wrench [collective thrust [N]; body torque (FLU)
/// [N*m]] (uav_interfaces/ThrustAndTorque) for the vehicle at (`orientation`,
/// `angular_velocity`): the attitude and rates the torque gives after `settings.lead_time`, and
/// the acceleration T / m R e_z - g e_z of the thrust (clamped to [min_thrust_to_weight m g,
/// VehicleParams::max_thrust()]) along that attitude. std::nullopt if an input is not finite.
std::optional<AccelerationCommand> acceleration_command_from_wrench(
  const VehicleParams & vehicle, const Eigen::Vector4d & wrench,
  const Eigen::Quaterniond & orientation, const Eigen::Vector3d & angular_velocity,
  const AccelerationSettings & settings);

/// The geometric controller's setpoint of a controller's own acceleration setpoint
/// (uav_interfaces/AccelerationSetpoint): passed through, except that the force m (a + g e_z)
/// keeps its direction with its magnitude clamped to [min_thrust_to_weight m g,
/// VehicleParams::max_thrust()]. std::nullopt if an input is not finite or the quaternion is zero.
std::optional<AccelerationCommand> acceleration_command_from_setpoint(
  const VehicleParams & vehicle, const Eigen::Vector3d & acceleration,
  const Eigen::Quaterniond & orientation, const Eigen::Vector3d & angular_velocity,
  const AccelerationSettings & settings);

}  // namespace epas::crazyflie

#endif  // CF_BRIDGE__ACCELERATION_COMMANDS_HPP_
