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

#ifndef UAV_UTILS__TRAJECTORY_UTILS_HPP_
#define UAV_UTILS__TRAJECTORY_UTILS_HPP_

#include <eigen3/Eigen/Dense>
#include <vector>

namespace epas
{
namespace trajectory_utils
{

/**
 * @brief Structure representing flat output of the UAV model with higher-order derivatives
 * 
 * Fields:
 * - timestamp: time stamp of the flat output (in seconds)
 * - position: 3D position (x, y, z)
 * - velocity: 3D velocity (vx, vy, vz)
 * - acceleration: 3D acceleration (ax, ay, az)
 * - jerk: 3D jerk (jx, jy, jz)
 * - snap: 3D snap (sx, sy, sz)
 * - yaw: yaw angle
 * - yaw_rate: yaw rate
 * - yaw_acceleration: yaw acceleration
 * 
 */
struct FlatOutput
{
  double timestamp;
  Eigen::Vector3d position;
  Eigen::Vector3d velocity;
  Eigen::Vector3d acceleration;
  Eigen::Vector3d jerk;
  Eigen::Vector3d snap;
  double yaw;
  double yaw_rate;
  double yaw_acceleration;
  double yaw_jerk;
  double yaw_snap;
};

/**
 * @brief Structure representing a trajectory point
 * 
 * Fields:
 * - time_from_start: time from the start of the trajectory (in seconds)
 * - position: 3D position (x, y, z)
 * - orientation: orientation as a quaternion (w, x, y, z)
 * - linear_velocity: 3D linear velocity (vx, vy, vz)
 * - angular_velocity: 3D angular velocity (wx, wy, wz)
 * - collective_thrust: collective thrust value
 * - torque: 3D torque (tx, ty, tz)
 * 
 */
struct TrajectoryPoint
{
  double time_from_start;
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
  Eigen::Vector3d linear_velocity;
  Eigen::Vector3d angular_velocity;
  double collective_thrust;
  Eigen::Vector3d torque;
};

namespace detail
{

/// Trajectory point for the body frame `R` (its z axis must be the thrust direction of `flat`) and
/// the body z rate `r` with its derivative `r_dot`; x / y rates and accelerations follow from the
/// jerk and snap (Mellinger and Kumar, 2011), all body-frame quantities exact.
inline TrajectoryPoint point_in_frame(
  const FlatOutput & flat, double mass, const Eigen::Vector3d & thrust_acceleration,
  const Eigen::Matrix3d & R, double r, double r_dot, const Eigen::Matrix3d & inertia)
{
  const Eigen::Vector3d x_b = R.col(0);
  const Eigen::Vector3d y_b = R.col(1);
  const Eigen::Vector3d z_b = R.col(2);
  const double thrust = mass * thrust_acceleration.norm();

  TrajectoryPoint point;
  point.time_from_start = flat.timestamp;
  point.position = flat.position;
  point.linear_velocity = flat.velocity;
  point.orientation = Eigen::Quaterniond(R).normalized();
  point.collective_thrust = thrust;

  // z_b' = w x z_b = q x_b - p y_b (world frame)
  const Eigen::Vector3d h_omega = mass * (flat.jerk - z_b.dot(flat.jerk) * z_b) / thrust;
  const Eigen::Vector3d omega(-y_b.dot(h_omega), x_b.dot(h_omega), r);
  const Eigen::Vector3d omega_world = R * omega;

  // z_b'' = q' x_b - p' y_b + w x (w x z_b), with z_b'' from the snap
  const double thrust_rate = mass * z_b.dot(flat.jerk);
  Eigen::Vector3d h_alpha =
    (mass * flat.snap - 2.0 * thrust_rate * h_omega) / thrust - omega_world.cross(h_omega);
  h_alpha -= z_b.dot(h_alpha) * z_b;
  const Eigen::Vector3d alpha(-y_b.dot(h_alpha), x_b.dot(h_alpha), r_dot);

  point.angular_velocity = omega;
  point.torque = inertia * alpha + omega.cross(inertia * omega);
  return point;
}

}  // namespace detail

/**
 * @brief Full state and wrench of a flat output whose body x axis follows the yaw.
 *
 * The body y axis is z_b x x_c with x_c = (cos yaw, sin yaw, 0). The body z rate and its
 * derivative are the exact ones of this attitude, so a constant yaw generally needs a non-zero
 * body z rate on tilted flight (it grows without bound as x_c approaches z_b).
 */
inline TrajectoryPoint trajectory_from_flat_output(
  const FlatOutput & flat_output, double mass, double gravity, Eigen::Matrix3d inertia)
{
  const Eigen::Vector3d thrust_acceleration =
    flat_output.acceleration + Eigen::Vector3d(0, 0, gravity);
  const Eigen::Vector3d z_b = thrust_acceleration.normalized();
  const Eigen::Vector3d x_c(cos(flat_output.yaw), sin(flat_output.yaw), 0.0);
  const Eigen::Vector3d y_c(-sin(flat_output.yaw), cos(flat_output.yaw), 0.0);
  const Eigen::Vector3d y_b = z_b.cross(x_c).normalized();
  const Eigen::Vector3d x_b = y_b.cross(z_b).normalized();
  Eigen::Matrix3d R;
  R.col(0) = x_b;
  R.col(1) = y_b;
  R.col(2) = z_b;

  // x_c . y_b = 0 at all times; its derivatives give the body z rate r and r'
  const double thrust = mass * thrust_acceleration.norm();
  const Eigen::Vector3d h_omega =
    mass * (flat_output.jerk - z_b.dot(flat_output.jerk) * z_b) / thrust;
  const double p = -y_b.dot(h_omega);
  const double q = x_b.dot(h_omega);
  const double psi_dot = flat_output.yaw_rate;
  const double xc_xb = x_c.dot(x_b);
  const double r = (p * x_c.dot(z_b) + psi_dot * y_c.dot(y_b)) / xc_xb;

  // p' from the point with r' = 0 (p' and q' do not depend on r')
  const TrajectoryPoint without_r_dot =
    detail::point_in_frame(flat_output, mass, thrust_acceleration, R, r, 0.0, inertia);
  const Eigen::Vector3d alpha = inertia.inverse() *
    (without_r_dot.torque -
     without_r_dot.angular_velocity.cross(inertia * without_r_dot.angular_velocity));
  const double p_dot = alpha.x();
  const double r_dot =
    (2.0 * psi_dot * (p * y_c.dot(z_b) - r * y_c.dot(x_b)) + p_dot * x_c.dot(z_b) + p * q * xc_xb +
     r * q * x_c.dot(z_b) + flat_output.yaw_acceleration * y_c.dot(y_b)) /
    xc_xb;
  return detail::point_in_frame(flat_output, mass, thrust_acceleration, R, r, r_dot, inertia);
}

/**
 * @brief Full states of a sampled flat-output trajectory without body z rotation.
 *
 * The heading starts at the yaw of the first point and is carried along by the smallest rotation
 * between consecutive thrust directions, so the body z rate is zero (the attitude of RPG's
 * reference trajectories without yawing); the flat-output yaw of later points is ignored.
 */
template <typename FlatOutputs>
std::vector<TrajectoryPoint> trajectory_without_yaw_rate(
  const FlatOutputs & flat_outputs, double mass, double gravity, const Eigen::Matrix3d & inertia)
{
  std::vector<TrajectoryPoint> points;
  points.reserve(flat_outputs.size());
  Eigen::Matrix3d R;
  for (const FlatOutput & flat : flat_outputs) {
    const Eigen::Vector3d thrust_acceleration = flat.acceleration + Eigen::Vector3d(0, 0, gravity);
    if (points.empty()) {
      R = trajectory_from_flat_output(flat, mass, gravity, inertia).orientation.toRotationMatrix();
    } else {
      const Eigen::Vector3d z_b = thrust_acceleration.normalized();
      R = Eigen::Quaterniond::FromTwoVectors(R.col(2), z_b).toRotationMatrix() * R;
      R.col(2) = z_b;  // exact thrust direction; re-orthonormalise x and y
      R.col(1) = z_b.cross(R.col(0)).normalized();
      R.col(0) = R.col(1).cross(z_b);
    }
    points.push_back(detail::point_in_frame(flat, mass, thrust_acceleration, R, 0.0, 0.0, inertia));
    // The heading turns without bound: keep the quaternion sign continuous along the trajectory
    if (
      points.size() > 1 && points.back().orientation.dot(points[points.size() - 2].orientation) < 0)
    {
      points.back().orientation.coeffs() *= -1.0;
    }
  }
  return points;
}

}  // namespace trajectory_utils
}  // namespace epas

#endif  // UAV_UTILS__TRAJECTORY_UTILS_HPP_