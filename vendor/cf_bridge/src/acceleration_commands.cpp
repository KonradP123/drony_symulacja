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

#include "cf_bridge/acceleration_commands.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace epas::crazyflie
{

namespace
{

struct AttitudeState
{
  Eigen::Vector4d q;  // (w, x, y, z), body to world
  Eigen::Vector3d w;  // body angular velocity

  AttitudeState operator+(const AttitudeState & other) const { return {q + other.q, w + other.w}; }
  AttitudeState operator*(double scale) const { return {q * scale, w * scale}; }
};

AttitudeState derivative(
  const AttitudeState & state, const Eigen::Vector3d & inertia, const Eigen::Vector3d & torque)
{
  const Eigen::Vector4d & q = state.q;
  const Eigen::Vector3d & w = state.w;
  // q_dot = 1/2 q * (0, w)
  const Eigen::Vector4d q_dot(
    0.5 * (-q(1) * w.x() - q(2) * w.y() - q(3) * w.z()),
    0.5 * (q(0) * w.x() + q(2) * w.z() - q(3) * w.y()),
    0.5 * (q(0) * w.y() - q(1) * w.z() + q(3) * w.x()),
    0.5 * (q(0) * w.z() + q(1) * w.y() - q(2) * w.x()));
  // J w_dot = torque - w x J w
  const Eigen::Vector3d w_dot = (torque - w.cross(inertia.cwiseProduct(w))).cwiseQuotient(inertia);
  return {q_dot, w_dot};
}

}  // namespace

std::array<float, 10> AccelerationCommand::to_array() const
{
  return {static_cast<float>(acceleration.x()),     static_cast<float>(acceleration.y()),
          static_cast<float>(acceleration.z()),     static_cast<float>(orientation.x()),
          static_cast<float>(orientation.y()),      static_cast<float>(orientation.z()),
          static_cast<float>(orientation.w()),      static_cast<float>(angular_velocity.x()),
          static_cast<float>(angular_velocity.y()), static_cast<float>(angular_velocity.z())};
}

std::pair<Eigen::Quaterniond, Eigen::Vector3d> predict_attitude(
  const VehicleParams & vehicle, const Eigen::Quaterniond & orientation,
  const Eigen::Vector3d & angular_velocity, const Eigen::Vector3d & torque, double duration)
{
  const Eigen::Quaterniond q0 = orientation.normalized();
  AttitudeState state{Eigen::Vector4d(q0.w(), q0.x(), q0.y(), q0.z()), angular_velocity};
  const int steps = std::max(1, static_cast<int>(std::ceil(duration / 1e-3)));
  const double h = duration / steps;
  for (int i = 0; i < steps && duration > 0.0; ++i) {
    const auto k1 = derivative(state, vehicle.inertia, torque);
    const auto k2 = derivative(state + k1 * (h / 2.0), vehicle.inertia, torque);
    const auto k3 = derivative(state + k2 * (h / 2.0), vehicle.inertia, torque);
    const auto k4 = derivative(state + k3 * h, vehicle.inertia, torque);
    state = state + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (h / 6.0);
    state.q.normalize();
  }
  return {Eigen::Quaterniond(state.q(0), state.q(1), state.q(2), state.q(3)), state.w};
}

std::optional<AccelerationCommand> acceleration_command_from_wrench(
  const VehicleParams & vehicle, const Eigen::Vector4d & wrench,
  const Eigen::Quaterniond & orientation, const Eigen::Vector3d & angular_velocity,
  const AccelerationSettings & settings)
{
  if (
    !wrench.allFinite() || !orientation.coeffs().allFinite() || !angular_velocity.allFinite() ||
    orientation.norm() < 1e-6)
  {
    return std::nullopt;
  }
  const auto [attitude, rates] =
    predict_attitude(vehicle, orientation, angular_velocity, wrench.tail<3>(), settings.lead_time);
  const double weight = vehicle.mass * vehicle.gravity;
  const double thrust =
    std::clamp(wrench(0), settings.min_thrust_to_weight * weight, vehicle.max_thrust());
  AccelerationCommand command;
  command.acceleration = thrust / vehicle.mass * (attitude * Eigen::Vector3d::UnitZ()) -
    vehicle.gravity * Eigen::Vector3d::UnitZ();
  command.orientation = attitude;
  command.angular_velocity = rates;
  return command;
}

std::optional<AccelerationCommand> acceleration_command_from_setpoint(
  const VehicleParams & vehicle, const Eigen::Vector3d & acceleration,
  const Eigen::Quaterniond & orientation, const Eigen::Vector3d & angular_velocity,
  const AccelerationSettings & settings)
{
  if (
    !acceleration.allFinite() || !orientation.coeffs().allFinite() ||
    !angular_velocity.allFinite() || orientation.norm() < 1e-6)
  {
    return std::nullopt;
  }
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d specific_force = acceleration + vehicle.gravity * up;
  const double magnitude = specific_force.norm();
  const Eigen::Vector3d direction =
    magnitude > 1e-9 ? Eigen::Vector3d(specific_force / magnitude) : up;
  const double clamped = std::clamp(
    magnitude, settings.min_thrust_to_weight * vehicle.gravity,
    vehicle.max_thrust() / vehicle.mass);
  AccelerationCommand command;
  command.acceleration = clamped * direction - vehicle.gravity * up;
  command.orientation = orientation.normalized();
  command.angular_velocity = angular_velocity;
  return command;
}

}  // namespace epas::crazyflie
