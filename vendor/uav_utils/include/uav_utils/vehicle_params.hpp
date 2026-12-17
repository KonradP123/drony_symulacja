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

#ifndef UAV_UTILS__VEHICLE_PARAMS_HPP_
#define UAV_UTILS__VEHICLE_PARAMS_HPP_

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>

namespace epas
{

/// Physical parameters of one airframe, read from the `vehicle.*` node parameters.
///
/// Every node loads the same vehicle YAML (uav_bringup/config/vehicles/<name>.yaml), so the
/// values are defined once per airframe. There are no compiled-in defaults.
struct VehicleParams
{
  double mass;                 // [kg]
  double gravity;              // [m/s^2]
  Eigen::Vector3d inertia;     // diagonal [Ixx, Iyy, Izz] [kg*m^2]
  double arm_length;           // rotor lever about the body x / y axis [m]
  double thrust_coefficient;   // kf: rotor thrust = kf * w^2 [N/(rad/s)^2]
  double torque_coefficient;   // km / kf: rotor drag torque = torque_coefficient * thrust [m]
  double max_rotor_speed;      // [rad/s]
  double motor_time_constant;  // first-order rotor speed lag, 0 = instantaneous [s]

  /// Thrust of a single rotor spinning at max_rotor_speed [N].
  double max_rotor_thrust() const;
  /// Collective thrust with all four rotors at max_rotor_speed [N].
  double max_thrust() const;
  /// Body torque with two rotors at max_rotor_speed and two stopped (X configuration) [N*m].
  Eigen::Vector3d max_torque() const;
};

/// Declare the `vehicle.*` parameters on `node` and read them.
///
/// Throws std::invalid_argument when a parameter is missing, has the wrong size, or is not
/// positive (motor_time_constant may be zero).
VehicleParams declare_vehicle_params(rclcpp::Node & node);

}  // namespace epas

#endif  // UAV_UTILS__VEHICLE_PARAMS_HPP_
