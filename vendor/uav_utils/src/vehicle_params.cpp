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

#include "uav_utils/vehicle_params.hpp"

#include <stdexcept>
#include <string>
#include <vector>

namespace epas
{

namespace
{

constexpr char kHint[] = " (load a vehicle YAML from uav_bringup/config/vehicles)";

rclcpp::Parameter get_required(
  rclcpp::Node & node, const std::string & name, rclcpp::ParameterType type)
{
  node.declare_parameter(name, type);
  rclcpp::Parameter parameter;
  if (
    !node.get_parameter(name, parameter) ||
    parameter.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET)
  {
    throw std::invalid_argument("Parameter '" + name + "' is not set" + kHint);
  }
  return parameter;
}

double get_double(rclcpp::Node & node, const std::string & name)
{
  return get_required(node, name, rclcpp::ParameterType::PARAMETER_DOUBLE).as_double();
}

double get_positive(rclcpp::Node & node, const std::string & name)
{
  const double value = get_double(node, name);
  if (value <= 0.0) {
    throw std::invalid_argument(
      "Parameter '" + name + "' must be positive, got " + std::to_string(value));
  }
  return value;
}

double get_non_negative(rclcpp::Node & node, const std::string & name)
{
  const double value = get_double(node, name);
  if (value < 0.0) {
    throw std::invalid_argument(
      "Parameter '" + name + "' must be non-negative, got " + std::to_string(value));
  }
  return value;
}

}  // namespace

double VehicleParams::max_rotor_thrust() const
{
  return thrust_coefficient * max_rotor_speed * max_rotor_speed;
}

double VehicleParams::max_thrust() const { return 4.0 * max_rotor_thrust(); }

Eigen::Vector3d VehicleParams::max_torque() const
{
  const double two_rotors = 2.0 * max_rotor_thrust();
  return {arm_length * two_rotors, arm_length * two_rotors, torque_coefficient * two_rotors};
}

VehicleParams declare_vehicle_params(rclcpp::Node & node)
{
  VehicleParams vehicle;
  vehicle.mass = get_positive(node, "vehicle.mass");
  vehicle.gravity = get_positive(node, "vehicle.gravity");

  const std::string inertia_name = "vehicle.inertia";
  const auto inertia =
    get_required(node, inertia_name, rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)
      .as_double_array();
  if (inertia.size() != 3 || inertia[0] <= 0.0 || inertia[1] <= 0.0 || inertia[2] <= 0.0) {
    throw std::invalid_argument(
      "Parameter '" + inertia_name + "' must hold three positive values [Ixx, Iyy, Izz]");
  }
  vehicle.inertia = Eigen::Vector3d(inertia[0], inertia[1], inertia[2]);

  vehicle.arm_length = get_positive(node, "vehicle.arm_length");
  vehicle.thrust_coefficient = get_positive(node, "vehicle.thrust_coefficient");
  vehicle.torque_coefficient = get_positive(node, "vehicle.torque_coefficient");
  vehicle.max_rotor_speed = get_positive(node, "vehicle.max_rotor_speed");
  vehicle.motor_time_constant = get_non_negative(node, "vehicle.motor_time_constant");
  return vehicle;
}

}  // namespace epas
