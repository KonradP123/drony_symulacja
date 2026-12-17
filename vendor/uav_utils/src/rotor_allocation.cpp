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

#include "uav_utils/rotor_allocation.hpp"

namespace epas
{

Eigen::Matrix4d rotor_thrusts_to_wrench_matrix(const VehicleParams & vehicle)
{
  const double l = vehicle.arm_length;
  const double c = vehicle.torque_coefficient;  // rotor drag torque / thrust [m]
  Eigen::Matrix4d matrix;
  matrix << 1.0, 1.0, 1.0, 1.0,  // collective thrust
    -l, l, l, -l,                // roll: left rotors (2, 3) give +x torque
    -l, l, -l, l,                // pitch: rear rotors (2, 4) give +y torque
    -c, -c, c, c;                // yaw: counter-clockwise rotors (1, 2) give -z torque
  return matrix;
}

Eigen::Vector4d wrench_from_rotor_thrusts(
  const VehicleParams & vehicle, const Eigen::Vector4d & rotor_thrusts)
{
  return rotor_thrusts_to_wrench_matrix(vehicle) * rotor_thrusts;
}

Eigen::Vector4d rotor_thrusts_from_wrench(
  const VehicleParams & vehicle, const Eigen::Vector4d & wrench)
{
  return rotor_thrusts_to_wrench_matrix(vehicle).inverse() * wrench;
}

}  // namespace epas
