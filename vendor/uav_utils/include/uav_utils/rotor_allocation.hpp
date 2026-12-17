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

#ifndef UAV_UTILS__ROTOR_ALLOCATION_HPP_
#define UAV_UTILS__ROTOR_ALLOCATION_HPP_

#include <Eigen/Dense>

#include "uav_utils/vehicle_params.hpp"

namespace epas
{

/// Control allocation of an X quadrotor in the FLU body frame. Rotor order as in
/// uav_interfaces/MotorThrusts and PX4 x500: 1 front-right, 2 rear-left, 3 front-left,
/// 4 rear-right; rotors 1 and 2 spin counter-clockwise seen from above.
///
/// A wrench is [collective thrust [N]; torque x, y, z [N*m]], rotor thrusts are in [N].

/// wrench = matrix * rotor_thrusts
Eigen::Matrix4d rotor_thrusts_to_wrench_matrix(const VehicleParams & vehicle);

Eigen::Vector4d wrench_from_rotor_thrusts(
  const VehicleParams & vehicle, const Eigen::Vector4d & rotor_thrusts);

/// Rotor thrusts that produce `wrench` exactly (not clamped to the rotor limits).
Eigen::Vector4d rotor_thrusts_from_wrench(
  const VehicleParams & vehicle, const Eigen::Vector4d & wrench);

}  // namespace epas

#endif  // UAV_UTILS__ROTOR_ALLOCATION_HPP_
