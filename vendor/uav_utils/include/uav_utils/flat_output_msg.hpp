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

#ifndef UAV_UTILS__FLAT_OUTPUT_MSG_HPP_
#define UAV_UTILS__FLAT_OUTPUT_MSG_HPP_

#include <cmath>
#include <cstdint>
#include <uav_interfaces/msg/flat_outputs.hpp>

#include "uav_utils/trajectory_utils.hpp"

namespace epas
{
namespace trajectory_utils
{

/// FlatOutput (timestamp in seconds) as a uav_interfaces/FlatOutputs message (timestamp in us).
inline uav_interfaces::msg::FlatOutputs to_message(const FlatOutput & flat)
{
  uav_interfaces::msg::FlatOutputs msg;
  msg.timestamp = static_cast<uint64_t>(std::llround(flat.timestamp * 1e6));
  msg.x = flat.position.x();
  msg.y = flat.position.y();
  msg.z = flat.position.z();
  msg.yaw = flat.yaw;
  msg.vx = flat.velocity.x();
  msg.vy = flat.velocity.y();
  msg.vz = flat.velocity.z();
  msg.yaw_rate = flat.yaw_rate;
  msg.ax = flat.acceleration.x();
  msg.ay = flat.acceleration.y();
  msg.az = flat.acceleration.z();
  msg.yaw_accel = flat.yaw_acceleration;
  msg.jx = flat.jerk.x();
  msg.jy = flat.jerk.y();
  msg.jz = flat.jerk.z();
  msg.yaw_jerk = flat.yaw_jerk;
  msg.sx = flat.snap.x();
  msg.sy = flat.snap.y();
  msg.sz = flat.snap.z();
  msg.yaw_snap = flat.yaw_snap;
  return msg;
}

/// uav_interfaces/FlatOutputs message (timestamp in us) as a FlatOutput (timestamp in seconds).
inline FlatOutput from_message(const uav_interfaces::msg::FlatOutputs & msg)
{
  FlatOutput flat;
  flat.timestamp = static_cast<double>(msg.timestamp) * 1e-6;
  flat.position = Eigen::Vector3d(msg.x, msg.y, msg.z);
  flat.velocity = Eigen::Vector3d(msg.vx, msg.vy, msg.vz);
  flat.acceleration = Eigen::Vector3d(msg.ax, msg.ay, msg.az);
  flat.jerk = Eigen::Vector3d(msg.jx, msg.jy, msg.jz);
  flat.snap = Eigen::Vector3d(msg.sx, msg.sy, msg.sz);
  flat.yaw = msg.yaw;
  flat.yaw_rate = msg.yaw_rate;
  flat.yaw_acceleration = msg.yaw_accel;
  flat.yaw_jerk = msg.yaw_jerk;
  flat.yaw_snap = msg.yaw_snap;
  return flat;
}

}  // namespace trajectory_utils
}  // namespace epas

#endif  // UAV_UTILS__FLAT_OUTPUT_MSG_HPP_
