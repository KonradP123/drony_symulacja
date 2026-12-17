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

#include <fstream>
#include <uav_utils/trajectory_utils.hpp>
#include <uav_utils/trajectory_watcher.hpp>

namespace epas
{
TrajectoryWatcher::TrajectoryWatcher(const rclcpp::NodeOptions & options)
: Node("trajectory_watcher_node", options)
{
  // Parameters
  this->declare_parameter("ref_trajectory_csv_path", "");
  ref_trajectory_csv_path_ = this->get_parameter("ref_trajectory_csv_path").as_string();

  // Reference states need the vehicle's mass and inertia (vehicle YAML)
  const VehicleParams vehicle = declare_vehicle_params(*this);
  uav_mass_ = vehicle.mass;
  gravity_ = vehicle.gravity;
  uav_inertia_ = vehicle.inertia.asDiagonal();

  // Create subscriber for trajectory messages
  trajectory_sub_ = this->create_subscription<uav_interfaces::msg::Trajectory>(
    "uav_control/reference_trajectory", 10,
    std::bind(&TrajectoryWatcher::trajectory_callback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Trajectory Watcher node initialized.");
}

void TrajectoryWatcher::trajectory_callback(const uav_interfaces::msg::Trajectory::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "Received trajectory with %zu points, timestamp: %lu, time_step: %.6f",
    msg->flat_outputs.size(), msg->timestamp, msg->time_step);

  // Convert flat outputs to reference states
  std::vector<trajectory_utils::TrajectoryPoint> ref_trajectory;
  ref_trajectory.reserve(msg->flat_outputs.size());
  for (const auto & fo : msg->flat_outputs) {
    trajectory_utils::FlatOutput flat;
    flat.timestamp = fo.timestamp;
    flat.position = Eigen::Vector3d(fo.x, fo.y, fo.z);
    flat.velocity = Eigen::Vector3d(fo.vx, fo.vy, fo.vz);
    flat.acceleration = Eigen::Vector3d(fo.ax, fo.ay, fo.az);
    flat.jerk = Eigen::Vector3d(fo.jx, fo.jy, fo.jz);
    flat.snap = Eigen::Vector3d(fo.sx, fo.sy, fo.sz);
    flat.yaw = fo.yaw;
    flat.yaw_rate = fo.yaw_rate;
    flat.yaw_acceleration = fo.yaw_accel;

    trajectory_utils::TrajectoryPoint traj_point =
      trajectory_utils::trajectory_from_flat_output(flat, uav_mass_, gravity_, uav_inertia_);
    ref_trajectory.push_back(traj_point);
  }

  // Save reference trajectory to the CSV file
  if (!ref_trajectory_csv_path_.empty()) {
    std::ofstream csv_file(ref_trajectory_csv_path_);
    if (csv_file.is_open()) {
      csv_file << "time_from_start,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz\n";
      for (const auto & ref_state : ref_trajectory) {
        csv_file << (ref_state.time_from_start) << "," << ref_state.position.x() << ","
                 << ref_state.position.y() << "," << ref_state.position.z() << ","
                 << ref_state.orientation.w() << "," << ref_state.orientation.x() << ","
                 << ref_state.orientation.y() << "," << ref_state.orientation.z() << ","
                 << ref_state.linear_velocity.x() << "," << ref_state.linear_velocity.y() << ","
                 << ref_state.linear_velocity.z() << "," << ref_state.angular_velocity.x() << ","
                 << ref_state.angular_velocity.y() << "," << ref_state.angular_velocity.z() << "\n";
      }
      csv_file.close();
    }
  }
}
}  // namespace epas

RCLCPP_COMPONENTS_REGISTER_NODE(epas::TrajectoryWatcher)