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

#ifndef UAV_UTILS__TRAJECTORY_WATCHER_HPP_
#define UAV_UTILS__TRAJECTORY_WATCHER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <uav_interfaces/msg/trajectory.hpp>
#include <uav_utils/vehicle_params.hpp>
#include <vector>

namespace epas
{
class TrajectoryWatcher : public rclcpp::Node
{
public:
  explicit TrajectoryWatcher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // Subscribers
  rclcpp::Subscription<uav_interfaces::msg::Trajectory>::SharedPtr trajectory_sub_;
  void trajectory_callback(const uav_interfaces::msg::Trajectory::SharedPtr msg);

  // Parameters
  std::string ref_trajectory_csv_path_;
  double uav_mass_;
  double gravity_;
  Eigen::Matrix3d uav_inertia_;
};
}  // namespace epas

#endif  // UAV_UTILS__TRAJECTORY_WATCHER_HPP_