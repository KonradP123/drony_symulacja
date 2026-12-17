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

#ifndef CF_BRIDGE__CF_BRIDGE_HPP_
#define CF_BRIDGE__CF_BRIDGE_HPP_

#include <crazyflie_interfaces/msg/log_data_generic.hpp>
#include <crazyflie_interfaces/srv/go_to.hpp>
#include <crazyflie_interfaces/srv/land.hpp>
#include <crazyflie_interfaces/srv/notify_setpoints_stop.hpp>
#include <crazyflie_interfaces/srv/takeoff.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <uav_interfaces/msg/acceleration_setpoint.hpp>
#include <uav_interfaces/msg/motor_thrusts.hpp>
#include <uav_interfaces/msg/takeoff_status.hpp>
#include <uav_interfaces/msg/thrust_and_rates.hpp>
#include <uav_interfaces/msg/thrust_and_torque.hpp>
#include <uav_interfaces/srv/go_to.hpp>
#include <uav_utils/vehicle_params.hpp>
#include <variant>

#include "cf_bridge/acceleration_commands.hpp"
#include "cf_bridge/geofence.hpp"
#include "cf_bridge/motor_commands.hpp"
#include "cf_bridge/motor_log.hpp"
#include "cf_bridge/rate_commands.hpp"

namespace epas
{

/**
 * @brief Platform node of a Crazyflie flown through cf_autonomy's crazyflie server.
 *
 * The server owns the radio. The bridge relays its odometry (`<cf_name>/odometry`, the onboard
 * Kalman estimate) to `uav_control/odometry` and the controller's commands, with
 * `command_interface`:
 * - `acceleration` (stock firmware, Mellinger controller): the setpoint of the onboard geometric
 *   controller (acceleration, attitude, body rates; acceleration_commands.hpp) on
 *   `<cf_name>/cmd_acceleration`, with `acceleration.source` `wrench` from the controller's
 *   wrench (or rotor thrusts) and the measured attitude, or `controller` from the controller's
 *   own `uav_control/acceleration_setpoint` (wrenches and rotor thrusts are then ignored);
 * - `motor_thrusts` (motor thrust firmware): the rotor thrusts on `<cf_name>/cmd_motor_thrusts`
 *   (Crazyflie motor order);
 * - `thrust_and_rates` (stock firmware, PID controller in rate mode): the controller's
 *   `uav_control/thrust_and_rates` in firmware units and signs (rate_commands.hpp) on
 *   `<cf_name>/cmd_thrust_rates` (wrenches and rotor thrusts are then ignored).
 *
 * Take-off, go_to and landing are flown by the Crazyflie's high-level commander and onboard
 * controller; the controller takes over with its first command and hands back by stopping
 * (`land`, then `notify_setpoints_stop`).
 *
 * The motors the Crazyflie really drives, from two custom log blocks of the server (motor_log.hpp),
 * are published as normalised rotor thrusts: `uav_control/onboard_motor_thrusts` from the onboard
 * Mellinger controller's output (`<cf_name>/<motor_log.onboard_topic>`: ctrlMel.cmd_thrust,
 * cmd_roll, cmd_pitch, cmd_yaw) and `uav_control/applied_motor_thrusts` from the applied PWM and
 * the battery voltage (`<cf_name>/<motor_log.pwm_topic>`: motor.m1 ... m4, pm.vbat).
 *
 * WAIT_ODOMETRY -> TAKEOFF -> HOVER [-> POSITIONING] -> FLYING -> LAND -> LANDED; one flight per
 * launch. While FLYING, a stopped command stream, stale odometry or motion capture, leaving the
 * geofence, a non-finite command or `uav_control/land` lands.
 *
 * All callbacks are in the node's default (mutually exclusive) callback group, so they never run
 * concurrently.
 */
class CrazyflieBridge : public rclcpp::Node
{
public:
  explicit CrazyflieBridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  enum class State { WAIT_ODOMETRY, TAKEOFF, HOVER, POSITIONING, FLYING, LAND, LANDED };
  enum class CommandInterface { kAcceleration, kMotorThrusts, kThrustAndRates };
  using Command =
    std::variant<crazyflie::MotorCommand, crazyflie::AccelerationCommand, crazyflie::RateCommand>;

  void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void motor_thrusts_callback(const uav_interfaces::msg::MotorThrusts::SharedPtr msg);
  void thrust_and_torque_callback(const uav_interfaces::msg::ThrustAndTorque::SharedPtr msg);
  void acceleration_setpoint_callback(
    const uav_interfaces::msg::AccelerationSetpoint::SharedPtr msg);
  void thrust_and_rates_callback(const uav_interfaces::msg::ThrustAndRates::SharedPtr msg);
  /// A wrench or rotor thrusts arrived with `acceleration.source: controller` or the
  /// thrust_and_rates interface.
  void warn_ignored_command();
  /// Option A of the motor log: ctrlMel.cmd_thrust, cmd_roll, cmd_pitch, cmd_yaw
  void onboard_motor_log_callback(const crazyflie_interfaces::msg::LogDataGeneric::SharedPtr msg);
  /// Option B of the motor log: motor.m1 ... m4 (PWM), pm.vbat
  void pwm_motor_log_callback(const crazyflie_interfaces::msg::LogDataGeneric::SharedPtr msg);
  void publish_rotor_thrusts(
    const rclcpp::Publisher<uav_interfaces::msg::MotorThrusts>::SharedPtr & publisher,
    const builtin_interfaces::msg::Time & stamp, const Eigen::Vector4d & thrusts) const;
  void go_to_callback(
    const std::shared_ptr<uav_interfaces::srv::GoTo::Request> request,
    std::shared_ptr<uav_interfaces::srv::GoTo::Response> response);
  void land_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  /// Main loop: take-off, safety checks, landing.
  void process();

  /// The command of a wrench [N; N*m] for the command interface (std::nullopt if not finite).
  std::optional<Command> command_from_wrench(const Eigen::Vector4d & wrench) const;
  /// Forward a controller command (the first one starts FLYING); a non-finite one lands.
  void forward_command(const std::optional<Command> & command);
  void publish_command(const Command & command);
  /// Hand back to the Crazyflie and land it with its high-level commander.
  void land(const std::string & reason);
  /// Send land, then notify_setpoints_stop (again while LAND lasts).
  void request_landing();
  /// Why the controller must stop flying, or std::nullopt.
  std::optional<std::string> flight_violation() const;

  void set_state(State state);
  double seconds_in_state() const;
  bool odometry_fresh() const;
  /// Motion capture received within mocap_timeout (always true without mocap_topic).
  bool mocap_fresh() const;
  Eigen::Vector3d position() const;

  // Parameters
  std::string cf_name_;
  double takeoff_height_;
  double takeoff_duration_;
  double takeoff_tolerance_;
  double go_to_duration_;
  double landing_duration_;
  double motor_stop_duration_;
  double command_timeout_;
  double odometry_timeout_;
  double mocap_timeout_;
  double land_retry_period_;
  crazyflie::Geofence geofence_;
  VehicleParams vehicle_;
  CommandInterface command_interface_;
  crazyflie::AccelerationSettings acceleration_settings_;
  crazyflie::RateSettings rate_settings_;
  bool controller_setpoints_;  // acceleration.source: controller
  crazyflie::MotorModel motor_model_;

  // State
  State state_;
  rclcpp::Time state_since_;
  std::optional<nav_msgs::msg::Odometry> odometry_;
  rclcpp::Time odometry_time_;
  rclcpp::Time command_time_;
  rclcpp::Time mocap_time_;
  rclcpp::Time land_request_time_;
  double ground_z_;
  bool takeoff_completed_;
  crazyflie::SupplyVoltageFilter supply_voltage_;
  std::optional<uint32_t> pwm_log_ms_;  // firmware time of the last PWM log

  rclcpp::TimerBase::SharedPtr process_timer_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr mocap_sub_;
  rclcpp::Subscription<uav_interfaces::msg::MotorThrusts>::SharedPtr motor_thrusts_sub_;
  rclcpp::Subscription<uav_interfaces::msg::ThrustAndTorque>::SharedPtr thrust_and_torque_sub_;
  rclcpp::Subscription<uav_interfaces::msg::AccelerationSetpoint>::SharedPtr
    acceleration_setpoint_sub_;
  rclcpp::Subscription<uav_interfaces::msg::ThrustAndRates>::SharedPtr thrust_and_rates_sub_;
  rclcpp::Subscription<crazyflie_interfaces::msg::LogDataGeneric>::SharedPtr onboard_log_sub_;
  rclcpp::Subscription<crazyflie_interfaces::msg::LogDataGeneric>::SharedPtr pwm_log_sub_;
  rclcpp::Publisher<uav_interfaces::msg::MotorThrusts>::SharedPtr onboard_thrusts_pub_;
  rclcpp::Publisher<uav_interfaces::msg::MotorThrusts>::SharedPtr applied_thrusts_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<uav_interfaces::msg::TakeoffStatus>::SharedPtr takeoff_status_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr motor_command_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr acceleration_command_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr rate_command_pub_;
  rclcpp::Service<uav_interfaces::srv::GoTo>::SharedPtr go_to_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_service_;
  rclcpp::Client<crazyflie_interfaces::srv::Takeoff>::SharedPtr takeoff_client_;
  rclcpp::Client<crazyflie_interfaces::srv::GoTo>::SharedPtr go_to_client_;
  rclcpp::Client<crazyflie_interfaces::srv::Land>::SharedPtr land_client_;
  rclcpp::Client<crazyflie_interfaces::srv::NotifySetpointsStop>::SharedPtr notify_stop_client_;
};

}  // namespace epas

#endif  // CF_BRIDGE__CF_BRIDGE_HPP_
