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

#include "cf_bridge/cf_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <uav_utils/rotor_allocation.hpp>
#include <vector>

namespace epas
{

namespace
{

using crazyflie_interfaces::srv::GoTo;
using crazyflie_interfaces::srv::Land;
using crazyflie_interfaces::srv::NotifySetpointsStop;
using crazyflie_interfaces::srv::Takeoff;

constexpr int kWarnThrottleMs = 2000;

builtin_interfaces::msg::Duration to_duration(double seconds)
{
  return rclcpp::Duration::from_seconds(seconds);
}

Eigen::Vector3d to_vector(const std::vector<double> & values)
{
  return Eigen::Vector3d(values.at(0), values.at(1), values.at(2));
}

}  // namespace

CrazyflieBridge::CrazyflieBridge(const rclcpp::NodeOptions & options)
: Node("cf_bridge", options),
  state_(State::WAIT_ODOMETRY),
  state_since_(this->now()),
  odometry_time_(this->now()),
  command_time_(this->now()),
  mocap_time_(0, 0, this->get_clock()->get_clock_type()),  // none yet
  land_request_time_(this->now()),
  ground_z_(0.0),
  takeoff_completed_(false)
{
  cf_name_ = this->declare_parameter("cf_name", "cf_1");
  const double process_rate_hz = this->declare_parameter("process_rate_hz", 100.0);
  takeoff_height_ = this->declare_parameter("takeoff_height", 1.0);
  takeoff_duration_ = this->declare_parameter("takeoff_duration", 3.0);
  takeoff_tolerance_ = this->declare_parameter("takeoff_tolerance", 0.1);
  go_to_duration_ = this->declare_parameter("go_to_duration", 3.0);
  landing_duration_ = this->declare_parameter("landing_duration", 3.0);
  motor_stop_duration_ = this->declare_parameter("motor_stop_duration", 2.5);
  command_timeout_ = this->declare_parameter("command_timeout", 0.1);
  odometry_timeout_ = this->declare_parameter("odometry_timeout", 0.15);
  const std::string mocap_topic = this->declare_parameter("mocap_topic", "/mocap/poses");
  mocap_timeout_ = this->declare_parameter("mocap_timeout", 0.2);
  land_retry_period_ = this->declare_parameter("land_retry_period", 1.0);
  geofence_.min =
    to_vector(this->declare_parameter("geofence.min", std::vector<double>{-1.2, -1.2, -0.1}));
  geofence_.max =
    to_vector(this->declare_parameter("geofence.max", std::vector<double>{1.2, 1.2, 2.0}));
  vehicle_ = declare_vehicle_params(*this);
  const std::string command_interface =
    this->declare_parameter("command_interface", "acceleration");
  if (command_interface == "acceleration") {
    command_interface_ = CommandInterface::kAcceleration;
  } else if (command_interface == "motor_thrusts") {
    command_interface_ = CommandInterface::kMotorThrusts;
  } else if (command_interface == "thrust_and_rates") {
    command_interface_ = CommandInterface::kThrustAndRates;
  } else {
    throw std::invalid_argument(
      "command_interface must be 'acceleration', 'motor_thrusts' or 'thrust_and_rates', got '" +
      command_interface + "'");
  }
  rate_settings_.min_thrust_to_weight =
    this->declare_parameter("rates.min_thrust_to_weight", rate_settings_.min_thrust_to_weight);
  acceleration_settings_.lead_time =
    this->declare_parameter("acceleration.lead_time", acceleration_settings_.lead_time);
  acceleration_settings_.min_thrust_to_weight = this->declare_parameter(
    "acceleration.min_thrust_to_weight", acceleration_settings_.min_thrust_to_weight);
  const std::string source = this->declare_parameter("acceleration.source", "wrench");
  if (source != "wrench" && source != "controller") {
    throw std::invalid_argument(
      "acceleration.source must be 'wrench' or 'controller', got '" + source + "'");
  }
  controller_setpoints_ =
    command_interface_ == CommandInterface::kAcceleration && source == "controller";
  // Without a lead the wrench path sends the measured attitude and rates: the controller's
  // torque is dropped and Mellinger's attitude and rate errors vanish (crashed 2026-11-23)
  if (
    command_interface_ == CommandInterface::kAcceleration && source == "wrench" &&
    !(acceleration_settings_.lead_time > 0.0))
  {
    throw std::invalid_argument(
      "acceleration.lead_time must be > 0 with acceleration.source 'wrench', got " +
      std::to_string(acceleration_settings_.lead_time));
  }
  // The firmware's motor model, defaults: legacy propellers (platform_defaults_cf2.h)
  const std::string onboard_log = this->declare_parameter("motor_log.onboard_topic", "");
  const std::string pwm_log = this->declare_parameter("motor_log.pwm_topic", "");
  motor_model_.thrust_max = this->declare_parameter("motor_log.thrust_max", 0.12);
  motor_model_.thrust_min = this->declare_parameter("motor_log.thrust_min", 0.012817578393224994);
  motor_model_.battery_compensated = this->declare_parameter("motor_log.battery_compensated", true);
  const auto curve = this->declare_parameter(
    "motor_log.voltage_to_thrust",
    std::vector<double>{
      -0.014830744918356092, 0.04724465241828281, -0.01847364358025878, 0.005960923942142});
  if (curve.size() != 4) {
    throw std::invalid_argument("motor_log.voltage_to_thrust needs 4 coefficients");
  }
  std::copy(curve.begin(), curve.end(), motor_model_.voltage_to_thrust.begin());
  // The rate interface's thrust word uses the same linear map (THRUST_MAX at 65535)
  rate_settings_.thrust_max = motor_model_.thrust_max;

  const std::string cf = cf_name_ + "/";
  if (!mocap_topic.empty()) {
    mocap_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      mocap_topic, rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::PoseArray::SharedPtr) { mocap_time_ = this->now(); });
  }
  odometry_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    cf + "odometry", rclcpp::SensorDataQoS(),
    std::bind(&CrazyflieBridge::odometry_callback, this, std::placeholders::_1));
  motor_thrusts_sub_ = this->create_subscription<uav_interfaces::msg::MotorThrusts>(
    "uav_control/motor_thrusts", 10,
    std::bind(&CrazyflieBridge::motor_thrusts_callback, this, std::placeholders::_1));
  thrust_and_torque_sub_ = this->create_subscription<uav_interfaces::msg::ThrustAndTorque>(
    "uav_control/thrust_and_torque", 10,
    std::bind(&CrazyflieBridge::thrust_and_torque_callback, this, std::placeholders::_1));
  if (command_interface_ == CommandInterface::kThrustAndRates) {
    thrust_and_rates_sub_ = this->create_subscription<uav_interfaces::msg::ThrustAndRates>(
      "uav_control/thrust_and_rates", 10,
      std::bind(&CrazyflieBridge::thrust_and_rates_callback, this, std::placeholders::_1));
  }
  if (controller_setpoints_) {
    acceleration_setpoint_sub_ =
      this->create_subscription<uav_interfaces::msg::AccelerationSetpoint>(
        "uav_control/acceleration_setpoint", 10,
        std::bind(&CrazyflieBridge::acceleration_setpoint_callback, this, std::placeholders::_1));
  }

  if (!onboard_log.empty()) {
    onboard_log_sub_ = this->create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
      cf + onboard_log, 10,
      std::bind(&CrazyflieBridge::onboard_motor_log_callback, this, std::placeholders::_1));
    onboard_thrusts_pub_ = this->create_publisher<uav_interfaces::msg::MotorThrusts>(
      "uav_control/onboard_motor_thrusts", 10);
  }
  if (!pwm_log.empty()) {
    pwm_log_sub_ = this->create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
      cf + pwm_log, 10,
      std::bind(&CrazyflieBridge::pwm_motor_log_callback, this, std::placeholders::_1));
    applied_thrusts_pub_ = this->create_publisher<uav_interfaces::msg::MotorThrusts>(
      "uav_control/applied_motor_thrusts", 10);
  }

  odometry_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("uav_control/odometry", 10);
  takeoff_status_pub_ =
    this->create_publisher<uav_interfaces::msg::TakeoffStatus>("uav_control/takeoff_status", 10);
  if (command_interface_ == CommandInterface::kMotorThrusts) {
    motor_command_pub_ =
      this->create_publisher<std_msgs::msg::Float32MultiArray>(cf + "cmd_motor_thrusts", 10);
  } else if (command_interface_ == CommandInterface::kThrustAndRates) {
    rate_command_pub_ =
      this->create_publisher<std_msgs::msg::Float32MultiArray>(cf + "cmd_thrust_rates", 10);
  } else {
    acceleration_command_pub_ =
      this->create_publisher<std_msgs::msg::Float32MultiArray>(cf + "cmd_acceleration", 10);
  }

  go_to_service_ = this->create_service<uav_interfaces::srv::GoTo>(
    "uav_control/go_to",
    std::bind(
      &CrazyflieBridge::go_to_callback, this, std::placeholders::_1, std::placeholders::_2));
  land_service_ = this->create_service<std_srvs::srv::Trigger>(
    "uav_control/land",
    std::bind(&CrazyflieBridge::land_callback, this, std::placeholders::_1, std::placeholders::_2));

  takeoff_client_ = this->create_client<Takeoff>(cf + "takeoff");
  go_to_client_ = this->create_client<GoTo>(cf + "go_to");
  land_client_ = this->create_client<Land>(cf + "land");
  notify_stop_client_ = this->create_client<NotifySetpointsStop>(cf + "notify_setpoints_stop");

  process_timer_ = rclcpp::create_timer(
    this, this->get_clock(), rclcpp::Duration::from_seconds(1.0 / process_rate_hz),
    std::bind(&CrazyflieBridge::process, this));

  RCLCPP_INFO(
    this->get_logger(), "Crazyflie bridge for %s (%s commands), waiting for %sodometry",
    cf_name_.c_str(), command_interface.c_str(), cf.c_str());
}

// *** Callbacks ***

void CrazyflieBridge::odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  odometry_ = *msg;
  odometry_time_ = this->now();

  nav_msgs::msg::Odometry relayed = *msg;
  relayed.header.frame_id = "world";
  relayed.child_frame_id = "base_link";
  odometry_pub_->publish(relayed);
}

void CrazyflieBridge::motor_thrusts_callback(const uav_interfaces::msg::MotorThrusts::SharedPtr msg)
{
  if (controller_setpoints_ || command_interface_ == CommandInterface::kThrustAndRates) {
    warn_ignored_command();
    return;
  }
  const Eigen::Vector4d thrusts(msg->thrusts[0], msg->thrusts[1], msg->thrusts[2], msg->thrusts[3]);
  if (command_interface_ == CommandInterface::kMotorThrusts) {
    forward_command(crazyflie::motor_command_from_thrusts(thrusts));
    return;
  }
  if (!thrusts.allFinite()) {
    forward_command(std::nullopt);
    return;
  }
  // The geometric controller takes the wrench of the rotor thrusts (saturated as the motors would)
  const Eigen::Vector4d saturated = thrusts.cwiseMax(0.0).cwiseMin(1.0);
  forward_command(command_from_wrench(
    wrench_from_rotor_thrusts(vehicle_, saturated * vehicle_.max_rotor_thrust())));
}

void CrazyflieBridge::thrust_and_torque_callback(
  const uav_interfaces::msg::ThrustAndTorque::SharedPtr msg)
{
  if (controller_setpoints_ || command_interface_ == CommandInterface::kThrustAndRates) {
    warn_ignored_command();
    return;
  }
  const Eigen::Vector4d wrench(msg->collective_thrust, msg->torque.x, msg->torque.y, msg->torque.z);
  forward_command(command_from_wrench(wrench));
}

void CrazyflieBridge::onboard_motor_log_callback(
  const crazyflie_interfaces::msg::LogDataGeneric::SharedPtr msg)
{
  if (msg->values.size() != 4) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), kWarnThrottleMs,
      "The onboard motor log needs ctrlMel.cmd_thrust, cmd_roll, cmd_pitch, cmd_yaw; got %zu "
      "values",
      msg->values.size());
    return;
  }
  const auto & v = msg->values;
  publish_rotor_thrusts(
    onboard_thrusts_pub_, msg->header.stamp,
    crazyflie::requested_rotor_thrusts(v[0], v[1], v[2], v[3], motor_model_));
}

void CrazyflieBridge::pwm_motor_log_callback(
  const crazyflie_interfaces::msg::LogDataGeneric::SharedPtr msg)
{
  if (msg->values.size() != 5) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), kWarnThrottleMs,
      "The PWM motor log needs motor.m1, m2, m3, m4, pm.vbat; got %zu values", msg->values.size());
    return;
  }
  const auto & v = msg->values;
  // The firmware's milliseconds since the previous sample (uint32 arithmetic wraps)
  const double elapsed =
    pwm_log_ms_ ? static_cast<uint32_t>(msg->timestamp - *pwm_log_ms_) * 1e-3 : 0.0;
  pwm_log_ms_ = msg->timestamp;
  const double supply = supply_voltage_.update(v[4], elapsed);
  publish_rotor_thrusts(
    applied_thrusts_pub_, msg->header.stamp,
    crazyflie::applied_rotor_thrusts({v[0], v[1], v[2], v[3]}, supply, motor_model_));
}

void CrazyflieBridge::publish_rotor_thrusts(
  const rclcpp::Publisher<uav_interfaces::msg::MotorThrusts>::SharedPtr & publisher,
  const builtin_interfaces::msg::Time & stamp, const Eigen::Vector4d & thrusts) const
{
  // Stamped with the server's receive time, as its odometry
  uav_interfaces::msg::MotorThrusts msg;
  msg.timestamp = static_cast<uint64_t>(rclcpp::Time(stamp).nanoseconds() / 1000);
  for (int i = 0; i < 4; ++i) {
    msg.thrusts[i] = thrusts(i) / vehicle_.max_rotor_thrust();
  }
  publisher->publish(msg);
}

void CrazyflieBridge::warn_ignored_command()
{
  // Only the controller's acceleration setpoints (or thrust and rates) fly; a controller without
  // them never takes over
  if ((this->now() - command_time_).seconds() > command_timeout_) {
    if (command_interface_ == CommandInterface::kThrustAndRates) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), kWarnThrottleMs,
        "command_interface is 'thrust_and_rates' but no uav_control/thrust_and_rates arrives: the "
        "controller's wrenches / rotor thrusts are ignored");
      return;
    }
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), kWarnThrottleMs,
      "acceleration.source is 'controller' but no uav_control/acceleration_setpoint arrives: the "
      "controller's wrenches / rotor thrusts are ignored");
  }
}

void CrazyflieBridge::acceleration_setpoint_callback(
  const uav_interfaces::msg::AccelerationSetpoint::SharedPtr msg)
{
  const auto & a = msg->acceleration;
  const auto & q = msg->orientation;
  const auto & w = msg->angular_velocity;
  forward_command(crazyflie::acceleration_command_from_setpoint(
    vehicle_, Eigen::Vector3d(a.x, a.y, a.z), Eigen::Quaterniond(q.w, q.x, q.y, q.z),
    Eigen::Vector3d(w.x, w.y, w.z), acceleration_settings_));
}

void CrazyflieBridge::thrust_and_rates_callback(
  const uav_interfaces::msg::ThrustAndRates::SharedPtr msg)
{
  const auto & w = msg->body_rates;
  forward_command(crazyflie::rate_command_from_thrust_and_rates(
    msg->collective_thrust, Eigen::Vector3d(w.x, w.y, w.z), vehicle_.mass, vehicle_.gravity,
    rate_settings_));
}

void CrazyflieBridge::go_to_callback(
  const std::shared_ptr<uav_interfaces::srv::GoTo::Request> request,
  std::shared_ptr<uav_interfaces::srv::GoTo::Response> response)
{
  const Eigen::Vector3d goal(request->position.x, request->position.y, request->position.z);
  if (state_ != State::HOVER && state_ != State::POSITIONING) {
    response->success = false;
    response->message = "go_to is accepted after take-off, before the controller flies";
  } else if (!geofence_.contains(goal)) {
    response->success = false;
    response->message = "go_to goal is outside the geofence";
  } else if (!go_to_client_->service_is_ready()) {
    response->success = false;
    response->message = "service " + cf_name_ + "/go_to is not available";
  } else {
    auto server_request = std::make_shared<GoTo::Request>();
    server_request->relative = false;
    server_request->goal = request->position;
    server_request->yaw = static_cast<float>(request->yaw);  // [rad], passed to cflib's go_to
    server_request->duration = to_duration(go_to_duration_);
    go_to_client_->async_send_request(server_request);
    set_state(State::POSITIONING);
    response->success = true;
    response->message = "flying to the goal with the Crazyflie's high-level commander";
  }
  if (!response->success) {
    RCLCPP_WARN(this->get_logger(), "Rejected go_to: %s", response->message.c_str());
  }
}

void CrazyflieBridge::land_callback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  land("uav_control/land was called");
  response->success = true;
  response->message = "landing";
}

// *** Main loop ***

void CrazyflieBridge::process()
{
  uav_interfaces::msg::TakeoffStatus status;
  status.takeoff_completed = takeoff_completed_;
  takeoff_status_pub_->publish(status);

  switch (state_) {
    case State::WAIT_ODOMETRY:
      if (!odometry_fresh()) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), kWarnThrottleMs,
          "No odometry on %s/odometry: is the crazyflie server running with the same "
          "ROS_DOMAIN_ID?",
          cf_name_.c_str());
      } else if (!mocap_fresh()) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), kWarnThrottleMs,
          "No motion capture on %s: is mocap_pipeline running?", mocap_sub_->get_topic_name());
      } else if (!takeoff_client_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), kWarnThrottleMs,
          "Waiting for the service %s/takeoff", cf_name_.c_str());
      } else {
        ground_z_ = position().z();
        auto request = std::make_shared<Takeoff::Request>();
        request->height = static_cast<float>(takeoff_height_);
        request->duration = to_duration(takeoff_duration_);
        takeoff_client_->async_send_request(request);
        RCLCPP_INFO(this->get_logger(), "Taking off to %.2f m", takeoff_height_);
        set_state(State::TAKEOFF);
      }
      break;

    case State::TAKEOFF:
      if (
        seconds_in_state() >= takeoff_duration_ &&
        std::abs(position().z() - takeoff_height_) < takeoff_tolerance_)
      {
        takeoff_completed_ = true;
        RCLCPP_INFO(this->get_logger(), "Take-off complete");
        set_state(State::HOVER);
      }
      break;

    case State::FLYING:
      if (const auto violation = flight_violation()) {
        land(*violation);
      }
      break;

    case State::LAND:
      if (
        seconds_in_state() >= landing_duration_ && position().z() < ground_z_ + takeoff_tolerance_)
      {
        RCLCPP_INFO(this->get_logger(), "Landed, stopping the motors");
        set_state(State::LANDED);
      } else if ((this->now() - land_request_time_).seconds() >= land_retry_period_) {
        // A land or notify lost on the radio would leave the firmware holding position; the
        // high-level commander ignores a land while already landing
        request_landing();
      }
      break;

    case State::LANDED:
      // Motor thrust firmware: zero thrust lets the supervisor see the Crazyflie landed before the
      // setpoints stop. The stock firmware's high-level commander stops the motors itself.
      if (
        command_interface_ == CommandInterface::kMotorThrusts &&
        seconds_in_state() < motor_stop_duration_)
      {
        publish_command(crazyflie::MotorCommand{0.0f, 0.0f, 0.0f, 0.0f});
      }
      break;

    case State::HOVER:
    case State::POSITIONING:
      break;  // the Crazyflie's high-level commander flies
  }
}

std::optional<std::string> CrazyflieBridge::flight_violation() const
{
  if ((this->now() - command_time_).seconds() > command_timeout_) {
    return "the controller's command stream stopped";
  }
  if (!odometry_fresh()) {
    return "the odometry stopped";
  }
  if (!mocap_fresh()) {
    // The onboard estimate drifts without the mocap, and the geofence checks that estimate
    return "the motion capture stopped";
  }
  if (!geofence_.contains(position())) {
    return "the Crazyflie left the geofence";
  }
  return std::nullopt;
}

// *** Commands ***

std::optional<CrazyflieBridge::Command> CrazyflieBridge::command_from_wrench(
  const Eigen::Vector4d & wrench) const
{
  if (command_interface_ == CommandInterface::kMotorThrusts) {
    return crazyflie::motor_command_from_wrench(vehicle_, wrench);
  }
  if (!odometry_) {
    return std::nullopt;  // never in flight: the take-off needs odometry
  }
  const auto & pose = odometry_->pose.pose;
  const auto & rates = odometry_->twist.twist.angular;
  const Eigen::Quaterniond orientation(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  return crazyflie::acceleration_command_from_wrench(
    vehicle_, wrench, orientation, Eigen::Vector3d(rates.x, rates.y, rates.z),
    acceleration_settings_);
}

void CrazyflieBridge::forward_command(const std::optional<Command> & command)
{
  if (state_ != State::HOVER && state_ != State::POSITIONING && state_ != State::FLYING) {
    RCLCPP_DEBUG_THROTTLE(
      this->get_logger(), *this->get_clock(), kWarnThrottleMs,
      "Ignoring controller commands outside the flight");
    return;
  }
  if (!command) {
    land("the controller's command is not finite");
    return;
  }
  if (state_ != State::FLYING) {
    RCLCPP_INFO(this->get_logger(), "The controller takes over");
    set_state(State::FLYING);
  }
  command_time_ = this->now();
  publish_command(*command);
}

void CrazyflieBridge::publish_command(const Command & command)
{
  std_msgs::msg::Float32MultiArray msg;
  if (const auto * motors = std::get_if<crazyflie::MotorCommand>(&command)) {
    msg.data.assign(motors->begin(), motors->end());
    motor_command_pub_->publish(msg);
    return;
  }
  if (const auto * rates = std::get_if<crazyflie::RateCommand>(&command)) {
    const auto values = rates->to_array();
    msg.data.assign(values.begin(), values.end());
    rate_command_pub_->publish(msg);
    return;
  }
  const auto values = std::get<crazyflie::AccelerationCommand>(command).to_array();
  msg.data.assign(values.begin(), values.end());
  acceleration_command_pub_->publish(msg);
}

void CrazyflieBridge::land(const std::string & reason)
{
  if (state_ == State::LAND || state_ == State::LANDED) {
    return;
  }
  if (state_ == State::WAIT_ODOMETRY) {
    RCLCPP_WARN(this->get_logger(), "Not taking off: %s", reason.c_str());
    set_state(State::LANDED);
    return;
  }
  RCLCPP_WARN(this->get_logger(), "Landing: %s", reason.c_str());
  set_state(State::LAND);
  request_landing();
}

void CrazyflieBridge::request_landing()
{
  // land first: the stopped high-level planner plans it from the current state while the firmware
  // holds position; notify_setpoints_stop then lets it fly. The other way round the planner would
  // send "motors off" until the land arrives.
  land_request_time_ = this->now();
  auto request = std::make_shared<Land::Request>();
  request->height = static_cast<float>(ground_z_);
  request->duration = to_duration(landing_duration_);
  land_client_->async_send_request(request, [this](rclcpp::Client<Land>::SharedFuture) {
    notify_stop_client_->async_send_request(std::make_shared<NotifySetpointsStop::Request>());
  });
}

// *** Helpers ***

void CrazyflieBridge::set_state(State state)
{
  state_ = state;
  state_since_ = this->now();
}

double CrazyflieBridge::seconds_in_state() const { return (this->now() - state_since_).seconds(); }

bool CrazyflieBridge::mocap_fresh() const
{
  return !mocap_sub_ || (this->now() - mocap_time_).seconds() <= mocap_timeout_;
}

bool CrazyflieBridge::odometry_fresh() const
{
  return odometry_ && (this->now() - odometry_time_).seconds() <= odometry_timeout_;
}

Eigen::Vector3d CrazyflieBridge::position() const
{
  const auto & p = odometry_->pose.pose.position;
  return Eigen::Vector3d(p.x, p.y, p.z);
}

}  // namespace epas

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(epas::CrazyflieBridge)
