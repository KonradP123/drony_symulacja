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

// The bridge against a fake crazyflie server (its services, odometry and command topics) and a
// fake controller / orchestrator. Timings are shortened through the parameters.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <crazyflie_interfaces/msg/log_data_generic.hpp>
#include <crazyflie_interfaces/srv/go_to.hpp>
#include <crazyflie_interfaces/srv/land.hpp>
#include <crazyflie_interfaces/srv/notify_setpoints_stop.hpp>
#include <crazyflie_interfaces/srv/takeoff.hpp>
#include <functional>
#include <geometry_msgs/msg/pose_array.hpp>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <thread>
#include <uav_interfaces/msg/acceleration_setpoint.hpp>
#include <uav_interfaces/msg/motor_thrusts.hpp>
#include <uav_interfaces/msg/takeoff_status.hpp>
#include <uav_interfaces/msg/thrust_and_rates.hpp>
#include <uav_interfaces/msg/thrust_and_torque.hpp>
#include <uav_interfaces/srv/go_to.hpp>
#include <vector>

#include "cf_bridge/cf_bridge.hpp"

using namespace std::chrono_literals;
namespace cfi = crazyflie_interfaces::srv;

namespace
{

constexpr double kTakeoffHeight = 1.0;

/// The crazyflie server as the bridge sees it, plus the controller and orchestrator side.
class FakeWorld : public rclcpp::Node
{
public:
  FakeWorld()
  : Node("fake_world")
  {
    takeoff_ = create_service<cfi::Takeoff>(
      "cf_1/takeoff",
      [this](cfi::Takeoff::Request::SharedPtr request, cfi::Takeoff::Response::SharedPtr) {
        record("takeoff");
        std::scoped_lock lock(mutex_);
        takeoff_height_ = request->height;
        takeoff_duration_ = rclcpp::Duration(request->duration).seconds();
      });
    land_ = create_service<cfi::Land>(
      "cf_1/land",
      [this](cfi::Land::Request::SharedPtr, cfi::Land::Response::SharedPtr) { record("land"); });
    go_to_ = create_service<cfi::GoTo>(
      "cf_1/go_to", [this](cfi::GoTo::Request::SharedPtr request, cfi::GoTo::Response::SharedPtr) {
        record("go_to");
        std::scoped_lock lock(mutex_);
        go_to_request_ = *request;
      });
    notify_ = create_service<cfi::NotifySetpointsStop>(
      "cf_1/notify_setpoints_stop",
      [this](
        cfi::NotifySetpointsStop::Request::SharedPtr,
        cfi::NotifySetpointsStop::Response::SharedPtr) { record("notify_setpoints_stop"); });
    odometry_pub_ = create_publisher<nav_msgs::msg::Odometry>("cf_1/odometry", 10);
    mocap_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/mocap/poses", 10);
    odometry_timer_ = create_wall_timer(10ms, [this]() { publish_odometry(); });
    motor_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "cf_1/cmd_motor_thrusts", 10, [this](std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        std::scoped_lock lock(mutex_);
        motor_commands_.push_back(msg->data);
      });
    acceleration_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "cf_1/cmd_acceleration", 10, [this](std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        std::scoped_lock lock(mutex_);
        acceleration_commands_.push_back(msg->data);
      });
    rate_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "cf_1/cmd_thrust_rates", 10, [this](std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        std::scoped_lock lock(mutex_);
        rate_commands_.push_back(msg->data);
      });
    relayed_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "uav_control/odometry", 10, [this](nav_msgs::msg::Odometry::SharedPtr msg) {
        std::scoped_lock lock(mutex_);
        relayed_frame_ = msg->header.frame_id;
      });
    status_sub_ = create_subscription<uav_interfaces::msg::TakeoffStatus>(
      "uav_control/takeoff_status", 10, [this](uav_interfaces::msg::TakeoffStatus::SharedPtr msg) {
        std::scoped_lock lock(mutex_);
        takeoff_completed_ = msg->takeoff_completed;
      });
    thrusts_pub_ =
      create_publisher<uav_interfaces::msg::MotorThrusts>("uav_control/motor_thrusts", 10);
    wrench_pub_ =
      create_publisher<uav_interfaces::msg::ThrustAndTorque>("uav_control/thrust_and_torque", 10);
    rates_pub_ =
      create_publisher<uav_interfaces::msg::ThrustAndRates>("uav_control/thrust_and_rates", 10);
    setpoint_pub_ = create_publisher<uav_interfaces::msg::AccelerationSetpoint>(
      "uav_control/acceleration_setpoint", 10);
    motor_log_pub_ =
      create_publisher<crazyflie_interfaces::msg::LogDataGeneric>("cf_1/motor_commands", 10);
    pwm_log_pub_ =
      create_publisher<crazyflie_interfaces::msg::LogDataGeneric>("cf_1/motor_pwm", 10);
    for (const std::string name : {"onboard", "applied"}) {
      motor_log_subs_.push_back(create_subscription<uav_interfaces::msg::MotorThrusts>(
        "uav_control/" + name + "_motor_thrusts", 10,
        [this, name](uav_interfaces::msg::MotorThrusts::SharedPtr msg) {
          std::scoped_lock lock(mutex_);
          logged_thrusts_[name].push_back(*msg);
        }));
    }
    go_to_client_ = create_client<uav_interfaces::srv::GoTo>("uav_control/go_to");
    land_client_ = create_client<std_srvs::srv::Trigger>("uav_control/land");
  }

  void set_position(double x, double y, double z)
  {
    std::scoped_lock lock(mutex_);
    x_ = x;
    y_ = y;
    z_ = z;
  }

  void set_publishing_odometry(bool publishing)
  {
    std::scoped_lock lock(mutex_);
    publishing_odometry_ = publishing;
  }

  void set_publishing_mocap(bool publishing)
  {
    std::scoped_lock lock(mutex_);
    publishing_mocap_ = publishing;
  }

  void send_thrusts(double t1, double t2, double t3, double t4)
  {
    uav_interfaces::msg::MotorThrusts msg;
    msg.thrusts = {t1, t2, t3, t4};
    thrusts_pub_->publish(msg);
  }

  void send_acceleration_setpoint(double ax, double ay, double az, double roll_rate = 0.0)
  {
    uav_interfaces::msg::AccelerationSetpoint msg;
    msg.acceleration.x = ax;
    msg.acceleration.y = ay;
    msg.acceleration.z = az;
    msg.orientation.w = 1.0;
    msg.angular_velocity.x = roll_rate;
    setpoint_pub_->publish(msg);
  }

  void send_thrust_and_rates(double thrust, double w_x, double w_y, double w_z)
  {
    uav_interfaces::msg::ThrustAndRates msg;
    msg.collective_thrust = thrust;
    msg.body_rates.x = w_x;
    msg.body_rates.y = w_y;
    msg.body_rates.z = w_z;
    rates_pub_->publish(msg);
  }

  void send_wrench(double thrust, double torque_x, double torque_y, double torque_z)
  {
    uav_interfaces::msg::ThrustAndTorque msg;
    msg.collective_thrust = thrust;
    msg.torque.x = torque_x;
    msg.torque.y = torque_y;
    msg.torque.z = torque_z;
    wrench_pub_->publish(msg);
  }

  /// A log block of the crazyflie server (LogDataGeneric), received at `stamp` seconds
  void send_log(bool pwm, uint32_t firmware_ms, double stamp, const std::vector<float> & values)
  {
    crazyflie_interfaces::msg::LogDataGeneric msg;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9));
    msg.timestamp = firmware_ms;
    msg.values = values;
    (pwm ? pwm_log_pub_ : motor_log_pub_)->publish(msg);
  }

  std::vector<uav_interfaces::msg::MotorThrusts> logged_thrusts(const std::string & name)
  {
    std::scoped_lock lock(mutex_);
    return logged_thrusts_[name];
  }

  std::vector<std::string> calls()
  {
    std::scoped_lock lock(mutex_);
    return calls_;
  }

  bool called(const std::string & service)
  {
    const auto all = calls();
    return std::find(all.begin(), all.end(), service) != all.end();
  }

  std::vector<std::vector<float>> motor_commands()
  {
    std::scoped_lock lock(mutex_);
    return motor_commands_;
  }

  void clear_calls()
  {
    std::scoped_lock lock(mutex_);
    calls_.clear();
  }

  void clear_motor_commands()
  {
    std::scoped_lock lock(mutex_);
    motor_commands_.clear();
  }

  std::vector<std::vector<float>> rate_commands()
  {
    std::scoped_lock lock(mutex_);
    return rate_commands_;
  }

  std::vector<std::vector<float>> acceleration_commands()
  {
    std::scoped_lock lock(mutex_);
    return acceleration_commands_;
  }

  bool takeoff_completed()
  {
    std::scoped_lock lock(mutex_);
    return takeoff_completed_;
  }

  std::string relayed_frame()
  {
    std::scoped_lock lock(mutex_);
    return relayed_frame_;
  }

  std::pair<double, double> takeoff_request()
  {
    std::scoped_lock lock(mutex_);
    return {takeoff_height_, takeoff_duration_};
  }

  cfi::GoTo::Request go_to_request()
  {
    std::scoped_lock lock(mutex_);
    return go_to_request_;
  }

  rclcpp::Client<uav_interfaces::srv::GoTo>::SharedPtr go_to_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr land_client_;

private:
  void record(const std::string & call)
  {
    std::scoped_lock lock(mutex_);
    calls_.push_back(call);
  }

  void publish_odometry()
  {
    nav_msgs::msg::Odometry msg;
    {
      std::scoped_lock lock(mutex_);
      if (publishing_mocap_) {
        mocap_pub_->publish(geometry_msgs::msg::PoseArray());
      }
      if (!publishing_odometry_) {
        return;
      }
      msg.pose.pose.position.x = x_;
      msg.pose.pose.position.y = y_;
      msg.pose.pose.position.z = z_;
    }
    msg.header.stamp = now();
    msg.header.frame_id = "world";
    msg.child_frame_id = "cf_1";
    msg.pose.pose.orientation.w = 1.0;
    odometry_pub_->publish(msg);
  }

  std::mutex mutex_;
  std::vector<std::string> calls_;
  std::vector<std::vector<float>> motor_commands_;
  std::vector<std::vector<float>> acceleration_commands_;
  std::vector<std::vector<float>> rate_commands_;
  double x_ = 0.0, y_ = 0.0, z_ = 0.0;
  bool publishing_odometry_ = true;
  bool publishing_mocap_ = true;
  bool takeoff_completed_ = false;
  std::string relayed_frame_;
  double takeoff_height_ = 0.0, takeoff_duration_ = 0.0;
  cfi::GoTo::Request go_to_request_;

  rclcpp::Service<cfi::Takeoff>::SharedPtr takeoff_;
  rclcpp::Service<cfi::Land>::SharedPtr land_;
  rclcpp::Service<cfi::GoTo>::SharedPtr go_to_;
  rclcpp::Service<cfi::NotifySetpointsStop>::SharedPtr notify_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr mocap_pub_;
  rclcpp::TimerBase::SharedPtr odometry_timer_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr motor_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr acceleration_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr rate_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr relayed_sub_;
  rclcpp::Subscription<uav_interfaces::msg::TakeoffStatus>::SharedPtr status_sub_;
  rclcpp::Publisher<uav_interfaces::msg::MotorThrusts>::SharedPtr thrusts_pub_;
  rclcpp::Publisher<uav_interfaces::msg::ThrustAndTorque>::SharedPtr wrench_pub_;
  rclcpp::Publisher<uav_interfaces::msg::ThrustAndRates>::SharedPtr rates_pub_;
  rclcpp::Publisher<uav_interfaces::msg::AccelerationSetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<crazyflie_interfaces::msg::LogDataGeneric>::SharedPtr motor_log_pub_;
  rclcpp::Publisher<crazyflie_interfaces::msg::LogDataGeneric>::SharedPtr pwm_log_pub_;
  std::vector<rclcpp::Subscription<uav_interfaces::msg::MotorThrusts>::SharedPtr> motor_log_subs_;
  std::map<std::string, std::vector<uav_interfaces::msg::MotorThrusts>> logged_thrusts_;
};

/// A node spinning on its own executor thread, stopped before the node is destroyed.
template <typename NodeT>
class Spinning
{
public:
  explicit Spinning(std::shared_ptr<NodeT> node)
  : node(std::move(node))
  {
    executor_.add_node(this->node);
    // A flag, not executor.cancel(): a cancel before spin() starts would be lost
    thread_ = std::thread([this]() {
      while (!stop_) {
        executor_.spin_once(10ms);
      }
    });
  }
  ~Spinning()
  {
    stop_ = true;
    thread_.join();
  }
  std::shared_ptr<NodeT> node;

private:
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

bool wait_until(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 3s)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (condition()) {
      return true;
    }
    std::this_thread::sleep_for(10ms);
  }
  return condition();
}

class CrazyflieBridgeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    world_ = std::make_unique<Spinning<FakeWorld>>(std::make_shared<FakeWorld>());
    start_bridge();
  }

  // The motor thrust firmware's interface; CrazyflieBridgeAccelerationTest flies the default
  virtual std::string command_interface() const { return "motor_thrusts"; }
  virtual std::string acceleration_source() const { return "wrench"; }

  // A fresh bridge, e.g. after the fake world was set up (it publishes from its construction)
  void start_bridge()
  {
    bridge_.reset();
    bridge_ = std::make_unique<Spinning<epas::CrazyflieBridge>>(
      std::make_shared<epas::CrazyflieBridge>(rclcpp::NodeOptions().parameter_overrides({
        {"vehicle.mass", 0.031},
        {"vehicle.gravity", 9.81},
        {"vehicle.inertia", std::vector<double>{1.66e-5, 1.66e-5, 2.93e-5}},
        {"vehicle.arm_length", 0.0325},
        {"vehicle.thrust_coefficient", 3.0e-8},
        {"vehicle.torque_coefficient", 0.00735},
        {"vehicle.max_rotor_speed", 2000.0},
        {"vehicle.motor_time_constant", 0.03},
        {"takeoff_height", kTakeoffHeight},
        {"takeoff_duration", 0.2},
        {"go_to_duration", 0.2},
        {"landing_duration", 0.2},
        {"motor_stop_duration", 0.2},
        {"land_retry_period", 0.3},
        {"command_interface", command_interface()},
        {"acceleration.source", acceleration_source()},
        {"motor_log.onboard_topic", "motor_commands"},
        {"motor_log.pwm_topic", "motor_pwm"},
      })));
  }

  void TearDown() override
  {
    bridge_.reset();
    world_.reset();
  }

  FakeWorld & world() { return *world_->node; }

  void take_off()
  {
    ASSERT_TRUE(wait_until([this]() { return world().called("takeoff"); }));
    world().set_position(0.0, 0.0, kTakeoffHeight);
    ASSERT_TRUE(wait_until([this]() { return world().takeoff_completed(); }));
  }

  void start_flying()
  {
    take_off();
    world().send_thrusts(0.6, 0.6, 0.6, 0.6);
    ASSERT_TRUE(wait_until([this]() { return !world().motor_commands().empty(); }));
  }

  // Keeps the controller's command stream alive for a while
  void stream_thrusts(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      world().send_thrusts(0.6, 0.6, 0.6, 0.6);
      std::this_thread::sleep_for(10ms);
    }
  }

  // land first (planned while the firmware holds position), then the priority is relaxed
  bool lands()
  {
    return wait_until([this]() {
      const auto calls = world().calls();
      const auto land = std::find(calls.begin(), calls.end(), "land");
      return land != calls.end() &&
        std::find(land, calls.end(), "notify_setpoints_stop") != calls.end();
    });
  }

  bool go_to(double x, double y, double z, double yaw)
  {
    auto request = std::make_shared<uav_interfaces::srv::GoTo::Request>();
    request->position.x = x;
    request->position.y = y;
    request->position.z = z;
    request->yaw = yaw;
    auto future = world().go_to_client_->async_send_request(request);
    EXPECT_EQ(future.wait_for(3s), std::future_status::ready);
    return future.get()->success;
  }

  std::unique_ptr<Spinning<FakeWorld>> world_;
  std::unique_ptr<Spinning<epas::CrazyflieBridge>> bridge_;
};

}  // namespace

TEST_F(CrazyflieBridgeTest, WaitsWithoutOdometry)
{
  world().set_publishing_odometry(false);
  start_bridge();
  world().clear_calls();  // of the bridge started before the world was set up
  std::this_thread::sleep_for(1s);
  EXPECT_FALSE(world().called("takeoff"));
  EXPECT_FALSE(world().takeoff_completed());
}

TEST_F(CrazyflieBridgeTest, WaitsWithoutMocap)
{
  world().set_publishing_mocap(false);
  start_bridge();
  world().clear_calls();  // of the bridge started before the world was set up
  std::this_thread::sleep_for(1s);
  EXPECT_FALSE(world().called("takeoff"));
}

TEST_F(CrazyflieBridgeTest, TakesOffAndReportsStatus)
{
  ASSERT_TRUE(wait_until([this]() { return world().called("takeoff"); }));
  const auto [height, duration] = world().takeoff_request();
  EXPECT_DOUBLE_EQ(height, kTakeoffHeight);
  EXPECT_NEAR(duration, 0.2, 1e-9);
  EXPECT_FALSE(world().takeoff_completed());  // still on the ground

  world().set_position(0.0, 0.0, kTakeoffHeight);
  EXPECT_TRUE(wait_until([this]() { return world().takeoff_completed(); }));
  const auto calls = world().calls();
  EXPECT_EQ(std::count(calls.begin(), calls.end(), "takeoff"), 1);
}

TEST_F(CrazyflieBridgeTest, IgnoresEarlyCommandsAndGoTo)
{
  ASSERT_TRUE(wait_until([this]() { return world().called("takeoff"); }));
  stream_thrusts(100ms);
  EXPECT_FALSE(go_to(0.0, 0.0, 1.0, 0.0));
  EXPECT_TRUE(world().motor_commands().empty());
  EXPECT_FALSE(world().called("go_to"));
}

TEST_F(CrazyflieBridgeTest, GoToCallsServerGoTo)
{
  take_off();
  EXPECT_TRUE(go_to(1.0, 0.5, 1.0, 0.3));
  ASSERT_TRUE(wait_until([this]() { return world().called("go_to"); }));
  const auto request = world().go_to_request();
  EXPECT_DOUBLE_EQ(request.goal.x, 1.0);
  EXPECT_DOUBLE_EQ(request.goal.y, 0.5);
  EXPECT_DOUBLE_EQ(request.goal.z, 1.0);
  EXPECT_FLOAT_EQ(request.yaw, 0.3f);  // radians, as cflib's go_to takes it
  EXPECT_FALSE(request.relative);
  EXPECT_NEAR(rclcpp::Duration(request.duration).seconds(), 0.2, 1e-9);
}

TEST_F(CrazyflieBridgeTest, GoToOutsideGeofenceRejected)
{
  take_off();
  EXPECT_FALSE(go_to(3.0, 0.0, 1.0, 0.0));
  EXPECT_FALSE(world().called("go_to"));
}

TEST_F(CrazyflieBridgeTest, ForwardsCommandsInCrazyflieOrder)
{
  take_off();
  world().send_thrusts(0.1, 0.2, 0.3, 0.4);
  ASSERT_TRUE(wait_until([this]() { return !world().motor_commands().empty(); }));
  const std::vector<float> expected{0.1f, 0.4f, 0.2f, 0.3f};
  EXPECT_EQ(world().motor_commands().front(), expected);
  EXPECT_EQ(world().relayed_frame(), "world");
}

TEST_F(CrazyflieBridgeTest, StopsCommandsLands)
{
  start_flying();
  stream_thrusts(200ms);
  EXPECT_FALSE(world().called("land"));  // a live stream keeps flying
  ASSERT_TRUE(lands());
  world().clear_motor_commands();
  world().send_thrusts(0.6, 0.6, 0.6, 0.6);
  std::this_thread::sleep_for(100ms);
  for (const auto & command : world().motor_commands()) {
    EXPECT_EQ(command, std::vector<float>(4, 0.0f));  // only the zeros after landing
  }
}

TEST_F(CrazyflieBridgeTest, StaleOdometryLands)
{
  start_flying();
  world().set_publishing_odometry(false);
  stream_thrusts(300ms);
  EXPECT_TRUE(lands());
}

TEST_F(CrazyflieBridgeTest, MocapLossLands)
{
  // The onboard estimate keeps coming without the mocap, but drifts
  start_flying();
  world().set_publishing_mocap(false);
  stream_thrusts(400ms);
  EXPECT_TRUE(lands());
}

TEST_F(CrazyflieBridgeTest, RetriesLandingUntilDown)
{
  // A land or notify lost on the radio is sent again while the Crazyflie is still up
  start_flying();
  ASSERT_TRUE(lands());
  EXPECT_TRUE(wait_until([this]() {
    const auto calls = world().calls();
    return std::count(calls.begin(), calls.end(), "land") >= 2 &&
      std::count(calls.begin(), calls.end(), "notify_setpoints_stop") >= 2;
  }));
}

TEST_F(CrazyflieBridgeTest, GeofenceLands)
{
  start_flying();
  world().set_position(1.5, 0.0, kTakeoffHeight);
  stream_thrusts(200ms);
  EXPECT_TRUE(lands());
}

TEST_F(CrazyflieBridgeTest, NanCommandLands)
{
  start_flying();
  world().send_thrusts(0.6, std::numeric_limits<double>::quiet_NaN(), 0.6, 0.6);
  EXPECT_TRUE(lands());
}

TEST_F(CrazyflieBridgeTest, LandServiceLands)
{
  start_flying();
  auto future =
    world().land_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_EQ(future.wait_for(3s), std::future_status::ready);
  EXPECT_TRUE(future.get()->success);
  EXPECT_TRUE(lands());
}

TEST_F(CrazyflieBridgeTest, StaysLanded)
{
  start_flying();
  ASSERT_TRUE(lands());
  world().set_position(0.0, 0.0, 0.0);
  // Zero thrust after the landing, then nothing
  ASSERT_TRUE(wait_until([this]() {
    const auto commands = world().motor_commands();
    return !commands.empty() && commands.back() == std::vector<float>(4, 0.0f);
  }));
  std::this_thread::sleep_for(400ms);
  world().clear_motor_commands();
  stream_thrusts(200ms);
  EXPECT_TRUE(world().motor_commands().empty());
  const auto calls = world().calls();
  EXPECT_EQ(std::count(calls.begin(), calls.end(), "takeoff"), 1);
}

class CrazyflieBridgeAccelerationTest : public CrazyflieBridgeTest
{
protected:
  std::string command_interface() const override { return "acceleration"; }

  void start_flying_on_wrench()
  {
    take_off();
    world().send_wrench(kHoverThrust, 0.0, 0.0, 0.0);
    ASSERT_TRUE(wait_until([this]() { return !world().acceleration_commands().empty(); }));
  }

  static constexpr double kHoverThrust = 0.031 * 9.81;
};

TEST_F(CrazyflieBridgeAccelerationTest, HoverWrenchIsZeroAcceleration)
{
  // Level and at rest (the fake odometry): no acceleration, the attitude and rates kept
  start_flying_on_wrench();
  const auto command = world().acceleration_commands().front();
  ASSERT_EQ(command.size(), 10u);
  const std::vector<float> expected{0, 0, 0, 0, 0, 0, 1, 0, 0, 0};
  for (size_t i = 0; i < command.size(); ++i) {
    EXPECT_NEAR(command[i], expected[i], 1e-5) << "element " << i;
  }
  EXPECT_TRUE(world().motor_commands().empty());
}

TEST_F(CrazyflieBridgeAccelerationTest, RollTorqueTiltsTheAccelerationToMinusY)
{
  // A +x torque (FLU) rolls about +x: the body z axis, and with it the thrust, turns to world -y
  take_off();
  world().send_wrench(kHoverThrust, 1e-4, 0.0, 0.0);
  ASSERT_TRUE(wait_until([this]() { return !world().acceleration_commands().empty(); }));
  const auto command = world().acceleration_commands().front();
  EXPECT_LT(command[1], 0.0f);          // a_y
  EXPECT_NEAR(command[0], 0.0f, 1e-5);  // a_x
  EXPECT_GT(command[3], 0.0f);          // q_x: rolled about +x
  EXPECT_GT(command[7], 0.0f);          // the predicted roll rate
}

TEST_F(CrazyflieBridgeAccelerationTest, MotorThrustsAreFlownAsTheirWrench)
{
  take_off();
  const double hover = kHoverThrust / 4.0 / (3.0e-8 * 2000.0 * 2000.0);
  world().send_thrusts(hover, hover, hover, hover);
  ASSERT_TRUE(wait_until([this]() { return !world().acceleration_commands().empty(); }));
  const auto command = world().acceleration_commands().front();
  EXPECT_NEAR(command[2], 0.0f, 1e-4);  // a_z of the weight
  EXPECT_TRUE(world().motor_commands().empty());
}

TEST_F(CrazyflieBridgeAccelerationTest, StopsCommandsLandsWithoutMotorCommands)
{
  // The stock firmware's high-level commander lands and stops the motors: no zero thrust
  start_flying_on_wrench();
  ASSERT_TRUE(lands());
  world().set_position(0.0, 0.0, 0.0);
  std::this_thread::sleep_for(500ms);
  EXPECT_TRUE(world().motor_commands().empty());
}

TEST_F(CrazyflieBridgeAccelerationTest, NanWrenchLands)
{
  start_flying_on_wrench();
  world().send_wrench(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0);
  EXPECT_TRUE(lands());
}

class CrazyflieBridgeControllerSetpointTest : public CrazyflieBridgeAccelerationTest
{
protected:
  std::string acceleration_source() const override { return "controller"; }
};

TEST_F(CrazyflieBridgeControllerSetpointTest, FliesTheControllersSetpoint)
{
  take_off();
  world().send_acceleration_setpoint(0.5, -0.25, 0.1, 0.3);
  ASSERT_TRUE(wait_until([this]() { return !world().acceleration_commands().empty(); }));
  const auto command = world().acceleration_commands().front();
  const std::vector<float> expected{0.5f, -0.25f, 0.1f, 0, 0, 0, 1, 0.3f, 0, 0};
  for (size_t i = 0; i < command.size(); ++i) {
    EXPECT_NEAR(command[i], expected[i], 1e-6) << "element " << i;
  }
}

TEST_F(CrazyflieBridgeControllerSetpointTest, IgnoresWrenchesAndLandsWithoutSetpoints)
{
  // Only setpoints fly: a controller that publishes none never takes over, so streaming
  // wrenches alone sends nothing
  take_off();
  for (int i = 0; i < 20; ++i) {
    world().send_wrench(kHoverThrust, 0.0, 0.0, 0.0);
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_TRUE(world().acceleration_commands().empty());
  // Once flying on setpoints, their stream stopping lands
  world().send_acceleration_setpoint(0.0, 0.0, 0.0);
  ASSERT_TRUE(wait_until([this]() { return !world().acceleration_commands().empty(); }));
  EXPECT_TRUE(lands());
}

TEST_F(CrazyflieBridgeControllerSetpointTest, NanSetpointLands)
{
  take_off();
  world().send_acceleration_setpoint(0.0, 0.0, 0.0);
  ASSERT_TRUE(wait_until([this]() { return !world().acceleration_commands().empty(); }));
  world().send_acceleration_setpoint(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  EXPECT_TRUE(lands());
}

class CrazyflieBridgeRateTest : public CrazyflieBridgeTest
{
protected:
  std::string command_interface() const override { return "thrust_and_rates"; }

  static constexpr double kHoverThrust = 0.031 * 9.81;
};

TEST_F(CrazyflieBridgeRateTest, FliesThrustAndRatesInFirmwareUnits)
{
  take_off();
  world().send_thrust_and_rates(kHoverThrust, 1.0, 0.5, -0.25);
  ASSERT_TRUE(wait_until([this]() { return !world().rate_commands().empty(); }));
  const auto command = world().rate_commands().front();
  ASSERT_EQ(command.size(), 4u);
  EXPECT_NEAR(command[0], 57.29578f, 1e-3);   // roll rate [deg/s]
  EXPECT_NEAR(command[1], -28.64789f, 1e-3);  // pitch rate: the firmware's sign
  EXPECT_NEAR(command[2], -14.32394f, 1e-3);  // yaw rate
  // the motor log's thrust_max (0.12 N at 65535) maps the thrust
  EXPECT_NEAR(command[3], std::round(kHoverThrust / 4.0 / 0.12 * 65535.0), 0.5);
  EXPECT_TRUE(world().acceleration_commands().empty());
  EXPECT_TRUE(world().motor_commands().empty());
}

TEST_F(CrazyflieBridgeRateTest, IgnoresWrenchesAndLandsWhenTheRatesStop)
{
  take_off();
  for (int i = 0; i < 20; ++i) {
    world().send_wrench(kHoverThrust, 0.0, 0.0, 0.0);
    world().send_thrusts(0.6, 0.6, 0.6, 0.6);
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_TRUE(world().rate_commands().empty());
  world().send_thrust_and_rates(kHoverThrust, 0.0, 0.0, 0.0);
  ASSERT_TRUE(wait_until([this]() { return !world().rate_commands().empty(); }));
  EXPECT_TRUE(lands());
}

TEST_F(CrazyflieBridgeRateTest, NanRatesLand)
{
  take_off();
  world().send_thrust_and_rates(kHoverThrust, 0.0, 0.0, 0.0);
  ASSERT_TRUE(wait_until([this]() { return !world().rate_commands().empty(); }));
  world().send_thrust_and_rates(kHoverThrust, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  EXPECT_TRUE(lands());
}

TEST_F(CrazyflieBridgeAccelerationTest, OnboardMotorLogBecomesNormalisedRotorThrusts)
{
  // ctrlMel.cmd_thrust, cmd_roll, cmd_pitch, cmd_yaw through the firmware's legacy mixing:
  // r = 500: M1 = M2 = 39500, M3 = M4 = 40500; 65535 = THRUST_MAX = the vehicle's 0.12 N
  world().send_log(false, 1000, 12.5, {40000.0f, 1000.0f, 0.0f, 0.0f});
  ASSERT_TRUE(wait_until([this]() { return !world().logged_thrusts("onboard").empty(); }));
  const auto msg = world().logged_thrusts("onboard").front();
  const std::vector<double> expected{39500.0, 40500.0, 40500.0, 39500.0};  // stack order
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(msg.thrusts[i], expected[i] / 65535.0, 1e-9) << "rotor " << i + 1;
  }
  EXPECT_EQ(msg.timestamp, 12'500'000u);  // the server's receive time [us]
}

TEST_F(CrazyflieBridgeAccelerationTest, AppliedMotorLogUsesTheBatteryVoltage)
{
  // motor.m1 ... m4 (PWM) and pm.vbat: thrust = the legacy curve of the motor voltage
  const double v = 3.8 * 40000.0 / 65535.0;
  const double thrust = -0.014830744918356092 +
    v * (0.04724465241828281 + v * (-0.01847364358025878 + v * 0.005960923942142));
  world().send_log(true, 1000, 3.0, {40000.0f, 0.0f, 0.0f, 0.0f, 3.8f});
  ASSERT_TRUE(wait_until([this]() { return !world().logged_thrusts("applied").empty(); }));
  const auto msg = world().logged_thrusts("applied").front();
  EXPECT_NEAR(msg.thrusts[0], thrust / 0.12, 1e-6);  // M1 = rotor 1
  EXPECT_DOUBLE_EQ(msg.thrusts[1], 0.0);
  EXPECT_EQ(msg.timestamp, 3'000'000u);
}

TEST_F(CrazyflieBridgeAccelerationTest, MalformedMotorLogIsIgnored)
{
  world().send_log(false, 1000, 1.0, {40000.0f, 0.0f});
  world().send_log(true, 1000, 1.0, {40000.0f, 0.0f, 0.0f, 0.0f});
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(world().logged_thrusts("onboard").empty());
  EXPECT_TRUE(world().logged_thrusts("applied").empty());
}

TEST(CrazyflieBridgeParamsTest, UnknownAccelerationSourceThrows)
{
  rclcpp::init(0, nullptr);
  EXPECT_THROW(
    epas::CrazyflieBridge(rclcpp::NodeOptions().parameter_overrides({
      {"vehicle.mass", 0.031},
      {"vehicle.gravity", 9.81},
      {"vehicle.inertia", std::vector<double>{1.66e-5, 1.66e-5, 2.93e-5}},
      {"vehicle.arm_length", 0.0325},
      {"vehicle.thrust_coefficient", 3.0e-8},
      {"vehicle.torque_coefficient", 0.00735},
      {"vehicle.max_rotor_speed", 2000.0},
      {"vehicle.motor_time_constant", 0.03},
      {"acceleration.source", "prediction"},
    })),
    std::invalid_argument);
  rclcpp::shutdown();
}

TEST(CrazyflieBridgeParamsTest, ZeroLeadTimeWithWrenchThrows)
{
  rclcpp::init(0, nullptr);
  EXPECT_THROW(
    epas::CrazyflieBridge(rclcpp::NodeOptions().parameter_overrides({
      {"vehicle.mass", 0.031},
      {"vehicle.gravity", 9.81},
      {"vehicle.inertia", std::vector<double>{1.66e-5, 1.66e-5, 2.93e-5}},
      {"vehicle.arm_length", 0.0325},
      {"vehicle.thrust_coefficient", 3.0e-8},
      {"vehicle.torque_coefficient", 0.00735},
      {"vehicle.max_rotor_speed", 2000.0},
      {"vehicle.motor_time_constant", 0.03},
      {"acceleration.source", "wrench"},
      {"acceleration.lead_time", 0.0},
    })),
    std::invalid_argument);
  rclcpp::shutdown();
}
