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

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "uav_utils/flat_output_msg.hpp"
#include "uav_utils/trajectory_utils.hpp"

namespace
{

constexpr double kMass = 2.1;
constexpr double kGravity = 9.81;

epas::trajectory_utils::FlatOutput hover_at(const Eigen::Vector3d & position, double yaw)
{
  epas::trajectory_utils::FlatOutput flat{};
  flat.position = position;
  flat.velocity.setZero();
  flat.acceleration.setZero();
  flat.jerk.setZero();
  flat.snap.setZero();
  flat.yaw = yaw;
  return flat;
}

epas::trajectory_utils::TrajectoryPoint to_point(const epas::trajectory_utils::FlatOutput & flat)
{
  const Eigen::Matrix3d inertia = Eigen::Vector3d(0.02167, 0.02167, 0.04).asDiagonal();
  return epas::trajectory_utils::trajectory_from_flat_output(flat, kMass, kGravity, inertia);
}

const Eigen::Matrix3d kInertia = Eigen::Vector3d(0.03, 0.03, 0.06).asDiagonal();

/// Aggressive horizontal circle (radius 5 m, 2.5 rad/s, about 3 g) with a swinging yaw.
epas::trajectory_utils::FlatOutput circle_at(double t, double yaw_amplitude)
{
  constexpr double kRadius = 5.0;
  constexpr double kRate = 2.5;
  const double c = std::cos(kRate * t);
  const double s = std::sin(kRate * t);
  epas::trajectory_utils::FlatOutput flat{};
  flat.timestamp = t;
  flat.position = kRadius * Eigen::Vector3d(c, s, 0.0);
  flat.velocity = kRadius * kRate * Eigen::Vector3d(-s, c, 0.0);
  flat.acceleration = -kRadius * std::pow(kRate, 2) * Eigen::Vector3d(c, s, 0.0);
  flat.jerk = kRadius * std::pow(kRate, 3) * Eigen::Vector3d(s, -c, 0.0);
  flat.snap = kRadius * std::pow(kRate, 4) * Eigen::Vector3d(c, s, 0.0);
  flat.yaw = yaw_amplitude * std::sin(t);
  flat.yaw_rate = yaw_amplitude * std::cos(t);
  flat.yaw_acceleration = -yaw_amplitude * std::sin(t);
  return flat;
}

/// Body angular velocity turning q0 into q1 within dt.
Eigen::Vector3d body_rate(const Eigen::Quaterniond & q0, const Eigen::Quaterniond & q1, double dt)
{
  const Eigen::AngleAxisd delta(q0.conjugate() * q1);
  return delta.angle() * delta.axis() / dt;
}

/// Torque that produces the angular velocity change w0 -> w1 within dt at w (Euler's equations).
Eigen::Vector3d euler_torque(
  const Eigen::Vector3d & w0, const Eigen::Vector3d & w1, const Eigen::Vector3d & w, double dt)
{
  return kInertia * (w1 - w0) / dt + w.cross(kInertia * w);
}

}  // namespace

TEST(TrajectoryUtilsTest, HoverGivesIdentityAndWeight)
{
  const auto point = to_point(hover_at({1.0, 2.0, 5.0}, 0.0));
  EXPECT_TRUE(point.position.isApprox(Eigen::Vector3d(1.0, 2.0, 5.0)));
  EXPECT_NEAR(point.orientation.angularDistance(Eigen::Quaterniond::Identity()), 0.0, 1e-12);
  EXPECT_NEAR(point.collective_thrust, kMass * kGravity, 1e-12);
  EXPECT_NEAR(point.angular_velocity.norm(), 0.0, 1e-12);
  EXPECT_NEAR(point.torque.norm(), 0.0, 1e-12);
}

TEST(TrajectoryUtilsTest, YawRotatesBodyFrame)
{
  const auto point = to_point(hover_at({0.0, 0.0, 5.0}, M_PI / 2.0));
  const Eigen::Quaterniond expected(std::cos(M_PI / 4.0), 0.0, 0.0, std::sin(M_PI / 4.0));
  EXPECT_NEAR(point.orientation.angularDistance(expected), 0.0, 1e-9);
}

TEST(TrajectoryUtilsTest, HorizontalAccelerationTiltsThrust)
{
  auto flat = hover_at({0.0, 0.0, 5.0}, 0.0);
  flat.acceleration = Eigen::Vector3d(1.0, 0.0, 0.0);
  const auto point = to_point(flat);

  EXPECT_NEAR(point.collective_thrust, kMass * std::sqrt(kGravity * kGravity + 1.0), 1e-12);
  const Eigen::Vector3d z_body = point.orientation * Eigen::Vector3d::UnitZ();
  EXPECT_TRUE(z_body.isApprox(Eigen::Vector3d(1.0, 0.0, kGravity).normalized(), 1e-12));
}

TEST(TrajectoryUtilsTest, ToMessageCopiesEveryFieldAndStampsMicroseconds)
{
  epas::trajectory_utils::FlatOutput flat{};
  flat.timestamp = 1.25;  // [s]
  flat.position = Eigen::Vector3d(1.0, 2.0, 3.0);
  flat.velocity = Eigen::Vector3d(4.0, 5.0, 6.0);
  flat.acceleration = Eigen::Vector3d(7.0, 8.0, 9.0);
  flat.jerk = Eigen::Vector3d(10.0, 11.0, 12.0);
  flat.snap = Eigen::Vector3d(13.0, 14.0, 15.0);
  flat.yaw = 0.1;
  flat.yaw_rate = 0.2;
  flat.yaw_acceleration = 0.3;
  flat.yaw_jerk = 0.4;
  flat.yaw_snap = 0.5;

  const auto msg = epas::trajectory_utils::to_message(flat);
  EXPECT_EQ(msg.timestamp, 1250000u);
  EXPECT_FLOAT_EQ(msg.x, 1.0f);
  EXPECT_FLOAT_EQ(msg.vz, 6.0f);
  EXPECT_FLOAT_EQ(msg.ay, 8.0f);
  EXPECT_FLOAT_EQ(msg.jx, 10.0f);
  EXPECT_FLOAT_EQ(msg.sz, 15.0f);
  EXPECT_FLOAT_EQ(msg.yaw, 0.1f);
  EXPECT_FLOAT_EQ(msg.yaw_rate, 0.2f);
  EXPECT_FLOAT_EQ(msg.yaw_accel, 0.3f);
  EXPECT_FLOAT_EQ(msg.yaw_jerk, 0.4f);
  EXPECT_FLOAT_EQ(msg.yaw_snap, 0.5f);
}

TEST(TrajectoryUtilsTest, RatesAndTorqueMatchTheAttitudeWithYaw)
{
  // A fixed yaw on a tilted circle needs a body z rate: the rates and the torque must be the
  // derivatives of the attitude, not only their x / y parts.
  constexpr double kDt = 1e-5;
  for (const double yaw_amplitude : {0.0, 0.8}) {
    for (const double t : {0.3, 1.1, 2.0}) {
      const auto to = [&](double time) {
        return epas::trajectory_utils::trajectory_from_flat_output(
          circle_at(time, yaw_amplitude), 1.0, kGravity, kInertia);
      };
      const auto before = to(t - kDt);
      const auto point = to(t);
      const auto after = to(t + kDt);
      const Eigen::Vector3d rate = body_rate(before.orientation, after.orientation, 2 * kDt);
      EXPECT_TRUE(point.angular_velocity.isApprox(rate, 1e-5))
        << "yaw amplitude " << yaw_amplitude << ", t " << t << ": "
        << point.angular_velocity.transpose() << " vs " << rate.transpose();
      const Eigen::Vector3d torque = euler_torque(
        before.angular_velocity, after.angular_velocity, point.angular_velocity, 2 * kDt);
      EXPECT_TRUE(point.torque.isApprox(torque, 1e-5))
        << "yaw amplitude " << yaw_amplitude << ", t " << t << ": " << point.torque.transpose()
        << " vs " << torque.transpose();
    }
  }
}

TEST(TrajectoryUtilsTest, FreeHeadingHasNoBodyZRateAndConsistentTorque)
{
  constexpr double kDt = 1e-3;
  std::vector<epas::trajectory_utils::FlatOutput> flats;
  for (int i = 0; i <= 3000; ++i) {
    flats.push_back(circle_at(i * kDt, 0.5));  // the yaw only sets the initial heading
  }
  const auto points =
    epas::trajectory_utils::trajectory_without_yaw_rate(flats, 1.0, kGravity, kInertia);
  ASSERT_EQ(points.size(), flats.size());
  EXPECT_NEAR(
    epas::trajectory_utils::trajectory_from_flat_output(flats[0], 1.0, kGravity, kInertia)
      .orientation.angularDistance(points[0].orientation),
    0.0, 1e-12);
  for (size_t i = 1; i + 1 < points.size(); i += 250) {
    const auto & point = points[i];
    EXPECT_EQ(point.angular_velocity.z(), 0.0);
    const Eigen::Vector3d z_b = point.orientation * Eigen::Vector3d::UnitZ();
    EXPECT_TRUE(
      z_b.isApprox((flats[i].acceleration + Eigen::Vector3d(0, 0, kGravity)).normalized()));
    const Eigen::Vector3d rate =
      body_rate(points[i - 1].orientation, points[i + 1].orientation, 2 * kDt);
    EXPECT_LT((point.angular_velocity - rate).norm(), 1e-4 * point.angular_velocity.norm());
    const Eigen::Vector3d torque = euler_torque(
      points[i - 1].angular_velocity, points[i + 1].angular_velocity, point.angular_velocity,
      2 * kDt);
    EXPECT_LT((point.torque - torque).norm(), 1e-3 * point.torque.norm());
    EXPECT_GE(point.orientation.dot(points[i - 1].orientation), 0.0);  // continuous sign
  }
}
