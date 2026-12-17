"""Simulated motion capture: Gazebo's true pose -> the topics of mocap_ros' mocap_pipeline.

Like the arena's, it sees one marker 2.5 cm above the drone's centre: a position, no attitude.
Also publishes the truth, stamped with the simulation's time, on /sim/ground_truth. Your controller
must not use it.
"""

import argparse

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose, PoseArray
from gz.msgs10.odometry_pb2 import Odometry as GzOdometry
from gz.transport13 import Node as GzNode
from motion_capture_tracking_interfaces.msg import NamedPose, NamedPoseArray
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cf_lab.api import State
from cf_lab.radio_link import DelayLine

RATE_HZ = 100.0
MARKER = np.array([0.0, 0.0, 0.025])  # [m] body frame, as cf_autonomy's motion_capture.yaml
DROPOUT_PERIOD = 5.0  # [s]


class MocapSim(Node):
    def __init__(self, noise, latency, dropout):
        super().__init__('mocap_sim')
        self._noise, self._dropout = noise, dropout
        self._line = DelayLine(latency, 0.0)
        self._rng = np.random.default_rng()
        self._truth = None
        self._start = self._now()
        self._named = self.create_publisher(
            NamedPoseArray, '/mocap/named_poses', qos_profile_sensor_data)
        self._poses = self.create_publisher(PoseArray, '/mocap/poses', qos_profile_sensor_data)
        self._ground_truth = self.create_publisher(Odometry, '/sim/ground_truth', 10)
        self._gz = GzNode()
        self._gz.subscribe(GzOdometry, '/cf_0/ground_truth', self._on_truth)
        self.create_timer(1.0 / RATE_HZ, self._capture)
        self.create_timer(0.001, self._publish_due)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_truth(self, message):
        self._truth = message

    def _capture(self):
        if self._truth is None:
            return
        p, q = self._truth.pose.position, self._truth.pose.orientation
        truth = Odometry()
        sim_time = self._truth.header.stamp  # shows whether the simulation keeps up
        truth.header.stamp = Time(sec=sim_time.sec, nanosec=sim_time.nsec)
        truth.header.frame_id = 'world'
        pose = truth.pose.pose
        pose.position.x, pose.position.y, pose.position.z = p.x, p.y, p.z
        pose.orientation.w, pose.orientation.x = q.w, q.x
        pose.orientation.y, pose.orientation.z = q.y, q.z
        self._ground_truth.publish(truth)

        now = self._now()
        if (now - self._start) % DROPOUT_PERIOD < self._dropout:
            return
        state = State(np.array([p.x, p.y, p.z]), None, np.array([q.w, q.x, q.y, q.z]), None)
        marker = state.position + state.rotation @ MARKER + self._rng.normal(0, self._noise, 3)
        self._line.push(now, marker)

    def _publish_due(self):
        for marker in self._line.pop_due(self._now()):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = marker.tolist()
            named, poses = NamedPoseArray(), PoseArray()
            named.header.stamp = poses.header.stamp = self.get_clock().now().to_msg()
            named.header.frame_id = poses.header.frame_id = 'world'
            named.poses = [NamedPose(name='obj_0', pose=pose)]
            poses.poses = [pose]
            self._named.publish(named)
            self._poses.publish(poses)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--noise', type=float, required=True)
    parser.add_argument('--latency', type=float, required=True)
    parser.add_argument('--dropout', type=float, required=True)
    args = parser.parse_args()
    rclpy.init()
    rclpy.spin(MocapSim(args.noise, args.latency, args.dropout))
