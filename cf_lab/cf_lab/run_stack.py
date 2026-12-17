"""Runs a student Stack as a ROS 2 node: odometry in, thrust + torque or motor thrusts out.

It ends after the stack's duration, or with an error when the stack fails; the bridge then lands
the drone, because the commands stop.
"""

import json
import pathlib
import sys
import time
import traceback

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from uav_interfaces.msg import MotorThrusts as MotorThrustsMsg
from uav_interfaces.msg import ThrustAndTorque

from cf_lab import ros_io
from cf_lab.api import load_stack, MotorThrusts, Vehicle, Wrench


class StackRunner(Node):
    def __init__(self, stack, vehicle):
        super().__init__('student_stack')
        self._stack, self._vehicle = stack, vehicle
        self._state = None
        self._start = None
        self.control_times = []
        self.done = False
        self._reference_pub = self.create_publisher(Odometry, 'uav_control/reference', 10)
        self._wrench_pub = self.create_publisher(
            ThrustAndTorque, 'uav_control/thrust_and_torque', 10)
        self._motors_pub = self.create_publisher(MotorThrustsMsg, 'uav_control/motor_thrusts', 10)
        self.create_subscription(
            Odometry, 'uav_control/odometry', self._on_odometry, qos_profile_sensor_data)
        self.create_timer(1.0 / stack.rate_hz, self._step)

    def _on_odometry(self, msg):
        self._state = ros_io.state_from_odometry(msg)

    def _step(self):
        # Fly only once the bridge listens: otherwise the first commands are lost
        if self._state is None or self._wrench_pub.get_subscription_count() == 0:
            return
        now = time.monotonic()
        if self._start is None:
            self._start = now
        t = now - self._start
        if t > self._stack.duration:
            self.done = True
            return
        reference = self._stack.reference(t)
        before = time.perf_counter()
        command = self._stack.control(t, self._state)
        self.control_times.append(time.perf_counter() - before)

        clock = self.get_clock().now()
        stamp_us = clock.nanoseconds // 1000
        if isinstance(command, MotorThrusts):
            self._require_finite(command.thrusts)
            self._motors_pub.publish(ros_io.motor_thrusts_msg(command, self._vehicle, stamp_us))
        elif isinstance(command, Wrench):
            self._require_finite([command.thrust, *command.torque])
            self._wrench_pub.publish(ros_io.wrench_msg(command, stamp_us))
        else:
            raise TypeError(f'control() must return Wrench or MotorThrusts, got {type(command)}')
        self._reference_pub.publish(ros_io.reference_msg(reference, clock.to_msg()))

    @staticmethod
    def _require_finite(values):
        if np.shape(values) != (4,) or not np.isfinite(np.asarray(values, dtype=float)).all():
            raise ValueError(f'control() returned {values}: expected 4 finite values')


def main():
    spec, vehicle_file, timing_file = sys.argv[1:4]
    vehicle = Vehicle.load(vehicle_file)
    rclpy.init()
    runner = StackRunner(load_stack(spec, vehicle), vehicle)
    failed = False
    try:
        while not runner.done:
            rclpy.spin_once(runner)
    except Exception:  # student code: anything can happen; stopping the commands lands the drone
        traceback.print_exc()
        failed = True
    if runner.control_times:
        pathlib.Path(timing_file).write_text(json.dumps({
            'p99': float(np.percentile(runner.control_times, 99)),
            'max': float(np.max(runner.control_times))}))
    sys.exit(1 if failed else 0)
