"""Watches a flight: records it for the report, requests go_to / landing, detects a crash."""

from crazyflie_interfaces.msg import Status
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Empty, Trigger
from uav_interfaces.msg import MotorThrusts as MotorThrustsMsg
from uav_interfaces.msg import TakeoffStatus, ThrustAndTorque
from uav_interfaces.srv import GoTo

from cf_lab import metrics, ros_io

MAX_TILT = np.radians(75.0)
FLOOR = 0.1  # [m] no trajectory comes this low (limits.yaml: min_height)


class Monitor(Node):
    """All times are this node's receive times [s] since its start."""

    def __init__(self, vehicle):
        super().__init__('flight_monitor')
        self._vehicle = vehicle
        self._start = self.get_clock().now()
        self.odometry = []  # t, x, y, z, vx, vy, vz, qw, qx, qy, qz
        self.reference = []  # t, x, y, z
        self.truth = []  # t, x, y, z, simulation time [s]
        self.commands = []  # t, M1 ... M4 [N] as asked by the controller
        self.setpoints = []  # t, then cmd_acceleration's 10 values
        self.state = None
        self.mocap_time = None
        self.battery = None
        self.taken_off = False
        self.armed = False  # a crash while armed stops the motors
        self.stack_flies = False  # only then references and commands count
        self.crash = None  # what happened

        sensor = qos_profile_sensor_data
        self.create_subscription(Odometry, 'cf_1/odometry', self._on_odometry, sensor)
        self.create_subscription(PoseArray, 'mocap/poses', self._on_mocap, sensor)
        self.create_subscription(Status, 'cf_1/status', self._on_status, sensor)
        self.create_subscription(Odometry, 'uav_control/reference', self._on_reference, 10)
        self.create_subscription(Odometry, 'sim/ground_truth', self._on_truth, 10)
        self.create_subscription(
            ThrustAndTorque, 'uav_control/thrust_and_torque', self._on_wrench, 10)
        self.create_subscription(MotorThrustsMsg, 'uav_control/motor_thrusts', self._on_motors, 10)
        self.create_subscription(Float32MultiArray, 'cf_1/cmd_acceleration', self._on_setpoint, 10)
        self.create_subscription(TakeoffStatus, 'uav_control/takeoff_status', self._on_takeoff, 10)
        self._go_to = self.create_client(GoTo, 'uav_control/go_to')
        self._land = self.create_client(Trigger, 'uav_control/land')
        self._emergency = self.create_client(Empty, 'cf_1/emergency')

    def now(self):
        return (self.get_clock().now() - self._start).nanoseconds * 1e-9

    # Callbacks

    def _on_odometry(self, msg):
        self.state = s = ros_io.state_from_odometry(msg)
        self.odometry.append([self.now(), *s.position, *s.velocity, *s.quaternion])
        if self.armed and not self.crash:
            if metrics.tilt(s.quaternion) > MAX_TILT:
                self.crash = 'the drone flipped'
            elif self.stack_flies and s.position[2] < FLOOR:
                self.crash = 'the drone fell to the floor'
            if self.crash:
                self.emergency()

    def _on_mocap(self, msg):
        self.mocap_time = self.now()

    def _on_status(self, msg):
        self.battery = msg.battery_voltage

    def _on_reference(self, msg):
        p = msg.pose.pose.position
        if self.stack_flies:
            self.reference.append([self.now(), p.x, p.y, p.z])

    def _on_truth(self, msg):
        p = msg.pose.pose.position
        stamp = msg.header.stamp
        self.truth.append([self.now(), p.x, p.y, p.z, stamp.sec + stamp.nanosec * 1e-9])

    def _on_wrench(self, msg):
        self._record_command(ros_io.wrench_from_msg(msg).as_motor_thrusts(self._vehicle))

    def _on_motors(self, msg):
        self._record_command(ros_io.motor_thrusts_from_msg(msg, self._vehicle))

    def _record_command(self, motors):
        if self.stack_flies:
            self.commands.append([self.now(), *motors.thrusts])

    def _on_setpoint(self, msg):
        self.setpoints.append([self.now(), *msg.data])

    def _on_takeoff(self, msg):
        self.taken_off = self.taken_off or msg.takeoff_completed

    # Requests (answers are not awaited: the flight shows the effect)

    def go_to(self, position):
        request = GoTo.Request()
        request.position.x, request.position.y, request.position.z = (float(v) for v in position)
        self._go_to.call_async(request)

    def land(self):
        self._land.call_async(Trigger.Request())

    def emergency(self):
        """Stop the motors at once; the drone falls."""
        for _ in range(3):  # the radio may lose one
            self._emergency.call_async(Empty.Request())

    # State

    def ready(self):
        """Odometry and motion capture arrive."""
        fresh = self.now() - 0.3
        return (bool(self.odometry) and self.odometry[-1][0] > fresh
                and (self.mocap_time or 0) > fresh)

    def odometry_rate(self, window=2.0):
        since = self.now() - window
        return sum(row[0] > since for row in self.odometry[-1000:]) / window

    def settled(self, goal, duration=2.0):
        """At the goal and slow for `duration` [s]."""
        rows = np.array(self.odometry[-int(duration * 100):])
        return (
            len(rows) >= duration * 80
            and np.linalg.norm(rows[:, 1:4] - goal, axis=1).max() < 0.08
            and np.linalg.norm(rows[:, 4:7], axis=1).max() < 0.15)
