"""Your thrust and torque (or motor thrusts) -> setpoint of the Crazyflie's onboard controller.

Motor commands over the radio arrive too late to stabilise the attitude (two crashes in the arena,
2026-10-30), so the onboard controller keeps that job. It is told where your command would take the
drone: the attitude after `lead_time` under your torque, and your thrust along it.

cf_bridge flies these setpoints with `acceleration.source: controller`, the interface of the
lab's arena flights. Its own conversion (`source: wrench`) also sends the predicted body rates;
they contain the measured ones, which feeds the rates back over the radio and makes a heavy drone
oscillate (docs/calibration.md). Here `rate_feedforward` scales them.
"""

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from uav_interfaces.msg import AccelerationSetpoint, ThrustAndTorque
from uav_interfaces.msg import MotorThrusts as MotorThrustsMsg

from cf_lab import ros_io
from cf_lab.api import MotorThrusts, quaternion_product, rotate_z

MAX_TILT_STEP = np.radians(40.0)  # the predicted rotation is limited to this


def setpoint(command, state, vehicle, lead_time, rate_feedforward):
    """Return (world acceleration without gravity, quaternion (w, x, y, z), body rates)."""
    # Real motors saturate: so does the command
    motors = np.clip(command.as_motor_thrusts(vehicle).thrusts, 0.0, vehicle.max_motor_thrust)
    wrench = MotorThrusts(motors).as_wrench(vehicle)

    angular_acceleration = wrench.torque / vehicle.inertia
    turn = state.angular_velocity * lead_time + 0.5 * angular_acceleration * lead_time**2
    angle = np.linalg.norm(turn)
    if angle > MAX_TILT_STEP:
        turn, angle = turn * MAX_TILT_STEP / angle, MAX_TILT_STEP
    # sinc keeps this exact for small angles
    step = np.array([np.cos(angle / 2), *(0.5 * np.sinc(angle / (2 * np.pi)) * turn)])
    attitude = quaternion_product(state.quaternion, step)
    acceleration = wrench.thrust / vehicle.mass * rotate_z(attitude)
    acceleration[2] -= vehicle.gravity
    rates = rate_feedforward * (state.angular_velocity + angular_acceleration * lead_time)
    return acceleration, attitude, rates


class Converter(Node):
    def __init__(self):
        super().__init__('setpoint_converter')
        self._vehicle = ros_io.vehicle_from_parameters(self)
        self._lead_time = self.declare_parameter('lead_time', 0.08).value
        self._rate_feedforward = self.declare_parameter('rate_feedforward', 0.0).value
        self._state = None
        self._publisher = self.create_publisher(
            AccelerationSetpoint, 'uav_control/acceleration_setpoint', 10)
        self.create_subscription(
            Odometry, 'uav_control/odometry', self._on_odometry, qos_profile_sensor_data)
        self.create_subscription(
            ThrustAndTorque, 'uav_control/thrust_and_torque', self._on_wrench, 10)
        self.create_subscription(
            MotorThrustsMsg, 'uav_control/motor_thrusts', self._on_motors, 10)

    def _on_odometry(self, msg):
        self._state = ros_io.state_from_odometry(msg)

    def _on_wrench(self, msg):
        self._convert(ros_io.wrench_from_msg(msg), msg.timestamp)

    def _on_motors(self, msg):
        self._convert(ros_io.motor_thrusts_from_msg(msg, self._vehicle), msg.timestamp)

    def _convert(self, command, timestamp):
        if self._state is None:
            return
        # Not finite stays not finite: cf_bridge then lands the drone
        acceleration, attitude, rates = setpoint(
            command, self._state, self._vehicle, self._lead_time, self._rate_feedforward)
        msg = AccelerationSetpoint(timestamp=timestamp)
        a, q, w = msg.acceleration, msg.orientation, msg.angular_velocity
        a.x, a.y, a.z = acceleration.tolist()
        q.w, q.x, q.y, q.z = attitude.tolist()
        w.x, w.y, w.z = rates.tolist()
        self._publisher.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(Converter())
