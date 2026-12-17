"""ROS messages <-> the student API."""

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.parameter import Parameter
from uav_interfaces.msg import MotorThrusts as MotorThrustsMsg
from uav_interfaces.msg import ThrustAndTorque

from cf_lab.api import MotorThrusts, State, Vehicle, Wrench

# uav_interfaces' rotors: front-right, rear-left, front-left, rear-right = M1, M3, M4, M2
ROTORS = [0, 2, 3, 1]


def vehicle_from_parameters(node):
    """Return the Vehicle of a node started with --params-file config/vehicle.yaml."""
    names = Vehicle.__dataclass_fields__
    types = {'inertia': Parameter.Type.DOUBLE_ARRAY}
    values = {
        name: node.declare_parameter(
            f'vehicle.{name}', types.get(name, Parameter.Type.DOUBLE)).value for name in names}
    return Vehicle(**{**values, 'inertia': np.array(values['inertia'])})


def state_from_odometry(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    v, w = msg.twist.twist.linear, msg.twist.twist.angular
    return State(
        np.array([p.x, p.y, p.z]), np.array([v.x, v.y, v.z]),
        np.array([q.w, q.x, q.y, q.z]), np.array([w.x, w.y, w.z]))


def motor_thrusts_msg(command, vehicle, stamp_us):
    msg = MotorThrustsMsg(timestamp=stamp_us)
    thrusts = np.asarray(command.thrusts, dtype=float) / vehicle.max_motor_thrust
    msg.thrusts = thrusts[ROTORS].tolist()
    return msg


def motor_thrusts_from_msg(msg, vehicle):
    thrusts = np.empty(4)
    thrusts[ROTORS] = np.array(msg.thrusts) * vehicle.max_motor_thrust
    return MotorThrusts(thrusts)


def wrench_msg(command, stamp_us):
    msg = ThrustAndTorque(timestamp=stamp_us, collective_thrust=float(command.thrust))
    msg.torque.x, msg.torque.y, msg.torque.z = (float(v) for v in command.torque)
    return msg


def wrench_from_msg(msg):
    return Wrench(msg.collective_thrust, np.array([msg.torque.x, msg.torque.y, msg.torque.z]))


def reference_msg(reference, stamp):
    msg = Odometry()
    msg.header.stamp = stamp
    msg.header.frame_id = 'world'
    p, v = msg.pose.pose.position, msg.twist.twist.linear
    p.x, p.y, p.z = (float(x) for x in reference.position)
    v.x, v.y, v.z = (float(x) for x in reference.velocity)
    msg.pose.pose.orientation.w = float(np.cos(reference.yaw / 2))
    msg.pose.pose.orientation.z = float(np.sin(reference.yaw / 2))
    return msg
