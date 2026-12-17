"""What student code uses: the state it gets, the commands it returns, the base class of a stack.

Frames: world = ENU-like, z up, origin on the arena floor. Body = FLU (x forward, y left, z up).
SI units everywhere. No ROS here.
"""

from dataclasses import dataclass, field
import importlib
import pathlib

import numpy as np
import yaml


@dataclass(frozen=True)
class Vehicle:
    """Parameters of config/vehicle.yaml."""

    mass: float
    gravity: float
    inertia: np.ndarray  # (3,) Ixx, Iyy, Izz
    arm_length: float
    thrust_coefficient: float
    torque_coefficient: float
    max_rotor_speed: float
    motor_time_constant: float

    @property
    def max_motor_thrust(self):
        return self.thrust_coefficient * self.max_rotor_speed**2

    @property
    def hover_thrust(self):
        return self.mass * self.gravity

    @classmethod
    def load(cls, path):
        values = yaml.safe_load(pathlib.Path(path).read_text())['/**']['ros__parameters']['vehicle']
        return cls(**{**values, 'inertia': np.array(values['inertia'], dtype=float)})


@dataclass(frozen=True)
class State:
    """The Crazyflie's onboard estimate."""

    position: np.ndarray  # world [m]
    velocity: np.ndarray  # world [m/s]
    quaternion: np.ndarray  # body to world, (w, x, y, z)
    angular_velocity: np.ndarray  # body [rad/s]

    @property
    def rotation(self):
        """Rotation matrix, body to world."""
        w, x, y, z = self.quaternion / np.linalg.norm(self.quaternion)
        return np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ])


def quaternion_product(a, b):
    """Return a * b of quaternions (w, x, y, z)."""
    w, v = a[0], np.asarray(a[1:])
    vector = w * np.asarray(b[1:]) + b[0] * v + np.cross(v, b[1:])
    return np.array([w * b[0] - v @ b[1:], *vector])


def rotate_z(quaternion):
    """Return the body z axis in the world frame."""
    w, x, y, z = quaternion / np.linalg.norm(quaternion)
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


@dataclass(frozen=True)
class Reference:
    """A point of the trajectory at one time."""

    position: np.ndarray
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    acceleration: np.ndarray = field(default_factory=lambda: np.zeros(3))
    yaw: float = 0.0


@dataclass(frozen=True)
class Wrench:
    """Collective thrust [N] and body torque [N m]."""

    thrust: float
    torque: np.ndarray  # (3,) about body x, y, z

    def as_wrench(self, vehicle):
        return self

    def as_motor_thrusts(self, vehicle):
        wrench = np.array([self.thrust, *self.torque], dtype=float)
        return MotorThrusts(np.linalg.solve(mixer(vehicle), wrench))


@dataclass(frozen=True)
class MotorThrusts:
    """Thrust of each motor [N], in the Crazyflie's order.

    M1 front-right, M2 rear-right, M3 rear-left, M4 front-left.
    """

    thrusts: np.ndarray  # (4,)

    def as_wrench(self, vehicle):
        wrench = mixer(vehicle) @ np.asarray(self.thrusts, dtype=float)
        return Wrench(float(wrench[0]), wrench[1:])

    def as_motor_thrusts(self, vehicle):
        return self


def mixer(vehicle):
    """Return the matrix from motor thrusts (M1 ... M4) to [thrust, torque x, y, z]."""
    arm, drag = vehicle.arm_length, vehicle.torque_coefficient
    return np.array([
        [1.0, 1.0, 1.0, 1.0],
        [-arm, -arm, arm, arm],  # left motors (M3, M4) roll right side down
        [-arm, arm, arm, -arm],  # rear motors (M2, M3) pitch the nose down
        [-drag, drag, -drag, drag],  # M1, M3 turn counter-clockwise, M2, M4 clockwise
    ])


class Stack:
    """Your planner and controller. Subclass it in student_stack/my_stack.py."""

    rate_hz = 100.0  # how often control() is called
    duration = 10.0  # [s] the drone lands afterwards

    def __init__(self, vehicle):
        self.vehicle = vehicle

    def reference(self, t):
        """Return the Reference at time t [s], 0 <= t <= duration."""
        raise NotImplementedError

    def control(self, t, state):
        """Return a Wrench or MotorThrusts for the State at time t [s]."""
        raise NotImplementedError


def load_stack(spec, vehicle):
    """Create the stack of 'package.module:Class'."""
    module, _, name = spec.partition(':')
    if not name:
        raise ValueError(f"--stack must look like 'package.module:Class', got '{spec}'")
    return getattr(importlib.import_module(module), name)(vehicle)
