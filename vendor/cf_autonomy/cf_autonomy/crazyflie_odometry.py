"""Decoding of the Crazyflie's compressed state estimate (log group stateEstimateZ).

All the state a host-side controller needs fits into one log packet (22 bytes) this way.
No ROS here, so it can be tested on its own.
"""

from dataclasses import dataclass
import math

# Log variables of the odometry block, in this order
ODOMETRY_LOG_VARIABLES = [
    f'stateEstimateZ.{name}'
    for name in ('x', 'y', 'z', 'vx', 'vy', 'vz', 'quat', 'rateRoll', 'ratePitch', 'rateYaw')
]

_MAGNITUDE_MASK = (1 << 9) - 1


@dataclass
class CrazyflieState:
    position: tuple  # world frame [m]
    velocity: tuple  # world frame [m/s]
    quaternion: tuple  # body to world (x, y, z, w)
    angular_velocity: tuple  # body frame (FLU) [rad/s]


def decompress_quaternion(packed):
    """Return (x, y, z, w) of a quaternion packed by the firmware's quatcompress().

    The two top bits hold the index of the largest component; each of the other three is a sign
    bit and a 9-bit magnitude scaled to 1/sqrt(2). The largest one follows from the unit norm.
    """
    largest = packed >> 30
    q = [0.0] * 4
    sum_squares = 0.0
    for i in reversed(range(4)):
        if i == largest:
            continue
        magnitude = math.sqrt(0.5) * (packed & _MAGNITUDE_MASK) / _MAGNITUDE_MASK
        negative = (packed >> 9) & 1
        packed >>= 10
        q[i] = -magnitude if negative else magnitude
        sum_squares += q[i] ** 2
    q[largest] = math.sqrt(max(0.0, 1.0 - sum_squares))
    return tuple(q)


def decode_state(values):
    """Return the CrazyflieState of a dict {log variable name: raw value} of the odometry block."""

    def scaled(names, scale):
        return tuple(values[f'stateEstimateZ.{name}'] / scale for name in names)

    roll_rate, pitch_rate, yaw_rate = scaled(('rateRoll', 'ratePitch', 'rateYaw'), 1000.0)
    return CrazyflieState(
        position=scaled(('x', 'y', 'z'), 1000.0),
        velocity=scaled(('vx', 'vy', 'vz'), 1000.0),
        quaternion=decompress_quaternion(int(values['stateEstimateZ.quat'])),
        # The firmware logs the pitch rate negated (ratePitch = -gyro.y)
        angular_velocity=(roll_rate, -pitch_rate, yaw_rate),
    )
