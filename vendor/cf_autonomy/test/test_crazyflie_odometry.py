"""Tests of the decoding of the Crazyflie's compressed state estimate.

Run from cf_autonomy/: python3 -m unittest discover -s test
"""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from cf_autonomy.crazyflie_odometry import decode_state, decompress_quaternion  # noqa: E402

SQRT1_2 = math.sqrt(0.5)


def compress_quaternion(q):
    """Python port of the firmware's quatcompress() (src/modules/interface/quatcompress.h)."""
    i_largest = max(range(4), key=lambda i: abs(q[i]))
    negate = q[i_largest] < 0
    packed = i_largest
    for i in range(4):
        if i != i_largest:
            negbit = int((q[i] < 0) != negate)
            magnitude = int(511 * (abs(q[i]) / SQRT1_2) + 0.5)
            packed = (packed << 10) | (negbit << 9) | magnitude
    return packed


def quaternion_from_euler(roll, pitch, yaw):
    """(x, y, z, w) of the ZYX Euler angles."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def same_rotation(q1, q2, tolerance):
    """Quaternions q and -q are the same rotation."""
    dot = abs(sum(a * b for a, b in zip(q1, q2)))
    return 1.0 - dot < tolerance


class TestDecompressQuaternion(unittest.TestCase):
    def check_round_trip(self, q):
        decoded = decompress_quaternion(compress_quaternion(q))
        self.assertTrue(same_rotation(decoded, q, 1e-3), f'{q} decoded as {decoded}')

    def test_identity(self):
        self.check_round_trip((0.0, 0.0, 0.0, 1.0))

    def test_yaw_90_degrees(self):
        self.check_round_trip(quaternion_from_euler(0.0, 0.0, math.pi / 2))

    def test_roll_and_pitch(self):
        self.check_round_trip(quaternion_from_euler(math.radians(30), math.radians(20), 0.0))

    def test_negative_w(self):
        x, y, z, w = quaternion_from_euler(0.3, -0.2, 2.5)
        self.check_round_trip((-x, -y, -z, -w))

    def test_largest_component_not_w(self):
        self.check_round_trip(quaternion_from_euler(0.0, 0.0, 3.0))

    def test_unit_norm(self):
        q = decompress_quaternion(compress_quaternion(quaternion_from_euler(0.4, 0.1, -1.0)))
        self.assertAlmostEqual(sum(c * c for c in q), 1.0, places=6)


class TestDecodeState(unittest.TestCase):
    def values(self, **overrides):
        values = {
            'stateEstimateZ.x': 1234,
            'stateEstimateZ.y': -500,
            'stateEstimateZ.z': 1000,
            'stateEstimateZ.vx': 250,
            'stateEstimateZ.vy': -100,
            'stateEstimateZ.vz': 0,
            'stateEstimateZ.quat': compress_quaternion((0.0, 0.0, 0.0, 1.0)),
            'stateEstimateZ.rateRoll': -500,
            'stateEstimateZ.ratePitch': 0,
            'stateEstimateZ.rateYaw': 1000,
        }
        values.update({f'stateEstimateZ.{k}': v for k, v in overrides.items()})
        return values

    def test_position_millimetres_to_metres(self):
        self.assertEqual(decode_state(self.values()).position, (1.234, -0.5, 1.0))

    def test_velocity_millimetres_per_second_to_metres_per_second(self):
        self.assertEqual(decode_state(self.values()).velocity, (0.25, -0.1, 0.0))

    def test_rates_milliradians_to_radians(self):
        state = decode_state(self.values())
        self.assertEqual(state.angular_velocity[0], -0.5)
        self.assertEqual(state.angular_velocity[2], 1.0)

    def test_pitch_rate_sign_is_undone(self):
        # The firmware logs ratePitch = -gyro.y; the body (FLU) rate about y is +gyro.y
        self.assertEqual(decode_state(self.values(ratePitch=-500)).angular_velocity[1], 0.5)

    def test_quaternion(self):
        q = quaternion_from_euler(0.1, 0.2, 0.3)
        state = decode_state(self.values(quat=compress_quaternion(q)))
        self.assertTrue(same_rotation(state.quaternion, q, 1e-3))


if __name__ == '__main__':
    unittest.main()
