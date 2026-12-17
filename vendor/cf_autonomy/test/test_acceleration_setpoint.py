"""Tests of the full-state setpoints of acceleration commands.

Run from cf_autonomy/: python3 -m unittest discover -s test
"""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from cf_autonomy.acceleration_setpoint import (  # noqa: E402
    ACCELERATION_LIMIT,
    full_state_setpoint,
    parse_acceleration_command,
)
from cf_autonomy.crazyflie_odometry import CrazyflieState  # noqa: E402

LEVEL = [0.0, 0.0, 0.0, 1.0]


def state(position=(0.0, 0.0, 1.0), velocity=(0.0, 0.0, 0.0)):
    return CrazyflieState(position, velocity, (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))


class ParseTest(unittest.TestCase):
    def test_layout(self):
        command = parse_acceleration_command([1, 2, 3, 0, 0, 0, 2, 7, 8, 9])
        self.assertEqual(command.acceleration, (1.0, 2.0, 3.0))
        self.assertEqual(command.quaternion, (0.0, 0.0, 0.0, 1.0))  # normalised
        self.assertEqual(command.angular_velocity, (7.0, 8.0, 9.0))

    def test_rejects_a_wrong_size_or_non_finite_values(self):
        self.assertIsNone(parse_acceleration_command([0.0] * 9))
        self.assertIsNone(parse_acceleration_command([math.nan] + [0.0] * 5 + [1.0] + [0.0] * 3))
        self.assertIsNone(parse_acceleration_command([0.0] * 10))  # no attitude


class SetpointTest(unittest.TestCase):
    def test_passes_acceleration_attitude_and_rates(self):
        command = parse_acceleration_command([0.5, -0.2, 0.1, *LEVEL, 0.3, -0.4, 0.05])
        setpoint = full_state_setpoint(command, state(), 0.0)
        self.assertEqual(setpoint.acceleration, [0.5, -0.2, 0.1])
        self.assertEqual(setpoint.orientation, LEVEL)
        rates = (setpoint.roll_rate, setpoint.pitch_rate, setpoint.yaw_rate)
        self.assertEqual(rates, (0.3, -0.4, 0.05))

    def test_position_and_velocity_follow_the_estimate_over_the_lead(self):
        command = parse_acceleration_command([1.0, 0.0, -2.0, *LEVEL, 0.0, 0.0, 0.0])
        setpoint = full_state_setpoint(command, state((1.0, 2.0, 1.0), (0.5, 0.0, 0.0)), 0.1)
        for actual, expected in zip(setpoint.position, (1.0 + 0.05 + 0.005, 2.0, 1.0 - 0.01)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(setpoint.velocity, (0.6, 0.0, -0.2)):
            self.assertAlmostEqual(actual, expected)

    def test_hover_keeps_the_estimate(self):
        command = parse_acceleration_command([0.0, 0.0, 0.0, *LEVEL, 0.0, 0.0, 0.0])
        setpoint = full_state_setpoint(command, state((0.3, -0.1, 1.2)), 0.03)
        self.assertEqual(setpoint.position, [0.3, -0.1, 1.2])
        self.assertEqual(setpoint.velocity, [0.0, 0.0, 0.0])

    def test_values_fit_the_packet(self):
        command = parse_acceleration_command([100.0, -100.0, 0.0, *LEVEL, 50.0, 0.0, -50.0])
        setpoint = full_state_setpoint(command, state(), 0.0)
        self.assertEqual(setpoint.acceleration[:2], [ACCELERATION_LIMIT, -ACCELERATION_LIMIT])
        self.assertEqual((setpoint.roll_rate, setpoint.yaw_rate), (32.0, -32.0))


if __name__ == '__main__':
    unittest.main()
