"""Needs ROS: runs in the container (./cf test)."""

import pathlib
import sys

import numpy as np
import pytest

LAB = pathlib.Path(__file__).parents[2]
sys.path.insert(0, str(LAB / 'cf_lab'))

from cf_lab.api import MotorThrusts, State, Vehicle, Wrench  # noqa: E402
from cf_lab.converter import setpoint  # noqa: E402
from cf_lab.ros_io import motor_thrusts_from_msg, motor_thrusts_msg  # noqa: E402

VEHICLE = Vehicle.load(LAB / 'config/vehicle.yaml')
LEVEL = np.array([1.0, 0.0, 0.0, 0.0])


def convert(torque=(0, 0, 0), thrust=VEHICLE.hover_thrust, rates=(0, 0, 0), quaternion=LEVEL):
    state = State(np.zeros(3), np.zeros(3), quaternion, np.array(rates, dtype=float))
    return setpoint(Wrench(thrust, np.array(torque, dtype=float)), state, VEHICLE, 0.08, 0.0)


def test_hover():
    acceleration, attitude, rates = convert()
    np.testing.assert_allclose(acceleration, 0, atol=1e-9)
    np.testing.assert_allclose(attitude, LEVEL)
    np.testing.assert_allclose(rates, 0)


def test_torque_turns_the_acceleration():
    assert convert(torque=(1e-4, 0, 0))[0][1] < -0.1  # right side down: to -y
    assert convert(torque=(0, 1e-4, 0))[0][0] > 0.1  # nose down: to +x


def test_saturates_like_the_motors():
    acceleration, _, _ = convert(thrust=10.0)
    assert acceleration[2] == pytest.approx(0.48 / VEHICLE.mass - VEHICLE.gravity)


def test_prediction_is_bounded_and_unit():
    _, attitude, _ = convert(torque=(1, 1, 1), rates=(50, 0, 0))
    assert np.linalg.norm(attitude) == pytest.approx(1)
    assert 2 * np.arccos(attitude[0]) <= np.radians(40.1)


def test_not_finite_stays_not_finite():
    assert not np.isfinite(convert(thrust=float('nan'))[0]).all()


def test_motor_message_round_trip_and_order():
    command = MotorThrusts(np.array([0.06, 0.07, 0.08, 0.09]))
    msg = motor_thrusts_msg(command, VEHICLE, 0)
    np.testing.assert_allclose(np.array(msg.thrusts) * 0.12, [0.06, 0.08, 0.09, 0.07])
    np.testing.assert_allclose(motor_thrusts_from_msg(msg, VEHICLE).thrusts, command.thrusts)
