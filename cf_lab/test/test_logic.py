import dataclasses
import pathlib
import shutil
import sys

import numpy as np
import pytest
import yaml

LAB = pathlib.Path(__file__).parents[2]
sys.path[:0] = [str(LAB / 'cf_lab'), str(LAB / 'student_ws/src/student_stack')]

from cf_lab import clearance, metrics  # noqa: E402
from cf_lab.api import MotorThrusts, Reference, Vehicle, Wrench  # noqa: E402
from cf_lab.radio_link import DelayLine  # noqa: E402
from cf_lab.static_checks import check_controller, check_trajectory  # noqa: E402
from student_stack.my_stack import MyStack  # noqa: E402

VEHICLE = Vehicle.load(LAB / 'config/vehicle.yaml')
LIMITS = yaml.safe_load((LAB / 'config/limits.yaml').read_text())


def variant(control=None, reference=None):
    """MyStack with its control() output or reference() output changed."""

    class Variant(MyStack):
        def control(self, t, state):
            command = super().control(t, state)
            return control(command) if control else command

        def reference(self, t):
            point = super().reference(t)
            return reference(t, point) if reference else point

    return Variant


def controller_problems(control):
    return check_controller(lambda: variant(control)(VEHICLE), VEHICLE)


def trajectory_problems(reference):
    return ' '.join(check_trajectory(variant(reference=reference)(VEHICLE), LIMITS))


def test_example_has_no_problems():
    assert check_controller(lambda: MyStack(VEHICLE), VEHICLE) == []
    assert check_trajectory(MyStack(VEHICLE), LIMITS) == []


def test_motor_thrusts_round_trip():
    wrench = Wrench(0.36, np.array([1e-3, -2e-3, 3e-4]))
    back = wrench.as_motor_thrusts(VEHICLE).as_wrench(VEHICLE)
    assert back.thrust == pytest.approx(wrench.thrust)
    np.testing.assert_allclose(back.torque, wrench.torque, atol=1e-12)


@pytest.mark.parametrize('motors, axis, sign', [
    ([0, 0, 1, 1], 0, 1), ([0, 1, 1, 0], 1, 1), ([0, 1, 0, 1], 2, 1)])
def test_motor_order(motors, axis, sign):
    torque = MotorThrusts(np.array(motors) * 0.05).as_wrench(VEHICLE).torque
    assert torque[axis] * sign > 0
    assert np.abs(np.delete(torque, axis)).max() < 1e-12


def test_motor_thrusts_are_accepted():
    assert controller_problems(lambda c: c.as_motor_thrusts(VEHICLE)) == []


@pytest.mark.parametrize('axis', [0, 1, 2])
def test_wrong_torque_sign_is_found(axis):
    flip = np.ones(3)
    flip[axis] = -1
    assert any('wrong sign' in p
               for p in controller_problems(lambda c: Wrench(c.thrust, c.torque * flip)))


def test_wrong_motor_order_is_found():
    def shuffled(command):
        return MotorThrusts(command.as_motor_thrusts(VEHICLE).thrusts[[0, 2, 3, 1]])

    assert any('wrong sign' in p for p in controller_problems(shuffled))


def test_normalised_thrust_is_found():
    assert any('normalised' in p
               for p in controller_problems(lambda c: Wrench(c.thrust / 0.48, c.torque)))


@pytest.mark.parametrize('bad', [
    lambda c: Wrench(float('nan'), c.torque), lambda c: None, lambda c: 1 / 0])
def test_broken_controller_is_reported(bad):
    assert 'control() failed' in controller_problems(bad)[0]


def test_bad_trajectories_are_found():
    replace = dataclasses.replace
    assert 'allowed volume' in trajectory_problems(
        lambda t, r: replace(r, position=r.position + [0, 3, 0]))
    assert 'top speed' in trajectory_problems(lambda t, r: replace(r, velocity=r.velocity * 10))
    assert 'derivative' in trajectory_problems(lambda t, r: replace(r, velocity=r.velocity * 0))
    assert 'NaN' in trajectory_problems(lambda t, r: replace(r, position=r.position * np.nan))
    assert 'start at rest' in trajectory_problems(
        lambda t, r: Reference(np.array([0.5 * t, 0, 1.0]) - [1, 0, 0], np.array([.5, 0, 0])))


def test_tracking_interpolates_the_flight():
    t = np.linspace(0, 1, 11)
    reference = np.column_stack([t, t, 0 * t, 0 * t])
    flown = np.column_stack([t + 0.05, t + 0.05, 0 * t + 0.1, 0 * t])
    result = metrics.tracking(reference, flown)
    assert result['rmse'] == pytest.approx(0.1)
    assert result['max_error'] == pytest.approx(0.1)


def test_real_time_factor():
    truth = [[10.0, 0, 0, 0, 3.0], [15.0, 0, 0, 0, 5.5], [20.0, 0, 0, 0, 8.0]]
    assert metrics.real_time_factor(truth) == pytest.approx(0.5)


def test_saturation_and_tilt():
    assert metrics.saturation([[0.1] * 4, [0.13, 0.1, 0.1, 0.1], [-0.01, 0, 0, 0], [0] * 4],
                              0.12) == 0.5
    assert metrics.tilt([np.cos(np.pi / 4), np.sin(np.pi / 4), 0, 0]) == pytest.approx(np.pi / 2)


def test_clearance(tmp_path):
    for part in ('config', 'student_ws/src'):
        shutil.copytree(LAB / part, tmp_path / part)
    assert 'no `./cf check`' in clearance.problem(tmp_path, 'a')
    clearance.store(tmp_path, 'a', {'passed': False})
    assert 'failed' in clearance.problem(tmp_path, 'a')
    clearance.store(tmp_path, 'a', {'passed': True})
    assert clearance.problem(tmp_path, 'a') is None
    assert 'not b' in clearance.problem(tmp_path, 'b')
    with open(tmp_path / 'student_ws/src/student_stack/student_stack/controller.py', 'a') as f:
        f.write('# changed\n')
    assert 'changed' in clearance.problem(tmp_path, 'a')


def test_delay_line_keeps_order_and_delay():
    jitter = iter([1.0, 0.0])
    line = DelayLine(0.01, 0.01, lambda: next(jitter))
    line.push(0.0, 'a')
    line.push(0.001, 'b')
    assert line.pop_due(0.0195) == []
    assert line.pop_due(0.0201) == ['a', 'b']
    assert line.wait(1.0) is None
