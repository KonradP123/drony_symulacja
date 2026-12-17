"""Checks of a student stack that need no simulation: trajectory limits, signs and units.

Each control() probe uses a fresh stack, so integrators and other memory do not leak between them.
"""

import numpy as np

from cf_lab.api import State

TILT = np.radians(10.0)
OFFSET = 0.2  # [m]
DT = 0.01  # [s]


def _state(position, axis=None, angle=0.0):
    quaternion = np.array([np.cos(angle / 2), 0.0, 0.0, 0.0])
    if axis is not None:
        quaternion[1 + axis] = np.sin(angle / 2)
    return State(np.array(position, dtype=float), np.zeros(3), quaternion, np.zeros(3))


def check_trajectory(stack, limits):
    """Return a list of problems of stack.reference() (empty: fine)."""
    if not stack.duration > 0:
        return [f'duration must be positive, got {stack.duration}']
    times = np.arange(0.0, stack.duration + DT / 2, DT)
    references = [stack.reference(t) for t in times]
    for name in ('position', 'velocity', 'acceleration'):
        shape = np.shape(getattr(references[0], name))
        if shape != (3,):
            return [f'reference().{name} must have 3 elements, got shape {shape}']
    position = np.array([r.position for r in references], dtype=float)
    velocity = np.array([r.velocity for r in references], dtype=float)
    acceleration = np.array([r.acceleration for r in references], dtype=float)
    yaw = np.array([r.yaw for r in references], dtype=float)
    if not all(np.isfinite(a).all() for a in (position, velocity, acceleration, yaw)):
        return ['reference() returns NaN or infinity']

    problems = []
    limit = limits['trajectory']
    margin = limit['geofence_margin']
    low = np.array(limits['geofence']['min']) + margin
    low[2] = limit['min_height']
    high = np.array(limits['geofence']['max']) - margin
    outside = ((position < low) | (position > high)).any(axis=1)
    if outside.any():
        i = int(np.argmax(outside))
        problems.append(
            f'the trajectory leaves the allowed volume {low.round(2)} ... {high.round(2)} m: '
            f'{position[i].round(2)} at t = {times[i]:.2f} s')
    speed = np.linalg.norm(velocity, axis=1).max()
    if speed > limit['max_speed']:
        problems.append(f'top speed {speed:.2f} m/s, allowed {limit["max_speed"]} m/s')
    peak = np.linalg.norm(acceleration, axis=1).max()
    if peak > limit['max_acceleration']:
        problems.append(f'top acceleration {peak:.2f} m/s^2, allowed {limit["max_acceleration"]}')
    for label, i in (('start', 0), ('end', -1)):
        if np.linalg.norm(velocity[i]) > 0.1:
            problems.append(f'the trajectory must {label} at rest, its velocity is '
                            f'{velocity[i].round(2)} m/s')
    if len(times) > 2:
        numeric = np.gradient(position, DT, axis=0)
        mismatch = np.linalg.norm(numeric - velocity, axis=1).max()
        if mismatch > 0.1:
            problems.append(f'velocity is not the derivative of position (off by {mismatch:.2f} '
                            'm/s): check its units, or jumps in the trajectory')
    return problems


def check_controller(make_stack, vehicle):
    """Return a list of problems of control() (empty: fine)."""
    reference = make_stack().reference(0.0)
    start, yaw = np.asarray(reference.position, dtype=float), float(reference.yaw)
    if abs(yaw) > 1e-3:
        return [f'the trajectory must start with yaw 0, got {yaw:.2f} rad']

    def probe(state):
        command = make_stack().control(0.0, state)
        if not hasattr(command, 'as_wrench'):
            raise TypeError(f'control() must return Wrench or MotorThrusts, got {type(command)}')
        wrench = command.as_wrench(vehicle)
        values = np.array([wrench.thrust, *wrench.torque], dtype=float)
        if values.shape != (4,) or not np.isfinite(values).all():
            raise ValueError(f'control() returned {values}: expected 4 finite values')
        return values

    try:
        hover = probe(_state(start))
    except Exception as error:  # student code: anything can happen
        return [f'control() failed at the start of the trajectory: {type(error).__name__}: {error}']

    problems = []
    ratio = hover[0] / vehicle.hover_thrust
    if not 0.8 < ratio < 1.2:
        problems.append(
            f'at rest on the reference the thrust is {hover[0]:.3f} N, {ratio:.2f} x the weight '
            f'({vehicle.hover_thrust:.3f} N): check the mass, gravity, and N vs. normalised units')

    def expect(state, index, sign, what):
        change = (probe(state) - hover)[index]
        if change * sign <= 0:
            problems.append(f'wrong sign: {what} (change {change:+.2e})')

    for axis, name in enumerate(('rolled right side down', 'pitched nose down',
                                 'yawed counter-clockwise')):
        expect(_state(start, axis, TILT), 1 + axis, -1,
               f'{name} by 10 deg, the torque about body {"xyz"[axis]} must become negative')
    expect(_state(start + [OFFSET, 0, 0]), 2, -1,
           'too far in +x, the drone must pitch nose up (negative torque about y)')
    expect(_state(start + [0, OFFSET, 0]), 1, +1,
           'too far in +y, the drone must roll right side down (positive torque about x)')
    expect(_state(start - [0, 0, OFFSET]), 0, +1, 'too low, the thrust must increase')
    return problems
