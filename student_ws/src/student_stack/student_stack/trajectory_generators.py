"""Symbolic and minimum-snap trajectory generators for the student stack."""

import math

import numpy as np
import sympy as smp

from cf_lab.api import Reference


class GeneratorTrajektorii:
    def __init__(self, dt=0.002, t_end=10.0):
        if dt <= 0 or t_end <= 0:
            raise ValueError('dt and t_end must be positive')
        self.dt = float(dt)
        self.t_end = float(t_end)
        self.t_vec = np.arange(0.0, self.t_end, self.dt)

    def calc_simple_traj(self, x, y, z, yaw, t_sym):
        times = self.t_vec
        positions = [x, y, z]
        trajectory = {'t': times}

        for order, name in enumerate(('p', 'v', 'a', 'jerk', 'snap')):
            expressions = [smp.diff(expression, t_sym, order) for expression in positions]
            function = smp.lambdify(t_sym, expressions, modules='numpy')
            values = function(times)
            trajectory[name] = np.column_stack([
                np.broadcast_to(np.asarray(value, dtype=float), times.shape)
                for value in values
            ])

        for order, name in enumerate(('yaw', 'dyaw', 'ddyaw')):
            expression = smp.diff(yaw, t_sym, order)
            function = smp.lambdify(t_sym, expression, modules='numpy')
            trajectory[name] = np.broadcast_to(
                np.asarray(function(times), dtype=float), times.shape
            ).copy()

        trajectory['duration'] = self.t_end
        return trajectory

    def kolo(self, R_promien=5.0, omega=1.0, z0=5.0, k_z=0.0, staly_yaw=False):
        t = smp.Symbol('t', real=True)
        x = R_promien * smp.cos(omega * t)
        y = R_promien * smp.sin(omega * t)
        z = smp.Float(z0) + smp.Float(k_z) * t
        yaw = smp.Float(0.0) if staly_yaw else smp.pi + omega * t
        return self.calc_simple_traj(x, y, z, yaw, t)

    def lemniskata(self, a=2.5, omega=0.25, z0=5.0):
        t = smp.Symbol('t', real=True)
        x = a * smp.cos(omega * t) / (1 + smp.sin(omega * t) ** 2)
        y = a * smp.sin(omega * t) * smp.cos(omega * t) / (1 + smp.sin(omega * t) ** 2)
        z = smp.Float(z0)
        return self.calc_simple_traj(x, y, z, smp.Float(0.0), t)

    @staticmethod
    def _basis_vec(tau, order, duration):
        basis = np.zeros(8)
        scale = 1.0 / duration**order
        for power in range(order, 8):
            basis[power] = (
                math.factorial(power) / math.factorial(power - order)
                * tau ** (power - order) * scale
            )
        return basis

    def minimal_snap(self, waypoints, dT_vec, yaw_const=0.0):
        waypoints = np.asarray(waypoints, dtype=float)
        durations = np.asarray(dT_vec, dtype=float)
        segments = len(durations)
        if segments == 0 or np.any(durations <= 0):
            raise ValueError('dT_vec must contain positive segment durations')
        if waypoints.shape != (segments + 1, 3):
            raise ValueError('waypoints must have shape (len(dT_vec) + 1, 3)')

        cost = np.zeros((8, 8))
        for i in range(4, 8):
            for j in range(4, 8):
                ci = math.factorial(i) / math.factorial(i - 4)
                cj = math.factorial(j) / math.factorial(j - 4)
                cost[i, j] = ci * cj / (i + j - 7)

        variable_count = 8 * segments
        constraint_count = 6 * segments + 2
        hessian = np.zeros((variable_count, variable_count))
        constraints = np.zeros((constraint_count, variable_count))
        values = np.zeros((constraint_count, 3))
        for segment, duration in enumerate(durations):
            start = 8 * segment
            hessian[start:start + 8, start:start + 8] = cost / duration**7

        row = 0
        for segment, duration in enumerate(durations):
            start = 8 * segment
            constraints[row, start:start + 8] = self._basis_vec(0.0, 0, duration)
            values[row] = waypoints[segment]
            row += 1
            constraints[row, start:start + 8] = self._basis_vec(1.0, 0, duration)
            values[row] = waypoints[segment + 1]
            row += 1

        for order in range(1, 4):
            constraints[row, :8] = self._basis_vec(0.0, order, durations[0])
            row += 1

        final_start = 8 * (segments - 1)
        for order in range(1, 4):
            constraints[row, final_start:final_start + 8] = self._basis_vec(
                1.0, order, durations[-1]
            )
            row += 1

        for segment in range(segments - 1):
            current = 8 * segment
            following = 8 * (segment + 1)
            for order in range(1, 5):
                constraints[row, current:current + 8] = self._basis_vec(
                    1.0, order, durations[segment]
                )
                constraints[row, following:following + 8] = -self._basis_vec(
                    0.0, order, durations[segment + 1]
                )
                row += 1

        kkt = np.zeros((variable_count + constraint_count,) * 2)
        kkt[:variable_count, :variable_count] = hessian
        kkt[:variable_count, variable_count:] = constraints.T
        kkt[variable_count:, :variable_count] = constraints
        rhs = np.zeros((variable_count + constraint_count, 3))
        rhs[variable_count:] = values
        coefficients = np.linalg.solve(kkt, rhs)[:variable_count].reshape(segments, 8, 3)

        duration_total = float(np.sum(durations))
        times = np.arange(0.0, duration_total, self.dt)
        knots = np.concatenate(([0.0], np.cumsum(durations)))
        trajectory = {'t': times}
        names = ('p', 'v', 'a', 'jerk', 'snap')
        for name in names:
            trajectory[name] = np.zeros((len(times), 3))

        for segment, duration in enumerate(durations):
            if segment < segments - 1:
                mask = (times >= knots[segment]) & (times < knots[segment + 1])
            else:
                mask = times >= knots[segment]
            tau = (times[mask] - knots[segment]) / duration
            for order, name in enumerate(names):
                basis = np.zeros((len(tau), 8))
                for power in range(order, 8):
                    basis[:, power] = (
                        math.factorial(power) / math.factorial(power - order)
                        * tau ** (power - order) / duration**order
                    )
                trajectory[name][mask] = basis @ coefficients[segment]

        trajectory['yaw'] = np.full(len(times), float(yaw_const))
        trajectory['dyaw'] = np.zeros(len(times))
        trajectory['ddyaw'] = np.zeros(len(times))
        trajectory['duration'] = duration_total
        return trajectory


class TrajectoryPlanner:
    """Adapt a generated trajectory dictionary to the Stack planner interface."""

    def __init__(self, trajectory):
        self.trajectory = trajectory
        self.times = np.asarray(trajectory['t'], dtype=float)
        if len(self.times) < 2:
            raise ValueError('trajectory must contain at least two samples')
        self.duration = float(trajectory.get(
            'duration', self.times[-1] + self.times[1] - self.times[0]
        ))

    def reference(self, t):
        t = float(np.clip(t, self.times[0], self.duration))

        def sample(name):
            return np.array([
                np.interp(t, self.times, self.trajectory[name][:, axis])
                for axis in range(3)
            ])

        yaw = float(np.interp(t, self.times, self.trajectory['yaw']))
        return Reference(
            position=sample('p'),
            velocity=sample('v'),
            acceleration=sample('a'),
            yaw=yaw,
        )