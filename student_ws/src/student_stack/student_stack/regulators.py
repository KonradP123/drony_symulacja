"""Crazyflie API adapters for the Lee and MPC regulators."""

import numpy as np
from scipy.linalg import block_diag, expm, solve_discrete_are
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from cf_lab.api import Wrench


class RegulatorLee:
    def __init__(self, vehicle, kp=(4.0, 4.0, 8.0), kv=(3.0, 3.0, 4.0),
                 kR=None, komega=None):
        self.vehicle = vehicle
        inertia = np.asarray(vehicle.inertia, dtype=float)
        self.J = np.diag(inertia)
        self.kp = np.diag(np.broadcast_to(np.asarray(kp, dtype=float), (3,)))
        self.kv = np.diag(np.broadcast_to(np.asarray(kv, dtype=float), (3,)))
        self.kR = np.diag(np.broadcast_to(
            np.asarray(inertia * [225.0, 225.0, 64.0] if kR is None else kR, dtype=float), (3,)
        ))
        self.komega = np.diag(np.broadcast_to(
            np.asarray(inertia * [21.0, 21.0, 16.0] if komega is None else komega, dtype=float), (3,)
        ))

    @staticmethod
    def _vee(matrix):
        return np.array([matrix[2, 1], matrix[0, 2], matrix[1, 0]])

    def control(self, state, reference, t=None):
        rotation = state.rotation
        gravity = np.array([0.0, 0.0, self.vehicle.gravity])
        force = self.vehicle.mass * (
            reference.acceleration
            + self.kp @ (reference.position - state.position)
            + self.kv @ (reference.velocity - state.velocity)
            + gravity
        )
        force_norm = np.linalg.norm(force)
        if force_norm < 1e-9:
            force = self.vehicle.mass * gravity
            force_norm = np.linalg.norm(force)
        b3_desired = force / force_norm
        heading = np.array([np.cos(reference.yaw), np.sin(reference.yaw), 0.0])
        b2 = np.cross(b3_desired, heading)
        if np.linalg.norm(b2) < 1e-9:
            heading = np.array([-np.sin(reference.yaw), np.cos(reference.yaw), 0.0])
            b2 = np.cross(b3_desired, heading)
        b2 /= np.linalg.norm(b2)
        desired = np.column_stack((np.cross(b2, b3_desired), b2, b3_desired))

        relative = rotation.T @ desired
        attitude_error = 0.5 * self._vee(desired.T @ rotation - rotation.T @ desired)
        omega = state.angular_velocity
        omega_desired = np.zeros(3)
        d_omega_desired = np.zeros(3)
        omega_error = omega - relative @ omega_desired
        torque = (
            -self.kR @ attitude_error
            - self.komega @ omega_error
            + np.cross(omega, self.J @ omega)
            - self.J @ (self._hat(omega) @ relative @ omega_desired - relative @ d_omega_desired)
        )
        return Wrench(float(force @ rotation[:, 2]), torque)

    @staticmethod
    def _hat(vector):
        return np.array([
            [0.0, -vector[2], vector[1]],
            [vector[2], 0.0, -vector[0]],
            [-vector[1], vector[0], 0.0],
        ])


class RegulatorMPC(RegulatorLee):
    """MPC position controller with Lee attitude stabilization.

    Pass the generated trajectory dictionary to ``set_trajectory`` to use a
    moving horizon. Without one, the current reference is held over the horizon.
    """

    def __init__(self, vehicle, N=20, dt_pred=0.05, dt_ctrl=0.02, Q=None,
                 Ru=None, tau_phi=0.15, tau_theta=0.15, k_phi=1.0,
                 k_theta=1.0, kat_max=np.deg2rad(45.0), a_T_min=-7.5,
                 a_T_max=20.0, kR=None, komega=None, trajectory=None):
        super().__init__(vehicle, kR=kR, komega=komega)
        self.N = int(N)
        self.dt_pred = float(dt_pred)
        self.dt_ctrl = float(dt_ctrl)
        self.tau_phi = float(tau_phi)
        self.tau_theta = float(tau_theta)
        self.k_phi = float(k_phi)
        self.k_theta = float(k_theta)
        self.g = float(vehicle.gravity)
        if self.N < 2 or min(self.dt_pred, self.dt_ctrl, self.tau_phi, self.tau_theta) <= 0:
            raise ValueError('MPC horizon and time constants must be positive')
        if Q is None:
            Q = [40.0, 40.0, 60.0, 8.0, 8.0, 10.0, 1.0, 1.0]
        if Ru is None:
            Ru = [2.0, 2.0, 0.2]
        self.Q = np.diag(np.asarray(Q, dtype=float))
        self.Ru = np.diag(np.asarray(Ru, dtype=float))
        self.u_min = np.tile([-kat_max, -kat_max, a_T_min], self.N)
        self.u_max = np.tile([kat_max, kat_max, a_T_max], self.N)
        self._build_model()
        self._build_qp_matrices()
        self.set_trajectory(trajectory)
        self.reset()

    def _build_model(self):
        A = np.zeros((8, 8))
        A[0, 3] = A[1, 4] = A[2, 5] = 1.0
        A[3, 7] = self.g
        A[4, 6] = -self.g
        A[6, 6] = -1.0 / self.tau_phi
        A[7, 7] = -1.0 / self.tau_theta
        B = np.zeros((8, 3))
        B[5, 2] = 1.0
        B[6, 0] = self.k_phi / self.tau_phi
        B[7, 1] = self.k_theta / self.tau_theta
        matrix = np.zeros((11, 11))
        matrix[:8, :8] = A * self.dt_pred
        matrix[:8, 8:] = B * self.dt_pred
        discrete = expm(matrix)
        self.Ad = discrete[:8, :8]
        self.Bd = discrete[:8, 8:]

    def _build_qp_matrices(self):
        nx, nu = 8, 3
        terminal = solve_discrete_are(self.Ad, self.Bd, self.Q, self.Ru)
        Sx = np.zeros((self.N * nx, nx))
        Su = np.zeros((self.N * nx, self.N * nu))
        power = np.eye(nx)
        for step in range(self.N):
            power = self.Ad @ power
            Sx[step * nx:(step + 1) * nx] = power
            subpower = np.eye(nx)
            for control_step in range(step, -1, -1):
                Su[step * nx:(step + 1) * nx,
                   control_step * nu:(control_step + 1) * nu] = subpower @ self.Bd
                subpower = self.Ad @ subpower
        q_bar = block_diag(*([self.Q] * (self.N - 1) + [terminal]))
        self.r_bar = block_diag(*([self.Ru] * self.N))
        self.su_t_q = Su.T @ q_bar
        hessian = self.su_t_q @ Su + self.r_bar
        self.hessian = 0.5 * (hessian + hessian.T)
        self.sx = Sx

    def set_trajectory(self, trajectory):
        self.trajectory = trajectory

    def reset(self):
        self.warm_start = np.zeros(3 * self.N)
        self.last_command = None
        self.last_update = None

    def _trajectory_reference(self, t):
        if self.trajectory is None:
            return None
        times = np.asarray(self.trajectory['t'], dtype=float)
        end = float(self.trajectory.get('duration', times[-1]))
        samples = []
        for step in range(1, self.N + 1):
            sample_time = min(float(t) + step * self.dt_pred, end)
            samples.append([
                np.interp(sample_time, times, self.trajectory[name][:, axis])
                for name in ('p', 'v', 'a') for axis in range(3)
            ])
        return np.asarray(samples).reshape(self.N, 3, 3)

    def _solve_qp(self, initial, target_states, target_controls):
        state_error = self.sx @ initial - target_states
        linear = self.su_t_q @ state_error - self.r_bar @ target_controls

        def objective(control):
            value = 0.5 * control @ self.hessian @ control + linear @ control
            return float(value), self.hessian @ control + linear

        result = minimize(
            objective,
            np.clip(self.warm_start, self.u_min, self.u_max),
            method='L-BFGS-B',
            jac=True,
            bounds=list(zip(self.u_min, self.u_max)),
            options={'maxiter': 40, 'ftol': 1e-9},
        )
        command = result.x
        self.warm_start = np.concatenate((command[3:], command[-3:]))
        return command[:3]

    def control(self, state, reference, t=0.0):
        rotation = state.rotation
        yaw, theta, phi = Rotation.from_matrix(rotation).as_euler('ZYX')
        if self.last_command is None or self.last_update is None or t - self.last_update >= self.dt_ctrl:
            c_yaw, s_yaw = np.cos(yaw), np.sin(yaw)
            phi_i = c_yaw * phi - s_yaw * theta
            theta_i = s_yaw * phi + c_yaw * theta
            initial = np.array([
                *state.position, *state.velocity, phi_i, theta_i
            ], dtype=float)

            horizon = self._trajectory_reference(t)
            target_states = np.zeros(8 * self.N)
            target_controls = np.zeros(3 * self.N)
            for step in range(self.N):
                if horizon is None:
                    position, velocity, acceleration = (
                        reference.position, reference.velocity, reference.acceleration
                    )
                else:
                    position, velocity, acceleration = horizon[step]
                target_controls[3 * step:3 * step + 3] = [
                    -acceleration[1] / (self.g * self.k_phi),
                    acceleration[0] / (self.g * self.k_theta),
                    acceleration[2],
                ]
                target_states[8 * step:8 * step + 8] = [
                    *position, *velocity,
                    -acceleration[1] / self.g,
                    acceleration[0] / self.g,
                ]
            self.last_command = self._solve_qp(initial, target_states, target_controls)
            self.last_update = float(t)

        phi_i_cmd, theta_i_cmd, vertical_acceleration = self.last_command
        c_yaw, s_yaw = np.cos(yaw), np.sin(yaw)
        phi_cmd = c_yaw * phi_i_cmd + s_yaw * theta_i_cmd
        theta_cmd = -s_yaw * phi_i_cmd + c_yaw * theta_i_cmd
        if rotation[2, 2] <= 0.15:
            thrust = 0.0
        else:
            thrust = max(
                self.vehicle.mass * (vertical_acceleration + self.g) / rotation[2, 2], 0.0
            )

        desired = Rotation.from_euler(
            'ZYX', [reference.yaw, theta_cmd, phi_cmd]
        ).as_matrix()
        relative = rotation.T @ desired
        attitude_error = 0.5 * self._vee(desired.T @ rotation - rotation.T @ desired)
        omega = state.angular_velocity
        torque = (
            -self.kR @ attitude_error
            - self.komega @ omega
            + np.cross(omega, self.J @ omega)
        )
        return Wrench(float(thrust), torque)