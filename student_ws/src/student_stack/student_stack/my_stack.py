"""Connects your planner and controller to the Crazyflie. The same file flies in SITL and arena."""

from cf_lab.api import Stack

import numpy as np

from student_stack.regulators import RegulatorLee, RegulatorMPC
from student_stack.trajectory_generators import GeneratorTrajektorii, TrajectoryPlanner

CONTROLLER = 'mpc'  # 'lee' or 'mpc'


class MyStack(Stack):
    rate_hz = 100.0

    def __init__(self, vehicle):
        super().__init__(vehicle)
        skala_xy = 0.6
        skala_z = 0.35
        waypoints = np.array([
            [0.0, 0.65, 2.2],
            [-0.3, 1.25, 2.8],
            [-0.9, 1.75, 3.4],
            [-1.5, 1.70, 3.5],
            [-1.9, 1.25, 3.2],
            [-2.0, 0.65, 2.7],
            [-1.75, 0.05, 2.2],
            [-1.2, -0.65, 1.7],
            [-0.65, -1.25, 1.3],
            [0.0, -1.8, 1.0],
            [0.65, -1.25, 1.3],
            [1.2, -0.65, 1.7],
            [1.75, 0.05, 2.2],
            [2.0, 0.65, 2.7],
            [1.9, 1.25, 3.2],
            [1.5, 1.70, 3.5],
            [0.9, 1.75, 3.4],
            [0.3, 1.25, 2.8],
            [0.0, 0.65, 2.2]
        ])   
        waypoints[:, :2] *= skala_xy
        waypoints[:, 2] = 0.4 + (waypoints[:, 2] - 1.0) * skala_z
        dT_vec = [2.5 * skala_xy for _ in range(len(waypoints) - 1)]
        self.trajectory = GeneratorTrajektorii(dt=0.01).minimal_snap(
            waypoints, dT_vec, yaw_const=0.0
        )
        self.planner = TrajectoryPlanner(self.trajectory)
        if CONTROLLER == 'lee':
            self.controller = RegulatorLee(vehicle)
        elif CONTROLLER == 'mpc':
            self.controller = RegulatorMPC(vehicle, trajectory=self.trajectory)
        else:
            raise ValueError(f'Unsupported controller: {CONTROLLER}')
        self.duration = self.planner.duration

    def reference(self, t):
        return self.planner.reference(t)

    def control(self, t, state):
        # Return Wrench(thrust [N], torque [N m]) or MotorThrusts([M1, M2, M3, M4] in N)
        return self.controller.control(state, self.reference(t), t=t)
