"""Example controller: geometric PD control (Lee 2010 without feedforward). Replace it with yours."""

import numpy as np

from cf_lab.api import Wrench


class GeometricController:
    def __init__(self, vehicle):
        self.vehicle = vehicle
        self.kp = np.array([4.0, 4.0, 8.0])  # [1/s^2] position
        self.kd = np.array([3.0, 3.0, 4.0])  # [1/s] velocity
        # Attitude gains as angular accelerations: bandwidth 15 rad/s, slower about yaw
        self.kr = vehicle.inertia * np.array([225.0, 225.0, 64.0])  # [N m]
        self.kw = vehicle.inertia * np.array([21.0, 21.0, 16.0])  # [N m s]

    def control(self, state, reference):
        acceleration = (
            reference.acceleration
            + self.kp * (reference.position - state.position)
            + self.kd * (reference.velocity - state.velocity)
        )
        force = self.vehicle.mass * (acceleration + [0.0, 0.0, self.vehicle.gravity])

        # Desired attitude: body z along the force, heading `yaw`
        z = force / np.linalg.norm(force)
        heading = np.array([np.cos(reference.yaw), np.sin(reference.yaw), 0.0])
        y = np.cross(z, heading)
        y /= np.linalg.norm(y)
        desired = np.column_stack([np.cross(y, z), y, z])

        rotation = state.rotation
        error = 0.5 * (desired.T @ rotation - rotation.T @ desired)
        attitude_error = np.array([error[2, 1], error[0, 2], error[1, 0]])
        return Wrench(
            thrust=force @ rotation[:, 2],
            torque=-self.kr * attitude_error - self.kw * state.angular_velocity,
        )
