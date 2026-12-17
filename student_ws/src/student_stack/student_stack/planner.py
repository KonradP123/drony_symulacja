"""Example planner: a circle that starts and ends at rest. Replace it with yours."""

import numpy as np

from cf_lab.api import Reference


class CirclePlanner:
    """Circle of `radius` [m] through `start`, `laps` times in `duration` [s]."""

    def __init__(self, start=(0.0, 0.0, 1.0), radius=0.5, laps=2, duration=20.0):
        self.center = np.array(start, dtype=float) - [radius, 0.0, 0.0]
        self.radius = radius
        self.angle = 2 * np.pi * laps
        self.duration = duration

    def reference(self, t):
        # Smooth progress 0 -> 1: position, velocity and acceleration continuous and 0 at the ends
        s = np.clip(t / self.duration, 0.0, 1.0)
        progress = 10 * s**3 - 15 * s**4 + 6 * s**5
        rate = (30 * s**2 - 60 * s**3 + 30 * s**4) / self.duration
        acceleration = (60 * s - 180 * s**2 + 120 * s**3) / self.duration**2

        phi, dphi, ddphi = (self.angle * v for v in (progress, rate, acceleration))
        radial = np.array([np.cos(phi), np.sin(phi), 0.0])
        tangent = np.array([-np.sin(phi), np.cos(phi), 0.0])
        return Reference(
            position=self.center + self.radius * radial,
            velocity=self.radius * dphi * tangent,
            acceleration=self.radius * (ddphi * tangent - dphi**2 * radial),
            yaw=0.0,
        )
