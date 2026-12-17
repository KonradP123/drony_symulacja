"""Numbers of a flight: tracking error, real-time factor, saturation, tilt."""

import numpy as np


def tracking(reference, flown):
    """Return rmse and max position error [m].

    `reference` and `flown` are (n, 4) arrays of time, x, y, z; `flown` is interpolated.
    """
    reference, flown = np.asarray(reference), np.asarray(flown)
    inside = (reference[:, 0] >= flown[0, 0]) & (reference[:, 0] <= flown[-1, 0])
    reference = reference[inside]
    at = np.stack([np.interp(reference[:, 0], flown[:, 0], flown[:, i]) for i in (1, 2, 3)], axis=1)
    error = np.linalg.norm(at - reference[:, 1:], axis=1)
    return {'rmse': float(np.sqrt(np.mean(error**2))), 'max_error': float(error.max())}


def real_time_factor(truth):
    """Simulated over real duration; `truth` rows start with the real and end with the sim time."""
    first, last = truth[0], truth[-1]
    return float((last[-1] - first[-1]) / (last[0] - first[0]))


def saturation(motor_thrusts, max_thrust):
    """Fraction of commands with a motor below 0 or above max_thrust."""
    thrusts = np.asarray(motor_thrusts)
    return float(((thrusts < 0.0) | (thrusts > max_thrust)).any(axis=1).mean())


def tilt(quaternion):
    """Angle [rad] between body z and world z of (w, x, y, z)."""
    _, x, y, _ = quaternion
    return float(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1.0, 1.0)))
