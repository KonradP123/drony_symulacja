"""Full-state setpoints of acceleration commands (topic <cf_name>/cmd_acceleration).

uav-control-stack's cf_bridge sends what the stock firmware's geometric (Mellinger) controller
needs from its controller: the acceleration, the attitude (the controller takes its yaw) and the
body rates (feedforward of the attitude rate loop). The full-state setpoint that carries them to
the Crazyflie also holds a position and a velocity, which the onboard controller tracks with its
own PID (ctrlMel.kp_xy, kd_xy, ...). They are filled with the latest onboard estimate,
extrapolated with the commanded acceleration to the time the setpoint arrives, so the onboard
position loop only acts on the error of that prediction.
No ROS here, so it can be tested on its own.
"""

from dataclasses import dataclass
import math

# [ax, ay, az, qx, qy, qz, qw, wx, wy, wz]: world acceleration without gravity [m/s^2],
# attitude body (FLU) to world, body angular velocity [rad/s]
ACCELERATION_COMMAND_SIZE = 10

# The full-state packet holds int16 mm/s^2 and mrad/s (crtp_commander_generic.c)
ACCELERATION_LIMIT = 32.0  # [m/s^2]
RATE_LIMIT = 32.0  # [rad/s]


@dataclass
class AccelerationCommand:
    acceleration: tuple  # world frame [m/s^2]
    quaternion: tuple  # body to world (x, y, z, w)
    angular_velocity: tuple  # body frame (FLU) [rad/s]


@dataclass
class FullStateSetpoint:
    """Arguments of cflib's Commander.send_full_state_setpoint (it takes the rates in rad/s:
    the documented degrees/s are packed as milliradians)."""

    position: list  # [m]
    velocity: list  # [m/s]
    acceleration: list  # [m/s^2]
    orientation: list  # (x, y, z, w)
    roll_rate: float  # [rad/s]
    pitch_rate: float
    yaw_rate: float


def parse_acceleration_command(data):
    """Return the AccelerationCommand of the topic's values, or None if they are not valid."""
    if len(data) != ACCELERATION_COMMAND_SIZE or not all(math.isfinite(v) for v in data):
        return None
    quaternion = tuple(float(v) for v in data[3:7])
    norm = math.sqrt(sum(v * v for v in quaternion))
    if norm < 1e-6:
        return None
    return AccelerationCommand(
        acceleration=tuple(float(v) for v in data[0:3]),
        quaternion=tuple(v / norm for v in quaternion),
        angular_velocity=tuple(float(v) for v in data[7:10]),
    )


def _clamp(value, limit):
    return max(-limit, min(limit, value))


def full_state_setpoint(command, state, lead):
    """Return the FullStateSetpoint of an AccelerationCommand.

    `state` (crazyflie_odometry.CrazyflieState) is the latest onboard estimate and `lead` [s]
    how far it is behind the time the setpoint acts (its age plus the uplink latency): position
    and velocity are extrapolated over it with the commanded acceleration.
    """
    a = [_clamp(v, ACCELERATION_LIMIT) for v in command.acceleration]
    position = [
        p + v * lead + 0.5 * a_i * lead**2 for p, v, a_i in zip(state.position, state.velocity, a)
    ]
    velocity = [v + a_i * lead for v, a_i in zip(state.velocity, a)]
    roll_rate, pitch_rate, yaw_rate = (_clamp(w, RATE_LIMIT) for w in command.angular_velocity)
    return FullStateSetpoint(
        position=position,
        velocity=velocity,
        acceleration=a,
        orientation=list(command.quaternion),
        roll_rate=roll_rate,
        pitch_rate=pitch_rate,
        yaw_rate=yaw_rate,
    )
