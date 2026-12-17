"""Thrust-and-rates setpoints (topic <cf_name>/cmd_thrust_rates) for the stock PID controller.

uav-control-stack's cf_bridge (command_interface thrust_and_rates) sends
[roll_rate, pitch_rate, yaw_rate, thrust] already in the firmware's units and signs: rates in
deg/s (pitch negated: the PID's rate loop tracks it against -gyro.y) and the base thrust of every
motor as the 0 ... 65535 command word. They go to the Crazyflie as a generic commander "manual"
packet (type 11) with rate = true, which the PID controller (stabilizer.controller 1) flies in
rate mode: roll and pitch rates directly, the yaw rate integrated into its yaw setpoint.

The packet is packed here rather than with cflib's send_setpoint_manual, which maps a thrust
percentage onto 10001 ... 60000 (no thrust below ~15 %) and negates the pitch.
No ROS here, so it can be tested on its own.
"""

from dataclasses import dataclass
import math
import struct

RATE_COMMAND_SIZE = 4
TYPE_MANUAL = 11  # crtp_commander_generic.c packet_type manualType
MAX_THRUST = 65535
MAX_RATE = 2000.0  # [deg/s] beyond any sane command (the gyro's range)


@dataclass
class RateCommand:
    roll_rate: float  # [deg/s]
    pitch_rate: float  # [deg/s], firmware sign
    yaw_rate: float  # [deg/s]
    thrust: int  # 0 ... 65535


def parse_rate_command(data):
    """The RateCommand of a cmd_thrust_rates message's data, or None if malformed."""
    if len(data) != RATE_COMMAND_SIZE:
        return None
    values = [float(v) for v in data]
    if not all(math.isfinite(v) for v in values):
        return None
    roll, pitch, yaw, thrust = values
    if max(abs(roll), abs(pitch), abs(yaw)) > MAX_RATE or not 0.0 <= thrust <= MAX_THRUST:
        return None
    return RateCommand(roll, pitch, yaw, int(round(thrust)))


def manual_packet_data(command):
    """Payload of the generic commander's manual packet (rate mode) for `command`."""
    return struct.pack(
        '<BfffHB',
        TYPE_MANUAL,
        command.roll_rate,
        command.pitch_rate,
        command.yaw_rate,
        command.thrust,
        1,
    )
