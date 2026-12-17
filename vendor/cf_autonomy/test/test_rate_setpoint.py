"""Tests of the thrust-and-rates setpoints.

Run from cf_autonomy/: python3 -m unittest discover -s test
"""

import math
import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from cf_autonomy.rate_setpoint import (  # noqa: E402
    TYPE_MANUAL,
    manual_packet_data,
    parse_rate_command,
)


class ParseRateCommandTest(unittest.TestCase):

    def test_valid_command(self):
        command = parse_rate_command([57.3, -28.6, 10.0, 20000.4])
        self.assertAlmostEqual(command.roll_rate, 57.3, places=4)
        self.assertAlmostEqual(command.pitch_rate, -28.6, places=4)
        self.assertEqual(command.thrust, 20000)

    def test_malformed_commands_are_rejected(self):
        self.assertIsNone(parse_rate_command([0.0, 0.0, 0.0]))
        self.assertIsNone(parse_rate_command([math.nan, 0.0, 0.0, 1000.0]))
        self.assertIsNone(parse_rate_command([0.0, 0.0, 0.0, 70000.0]))
        self.assertIsNone(parse_rate_command([0.0, 0.0, 0.0, -1.0]))
        self.assertIsNone(parse_rate_command([5000.0, 0.0, 0.0, 1000.0]))


class ManualPacketTest(unittest.TestCase):

    def test_layout_of_the_firmware_manual_packet(self):
        # crtp_commander_generic.c: type, then struct manualPacket_s (packed)
        data = manual_packet_data(parse_rate_command([1.5, -2.5, 3.5, 30000.0]))
        self.assertEqual(len(data), 1 + 3 * 4 + 2 + 1)
        packet_type, roll, pitch, yaw, thrust, rate = struct.unpack('<BfffHB', data)
        self.assertEqual(packet_type, TYPE_MANUAL)
        self.assertEqual((roll, pitch, yaw), (1.5, -2.5, 3.5))  # unchanged: firmware signs
        self.assertEqual(thrust, 30000)
        self.assertEqual(rate, 1)


if __name__ == '__main__':
    unittest.main()
