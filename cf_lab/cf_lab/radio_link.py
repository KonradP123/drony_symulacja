"""UDP relay between the crazyflie server and the simulated firmware that delays every packet.

Packets keep their order, as on the radio. Loss is not simulated: the Crazyradio repeats
lost packets, which shows up as delay.
"""

import argparse
from collections import deque
import random
import select
import socket
import time


class DelayLine:
    """First in, first out; each item leaves delay + random(0, jitter) after it entered."""

    def __init__(self, delay, jitter, uniform=random.random):
        self._delay, self._jitter, self._uniform = delay, jitter, uniform
        self._items = deque()
        self._last = 0.0

    def push(self, now, item):
        self._last = max(self._last, now + self._delay + self._jitter * self._uniform())
        self._items.append((self._last, item))

    def pop_due(self, now):
        due = []
        while self._items and self._items[0][0] <= now:
            due.append(self._items.popleft()[1])
        return due

    def wait(self, now):
        """Seconds until the next item leaves (None: empty)."""
        return max(0.0, self._items[0][0] - now) if self._items else None


def relay(server, firmware, up, down):
    """Relay forever between two UDP sockets; `firmware` is connected, `server` bound."""
    client = None
    while True:
        now = time.monotonic()
        waits = [w for w in (up.wait(now), down.wait(now)) if w is not None]
        readable, _, _ = select.select([server, firmware], [], [], min(waits, default=1.0))
        now = time.monotonic()
        if server in readable:
            packet, client = server.recvfrom(64)
            up.push(now, packet)
        if firmware in readable:
            try:
                down.push(now, firmware.recv(64))
            except ConnectionRefusedError:
                pass  # Gazebo is not up yet
        for packet in up.pop_due(now):
            try:
                firmware.send(packet)
            except ConnectionRefusedError:
                pass
        for packet in down.pop_due(now):
            if client:
                server.sendto(packet, client)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--listen', type=int, required=True)
    parser.add_argument('--firmware', type=int, required=True)
    parser.add_argument('--delay', type=float, required=True)
    parser.add_argument('--jitter', type=float, required=True)
    args = parser.parse_args()
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(('127.0.0.1', args.listen))
    firmware = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    firmware.connect(('127.0.0.1', args.firmware))
    relay(server, firmware, DelayLine(args.delay, args.jitter), DelayLine(args.delay, args.jitter))
