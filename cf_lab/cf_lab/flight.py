"""One flight, in the SITL or in the arena: take off, fly the student's stack, land, report.

Only `_start_drone` and `_confirm` differ between the targets.
"""

import argparse
import json
import pathlib
import queue
import shlex
import signal
import subprocess
import sys
import threading
import time
import traceback

from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from cf_lab import clearance, report, setup_files
from cf_lab.api import load_stack, Vehicle
from cf_lab.monitor import Monitor
from cf_lab.processes import Processes
from cf_lab.static_checks import check_controller, check_trajectory

LAB = pathlib.Path('/lab')
DEFAULT_STACK = 'student_stack.my_stack:MyStack'
STREAM_STOPPED = "the controller's command stream stopped"  # cf_bridge's words
INTERRUPTED = 'interrupted'
MIN_BATTERY = 3.9  # [V] before take-off
BAG_TOPICS = [
    '/cf_1/odometry', '/cf_1/cmd_acceleration', '/cf_1/motor_pwm', '/cf_1/status', '/mocap/poses',
    '/poses', '/uav_control/odometry', '/uav_control/reference', '/uav_control/motor_thrusts',
    '/uav_control/thrust_and_torque', '/sim/ground_truth']


class Abort(Exception):
    """The flight cannot go on; the message is for the student."""


def executable(package, name):
    return pathlib.Path(get_package_prefix(package)) / 'lib' / package / name


def say(text):
    print(f'[{time.strftime("%H:%M:%S")}] {text}', flush=True)


class Flight:
    def __init__(self, args, name):
        self.args = args
        self.config = LAB / 'config'
        self.vehicle = Vehicle.load(self.config / 'vehicle.yaml')
        self.limits = setup_files.load(self.config / 'limits.yaml')
        self.arena = setup_files.load(self.config / 'arena.yaml')
        self.name = name
        self.run_dir = LAB / 'flights' / f'{time.strftime("%Y-%m-%d_%H-%M-%S")}-{name}'
        self.start = None
        self.landing_reason = None
        self.landed = threading.Event()
        self.land_requested = False
        self.keys = queue.Queue()

    # Before the flight

    def check_stack(self):
        """Static checks; also finds the start of the trajectory."""
        if self.args.cmd:
            self.start = np.array(self.args.start)
            say('A command instead of a Stack: no static checks of signs and trajectory')
            return
        try:
            problems = check_trajectory(self._load(), self.limits)
            problems = problems or check_controller(self._load, self.vehicle)
            self.start = np.array(self._load().reference(0.0).position, dtype=float)
        except Exception as error:  # student code: anything can happen
            traceback.print_exc()
            raise Abort(f'your stack does not load: {type(error).__name__}: {error}') from error
        if problems:
            raise Abort('static checks failed:\n' + '\n'.join(f'  - {p}' for p in problems))
        say('Static checks passed (trajectory limits, signs, units)')

    def _load(self):
        return load_stack(self.args.stack, self.vehicle)

    def _start_drone(self):
        """Start what stands for the drone and the mocap; return the link's URI."""
        if self.args.target == 'arena':
            return self.arena['uri']
        return self._start_simulation()

    def _start_simulation(self):
        profile = setup_files.load(self.config / 'profiles.yaml')[self.args.profile]
        model = self.run_dir / 'crazyflie.sdf'
        model.write_text(setup_files.simulated_model(self.vehicle, profile))
        gazebo_env = {'GZ_SIM_SYSTEM_PLUGIN_PATH': '/opt/crazysim'}
        firmware_up = threading.Event()
        self.processes.start(
            'gazebo', ['gz', 'sim', '-s', '-r', setup_files.SIM / 'arena.sdf', '-v', '3'],
            lambda line: 'firmware handshake' in line and firmware_up.set(), gazebo_env)
        if self.args.gui:
            self.processes.start('gazebo_gui', ['gz', 'sim', '-g'], env=gazebo_env)
        self._spawn(model)
        self.processes.start('firmware', ['/opt/crazysim/cf2', '19950'])
        # cflib never repeats a packet lost over UDP: connect only to a firmware that listens
        if not firmware_up.wait(20):
            raise Abort('the simulated firmware does not start: see firmware.log, gazebo.log')
        time.sleep(2.0)
        self.processes.start('radio_link', [
            executable('cf_lab', 'radio_link'), '--listen', 19850, '--firmware', 19860,
            '--delay', profile['link_delay'], '--jitter', profile['link_jitter']])
        self.processes.start('mocap', [
            executable('cf_lab', 'mocap_sim'), '--noise', profile['mocap_noise'],
            '--latency', profile['mocap_latency'], '--dropout', profile['mocap_dropout']])
        return 'udp://127.0.0.1:19850'

    def _spawn(self, model):
        """Put the drone into the simulated arena, as soon as Gazebo answers."""
        x, y, _ = self.arena['initial_position']
        request = (f'sdf_filename: "{model}", name: "crazyflie", '
                   f'pose: {{position: {{x: {x}, y: {y}, z: 0.02}}}}')
        for _ in range(30):
            answer = subprocess.run(
                ['gz', 'service', '-s', '/world/arena/create', '--reqtype',
                 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean', '--timeout', '2000',
                 '--req', request], capture_output=True, text=True)
            if 'data: true' in answer.stdout:
                return
            time.sleep(0.5)
        raise Abort('Gazebo does not start: see gazebo.log')

    def _connect(self, uri):
        setup_files.write(self.config, self.run_dir, uri, self.arena['initial_position'])
        for name, node, script in (
                ('offset_marker', 'offset_marker', 'offset_marker.py'),
                ('server', 'crazyflie_server', 'crazyflie_server_reconnect.py')):
            self.processes.start(name, [
                executable('cf_autonomy', script), '--ros-args', '-r', f'__node:={node}',
                '--params-file', self.run_dir / f'{name}.yaml'])
        say(f'Connecting to {uri}')
        self._wait(self.monitor.ready, 60,
                   'no odometry or no motion capture: see server.log, mocap.log')
        # The Kalman filter must agree with the mocap before take-off
        expected = np.array(self.arena['initial_position'][:2])
        self._wait(lambda: self.monitor.odometry_rate() > 80
                   and np.linalg.norm(self.monitor.state.position[:2] - expected) < 0.3, 20,
                   'the onboard estimate is not at initial_position (config/arena.yaml), or '
                   'odometry arrives below 80 Hz')

    def _confirm(self):
        if self.args.target != 'arena':
            return
        self._wait(lambda: self.monitor.battery is not None, 5, 'no battery status')
        if self.monitor.battery < MIN_BATTERY:
            raise Abort(f'battery {self.monitor.battery:.2f} V: charge it above {MIN_BATTERY} V')
        position = self.monitor.state.position.round(2)
        print(f'\n  Drone at {position} m, battery {self.monitor.battery:.2f} V, '
              f'mass {self.vehicle.mass * 1e3:.0f} g.\n'
              f'  It takes off to 1 m, flies to {self.start.round(2)} and starts your stack.\n'
              '  Net closed, everybody outside, goggles on?\n'
              '  In flight: Enter = land, k + Enter = MOTORS OFF.\n\n'
              '  Type FLY to take off: ', end='', flush=True)
        if self.keys.get() != 'FLY':
            raise Abort('not confirmed')

    # In flight

    def _wait(self, condition, timeout, message):
        """Wait for condition() while watching keys, processes and the flight."""
        deadline = time.monotonic() + timeout
        while not condition():
            self._watch()
            if time.monotonic() > deadline:
                raise Abort(message)
            time.sleep(0.02)

    def _watch(self):
        if self.monitor.crash:
            raise Abort(f'{self.monitor.crash}: motors stopped')
        if self.landing_reason:
            raise Abort(f'the bridge landed the drone: {self.landing_reason}')
        # The stack may end: _wait_for_end() handles that
        died = [name for name in self.processes.died() if name != 'stack']
        if died:
            raise Abort(f'{died[0]} ended unexpectedly: see {died[0]}.log')
        if self.monitor.armed:
            self._handle_keys()

    def _handle_keys(self):
        try:
            key = self.keys.get_nowait()
        except queue.Empty:
            return
        if key.lower() == 'k':
            self.monitor.emergency()
            raise Abort('MOTORS OFF requested')
        self.land_requested = True
        raise Abort('landing requested')

    def _on_bridge_line(self, line):
        if 'Landing: ' in line:
            self.landing_reason = line.split('Landing: ', 1)[1]
        elif 'Landed' in line:
            self.landed.set()

    def _stack_command(self):
        if self.args.cmd:
            return shlex.split(self.args.cmd)
        return [executable('cf_lab', 'run_stack'), self.args.stack, self.config / 'vehicle.yaml',
                self.run_dir / 'timing.json']

    def _fly(self):
        """Return the outcome: (completed, text)."""
        self.monitor.armed = True
        self.processes.start('converter', [
            executable('cf_lab', 'converter'), '--ros-args',
            '--params-file', self.config / 'vehicle.yaml',
            '--params-file', self.config / 'converter.yaml'])
        self.processes.start('bridge', [
            executable('cf_bridge', 'cf_bridge'), '--ros-args',
            '--params-file', self.config / 'vehicle.yaml',
            '--params-file', self.run_dir / 'bridge.yaml'], self._on_bridge_line)
        say('Taking off')
        self._wait(lambda: self.monitor.taken_off, 20, 'the take-off did not finish')
        say(f'Flying to the start {self.start.round(2)}')
        self.monitor.go_to(self.start)
        self._wait(lambda: self.monitor.settled(self.start), 20, 'the drone did not settle there')
        say('Your stack takes over')
        self.monitor.stack_flies = True
        stack = self.processes.start('stack', self._stack_command())
        self._wait_for_end(stack)
        self.processes.stop(stack)
        if stack.returncode != 0:
            log = (self.run_dir / 'stack.log').read_text().strip().splitlines()
            return False, f'your stack failed: {log[-1] if log else "see stack.log"}'
        return True, 'flew the whole trajectory and landed'

    def _wait_for_end(self, stack):
        """Wait until the stack exits, while watching keys, processes and the flight."""
        while stack.poll() is None:
            if self.landing_reason == STREAM_STOPPED:
                try:
                    stack.wait(1.0)  # at its regular end the stack just needs a moment to exit
                except subprocess.TimeoutExpired:
                    raise Abort('your stack stopped sending commands for more than 0.1 s '
                                '(too slow?)') from None
                return
            self._watch()
            time.sleep(0.02)

    def _bring_down(self):
        """Wait for the landing, asking for it if the bridge has not started one."""
        if self.monitor.crash or not self.monitor.armed:
            return
        deadline = time.monotonic() + 15
        next_request = time.monotonic() + (0 if self.land_requested else 0.5)
        while not self.landed.is_set() and time.monotonic() < deadline:
            if not self.landing_reason and time.monotonic() > next_request:
                self.monitor.land()
                next_request = time.monotonic() + 1.0
            if self.monitor.crash:
                return
            if not self.keys.empty() and self.keys.get().lower() == 'k':
                self.monitor.emergency()
                return
            time.sleep(0.02)

    # The whole flight

    def run(self):
        """Fly and return the result dict."""
        self.check_stack()
        self.run_dir.mkdir(parents=True)
        self.processes = Processes(self.run_dir)
        # Ctrl-C must land the drone, not stop this process' ROS communication
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.monitor = Monitor(self.vehicle)
        executor = SingleThreadedExecutor()
        executor.add_node(self.monitor)
        spinner = threading.Thread(target=self._spin, args=(executor,), daemon=True)
        spinner.start()
        completed = False
        try:
            self._connect(self._start_drone())
            self._confirm()
            self.processes.start('rosbag', [
                'ros2', 'bag', 'record', '-o', self.run_dir / 'bag', '--topics', *BAG_TOPICS])
            completed, outcome = self._fly()
        except Abort as abort:
            outcome = str(abort)
        except KeyboardInterrupt:
            self.land_requested = True
            outcome = INTERRUPTED
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl-C must not stop the landing
        self.monitor.stack_flies = False
        if self.monitor.armed:
            say('Landing' if completed else f'{outcome[0].upper()}{outcome[1:]}')
        self._bring_down()
        if completed and self.monitor.crash:
            completed, outcome = False, f'{self.monitor.crash} while landing'
        elif completed and not self.landed.is_set():
            completed, outcome = False, 'the landing did not finish'
        self.monitor.armed = False
        self.processes.stop_all()
        rclpy.shutdown()
        spinner.join(2)
        signal.signal(signal.SIGINT, signal.default_int_handler)
        return self._report(completed, outcome)

    def _report(self, completed, outcome):
        """Evaluate the flight, save its files and return the result dict."""
        timing = self.run_dir / 'timing.json'
        result = report.evaluate({
            'name': self.name, 'outcome': outcome, 'completed': completed,
            'control_time': json.loads(timing.read_text())['p99'] if timing.exists() else None,
        }, self.monitor, self.vehicle, self.limits)
        report.save(self.run_dir, result, self.monitor)
        return result

    @staticmethod
    def _spin(executor):
        try:
            executor.spin()
        except ExternalShutdownException:
            pass


def read_keys(keys):
    for line in sys.stdin:
        keys.put(line.strip())


def add_stack_arguments(parser):
    parser.add_argument('--stack', default=DEFAULT_STACK, help='package.module:Class')
    parser.add_argument('--cmd', help='your own ROS 2 node instead of a Stack, e.g. '
                                      '"ros2 run my_pkg my_node"')
    parser.add_argument('--start', type=float, nargs=3, default=[0.0, 0.0, 1.0],
                        metavar=('X', 'Y', 'Z'), help='start of the trajectory, with --cmd')


def what_flies(args):
    """The --stack or --cmd a clearance is valid for."""
    return f'{args.cmd} --start {args.start}' if args.cmd else args.stack


def main():
    parser = argparse.ArgumentParser(prog='cf')
    parser.add_argument('target', choices=['sim', 'arena'])
    parser.add_argument('--profile', default='arena', help='simulation: see config/profiles.yaml')
    parser.add_argument('--gui', action='store_true', help='simulation: show Gazebo')
    parser.add_argument('--force', action='store_true',
                        help='arena, instructor only: fly without a passing check')
    add_stack_arguments(parser)
    args = parser.parse_args()
    if args.target == 'arena' and not args.force:
        problem = clearance.problem(LAB, what_flies(args))
        if problem:
            sys.exit(f'NOT CLEARED for the arena: {problem}. Run ./cf check.')
    flight = Flight(args, args.profile if args.target == 'sim' else 'ARENA')
    signal.signal(signal.SIGTERM, signal.default_int_handler)  # `docker stop` lands, too
    threading.Thread(target=read_keys, args=(flight.keys,), daemon=True).start()
    try:
        result = flight.run()
    except Abort as abort:
        sys.exit(f'NOT FLOWN: {abort}')
    print(f'\n{report.summary(result)}\n\nFiles: {flight.run_dir.relative_to(LAB)}/')
    sys.exit(0 if result['passed'] else 1)


if __name__ == '__main__':
    main()
