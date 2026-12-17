"""Identify the closed onboard body rate loop of thrust-and-rates flights.

Fits, per body axis, the first-order lag of the MPC model (quadrotor_model.rate_loop_dynamics),
w_dot = (w_cmd(t - d) - w) / tau, to the commanded and the measured body rates by output error:
the model is simulated from the commands alone (exact discretisation on a 1 ms grid, commands held
between messages) and compared with the measured rates.

The measured rates are those the controller saw (odometry: estimator delay and noise included,
which the MPC model must cover as well). Two fits per axis:
- tau with d = 0: what mpc_params.rate_time_constant can represent today (the lag absorbs the
  delay);
- tau and the dead time d: for a delay-aware model or delay compensation.

Usage:
    # offline_sim output (measured_trajectory.csv with wx_cmd, wy_cmd, wz_cmd)
    python3 identify_rate_loop.py /tmp/rates_cf_circle
    # experiment directory with a rosbag (uav_control/odometry, uav_control/thrust_and_rates)
    python3 identify_rate_loop.py experiments/<timestamp>-crazyflie-mpc [--plot fit.png]
"""

# -------------------------------------------------------------------------------
# Copyright (c) 2026 Hubert Szolc, EPAS Group, AGH University of Krakow
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

import argparse
from dataclasses import dataclass
from pathlib import Path
import sys

import numpy as np
import pandas as pd
from scipy.optimize import minimize_scalar

AXES = ('x', 'y', 'z')
GRID_STEP = 1e-3  # [s] simulation grid
TAU_BOUNDS = (0.003, 0.5)  # [s]


@dataclass
class RateData:
    """Measured body rates and the commands, times in seconds."""

    time: np.ndarray  # (N,) of the measurements
    rates: np.ndarray  # (N, 3) measured [rad/s]
    command_time: np.ndarray  # (M,) of the commands
    commands: np.ndarray  # (M, 3) commanded [rad/s]


@dataclass
class AxisFit:
    tau: float  # [s]
    delay: float  # [s]
    rms: float  # [rad/s] of the output error
    explained: float  # 1 - var(error) / var(measured)


def load_offline(directory: Path, true_rates: bool = False) -> RateData:
    """Rates of an offline_sim flight (the commands act from their tick until the next one).

    By default the rates the controller saw (measured_trajectory.csv: delayed, noisy), as in a
    real flight; `true_rates`: the simulator's (extracted_trajectory.csv).
    """
    csv = pd.read_csv(directory / 'measured_trajectory.csv')
    missing = {'wx_cmd', 'wy_cmd', 'wz_cmd'} - set(csv.columns)
    if missing:
        raise ValueError(f'{directory}: not a thrust-and-rates flight (no {sorted(missing)})')
    time = csv['timestamp'].to_numpy() * 1e-6
    rates = pd.read_csv(directory / 'extracted_trajectory.csv') if true_rates else csv
    return RateData(
        time=time,
        rates=rates[['wx', 'wy', 'wz']].to_numpy(),
        command_time=time,
        commands=csv[['wx_cmd', 'wy_cmd', 'wz_cmd']].to_numpy(),
    )


def load_rosbag(directory: Path) -> RateData:
    """Rates of a recorded flight: odometry and uav_control/thrust_and_rates."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from extract_trajectory import read_rosbag  # needs ROS (rclpy)

    bags = [directory] if any(directory.glob('*.db3')) else sorted(directory.glob('**/*.db3'))
    if not bags:
        raise FileNotFoundError(f'{directory}: no rosbag (.db3) and no measured_trajectory.csv')
    bag = bags[0] if bags[0].is_dir() else bags[0].parent
    data = read_rosbag(bag)

    def topic(name):
        return next((v for k, v in data.items() if k.endswith(name)), None)

    odometry = topic('uav_control/odometry')
    commands = topic('uav_control/thrust_and_rates')
    if not odometry or not commands:
        raise ValueError(f'{bag}: needs uav_control/odometry and uav_control/thrust_and_rates')

    def stamp(msg) -> float:
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    rates = np.array(
        [[m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z]
         for _, m in odometry]
    )
    command_values = np.array(
        [[m.body_rates.x, m.body_rates.y, m.body_rates.z] for _, m in commands]
    )
    firmware = topic('rate_debug')
    if firmware:
        report_firmware_gains(
            np.array([stamp(m) for _, m in firmware]),
            np.array([list(m.values) for _, m in firmware]),
            np.array([m.timestamp * 1e-6 for _, m in commands]),
            command_values,
        )
    return RateData(
        time=np.array([stamp(m) for _, m in odometry]),
        rates=rates,
        command_time=np.array([m.timestamp * 1e-6 for _, m in commands]),
        commands=command_values,
    )


def report_firmware_gains(time, values, command_time, commands) -> None:
    """Print the gains of the firmware's rate loop from its rate_debug log block.

    values: the PID's desired roll, pitch, yaw rates and gyro x, y, z [deg/s]. sent -> desired
    checks units and signs (+1, -1 for the pitch, +1); gyro / desired is the static gain of the
    onboard loop (the pitch is tracked against -gyro.y), 1 for a loop that reaches its setpoint.
    """
    keep = (time > command_time[0] + 0.2) & (time < command_time[-1])
    if keep.sum() < 50:
        return
    print('firmware rate loop (rate_debug): gain = least-squares slope')
    for axis, name in enumerate(AXES):
        sent = np.interp(time[keep], command_time, np.degrees(commands[:, axis]))
        desired, gyro = values[keep, axis], values[keep, 3 + axis]
        if axis == 1:
            gyro = -gyro

        def slope(x, y):
            return float(np.dot(x, y) / np.dot(x, x)) if np.dot(x, x) > 0 else float('nan')

        print(
            f'  {name}: desired / sent {slope(sent, desired):+.2f}   '
            f'gyro / desired {slope(desired, gyro):+.2f}   '
            f'max |sent| {np.abs(sent).max():.1f} deg/s'
        )


def flying_window(data: RateData) -> RateData:
    """Keep the measurements between the first and the last command."""
    start, end = data.command_time[0], data.command_time[-1]
    keep = (data.time >= start) & (data.time <= end)
    if keep.sum() < 50:
        raise ValueError('fewer than 50 measurements while commands arrive')
    return RateData(data.time[keep], data.rates[keep], data.command_time, data.commands)


def simulate(grid, command_on_grid, initial, tau, delay_steps):
    """First-order response on the grid to the command delayed by delay_steps grid steps."""
    a = np.exp(-GRID_STEP / tau)
    delayed = np.concatenate((np.full(delay_steps, command_on_grid[0]), command_on_grid))
    delayed = delayed[: len(grid)]
    y = np.empty(len(grid))
    y[0] = initial
    for k in range(len(grid) - 1):
        y[k + 1] = a * y[k] + (1.0 - a) * delayed[k]
    return y


def fit_axis(data: RateData, axis: int, max_delay: float, fit_delay: bool) -> AxisFit:
    """Output-error fit of tau (and the delay) of one axis."""
    grid = np.arange(data.time[0], data.time[-1], GRID_STEP)
    # commands held from their arrival until the next one
    index = np.searchsorted(data.command_time, grid, side='right') - 1
    command_on_grid = data.commands[np.clip(index, 0, None), axis]
    measured = data.rates[:, axis]
    samples = np.clip(np.round((data.time - grid[0]) / GRID_STEP).astype(int), 0, len(grid) - 1)

    def error(tau, delay_steps):
        y = simulate(grid, command_on_grid, measured[0], tau, delay_steps)
        return y[samples] - measured

    def best_tau(delay_steps):
        result = minimize_scalar(
            lambda tau: float(np.mean(error(tau, delay_steps) ** 2)),
            bounds=TAU_BOUNDS,
            method='bounded',
            options={'xatol': 1e-4},
        )
        return result.x, result.fun

    delays = range(0, int(round(max_delay / GRID_STEP)) + 1, 2) if fit_delay else [0]
    best = min(((d, *best_tau(d)) for d in delays), key=lambda item: item[2])
    delay_steps, tau, mse = best
    residual = error(tau, delay_steps)
    variance = float(np.var(measured))
    return AxisFit(
        tau=float(tau),
        delay=delay_steps * GRID_STEP,
        rms=float(np.sqrt(mse)),
        explained=1.0 - float(np.var(residual)) / variance if variance > 0 else float('nan'),
    )


def plot(data: RateData, fits: list[AxisFit], path: Path) -> None:
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for axis, (ax, fit) in enumerate(zip(axes, fits)):
        grid = np.arange(data.time[0], data.time[-1], GRID_STEP)
        index = np.clip(np.searchsorted(data.command_time, grid, side='right') - 1, 0, None)
        command = data.commands[index, axis]
        delay_steps = int(round(fit.delay / GRID_STEP))
        y = simulate(grid, command, data.rates[0, axis], fit.tau, delay_steps)
        t0 = data.time[0]
        ax.plot(grid - t0, command, label='commanded', lw=0.8)
        ax.plot(data.time - t0, data.rates[:, axis], label='measured', lw=0.8)
        label = f'model (tau {fit.tau * 1e3:.0f} ms, d {fit.delay * 1e3:.0f} ms)'
        ax.plot(grid - t0, y, label=label, lw=0.8)
        ax.set_ylabel(f'w_{AXES[axis]} [rad/s]')
        ax.legend(loc='upper right', fontsize=8)
    axes[-1].set_xlabel('time [s]')
    fig.tight_layout()
    fig.savefig(path, dpi=120)


def main():
    parser = argparse.ArgumentParser(
        description='Fit the first-order body rate loop of a thrust-and-rates flight.',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument('directory', type=Path, help='offline_sim output or experiment directory')
    parser.add_argument(
        '--max-delay', type=float, default=0.08, help='[s] largest dead time tried'
    )
    parser.add_argument('--plot', type=Path, help='write a plot of the delay-aware fit here')
    parser.add_argument(
        '--true-rates',
        action='store_true',
        help='offline_sim: fit the true rates of the simulator instead of the measured ones',
    )
    args = parser.parse_args()

    if (args.directory / 'measured_trajectory.csv').exists() and not any(
        args.directory.glob('**/*.db3')
    ):
        data = load_offline(args.directory, args.true_rates)
    else:
        data = load_rosbag(args.directory)
    data = flying_window(data)

    no_delay = [fit_axis(data, axis, 0.0, fit_delay=False) for axis in range(3)]
    with_delay = [fit_axis(data, axis, args.max_delay, fit_delay=True) for axis in range(3)]
    print(f'{len(data.time)} measurements over {data.time[-1] - data.time[0]:.1f} s')
    print('axis | tau (d = 0) [ms]  rms [rad/s]  explained | tau [ms]  d [ms]  rms  explained')
    for axis in range(3):
        a, b = no_delay[axis], with_delay[axis]
        print(
            f'  {AXES[axis]}  | {a.tau * 1e3:8.1f}       {a.rms:8.3f}    {a.explained:6.3f}   |'
            f' {b.tau * 1e3:7.1f} {b.delay * 1e3:6.0f} {b.rms:7.3f} {b.explained:6.3f}'
        )
    taus = ', '.join(f'{fit.tau:.3f}' for fit in no_delay)
    print(f'\nmpc_params.rate_time_constant: [{taus}]  # fit with d = 0')
    if args.plot:
        plot(data, with_delay, args.plot)
        print(f'Plot: {args.plot}')


if __name__ == '__main__':
    main()
