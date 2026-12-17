"""The result of a flight: numbers, pass / fail reasons, plot and CSV files."""

import csv
import json

import matplotlib
import numpy as np

from cf_lab import metrics

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

COLUMNS = {
    'odometry': 't x y z vx vy vz qw qx qy qz',
    'reference': 't x y z',
    'truth': 't x y z sim_time',
    'commands': 't m1 m2 m3 m4',
    'setpoints': 't ax ay az qx qy qz qw wx wy wz',
}


def evaluate(flight, monitor, vehicle, limits):
    """Return the result dict of a flight; `flight` holds outcome, completed and control_time."""
    result = dict(flight)
    reasons = [] if flight['completed'] else [flight['outcome']]
    limit = limits['flight']
    if len(monitor.reference) < 10:
        if flight['completed']:
            reasons.append('no uav_control/reference: the tracking error is unknown')
    elif len(monitor.odometry) > 1:
        # The truth where it is known: an error of the onboard estimate counts, too
        result.update(metrics.tracking(monitor.reference, monitor.truth or monitor.odometry))
        if result['rmse'] > limit['max_rmse']:
            reasons.append(f'position RMSE {result["rmse"]:.3f} m > {limit["max_rmse"]} m')
        if result['max_error'] > limit['max_error']:
            reasons.append(f'largest error {result["max_error"]:.3f} m > {limit["max_error"]} m')
    if len(monitor.truth) > 1:
        result['real_time_factor'] = metrics.real_time_factor(monitor.truth)
        if result['real_time_factor'] < limit['min_real_time_factor']:
            reasons.append('this computer is too slow: the simulated drone lived at '
                           f'{result["real_time_factor"]:.2f} x real time, so the result does not '
                           'count. Close other programs, do not use --gui')
    if monitor.commands:
        result['saturation'] = metrics.saturation(
            np.array(monitor.commands)[:, 1:], vehicle.max_motor_thrust)
        if result['saturation'] > limit['max_saturation']:
            reasons.append(f'{result["saturation"]:.0%} of the commands ask a motor for a thrust '
                           f'outside 0 ... {vehicle.max_motor_thrust:.2f} N')
    if (flight.get('control_time') or 0) > limit['max_control_time']:
        reasons.append(f'control() takes {flight["control_time"] * 1e3:.1f} ms (99 %), allowed '
                       f'{limit["max_control_time"] * 1e3:.0f} ms')
    result['reasons'] = reasons
    result['passed'] = not reasons
    return result


def save(run, result, monitor):
    (run / 'result.json').write_text(json.dumps(result, indent=2))
    for name, columns in COLUMNS.items():
        with open(run / f'{name}.csv', 'w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(columns.split())
            writer.writerows(getattr(monitor, name))
    if len(monitor.reference) > 1 and len(monitor.odometry) > 1:
        _plot(run / 'flight.png', result, monitor)


def _plot(path, result, monitor):
    reference, odometry = np.array(monitor.reference), np.array(monitor.odometry)
    start, end = reference[0, 0], reference[-1, 0]
    shown = odometry[(odometry[:, 0] >= start - 1) & (odometry[:, 0] <= end + 1)]
    figure = plt.figure(figsize=(12, 7), layout='constrained')
    grid = figure.add_gridspec(4, 2)
    top = figure.add_subplot(grid[:, 0])
    top.plot(reference[:, 1], reference[:, 2], '--', color='#555555', label='reference')
    top.plot(shown[:, 1], shown[:, 2], color='#1f77b4', label='flown')
    top.set(xlabel='x [m]', ylabel='y [m]', title='From above')
    top.axis('equal')
    top.legend()
    for i, name in enumerate('xyz'):
        axes = figure.add_subplot(grid[i, 1])
        axes.plot(reference[:, 0] - start, reference[:, 1 + i], '--', color='#555555')
        axes.plot(shown[:, 0] - start, shown[:, 1 + i], color='#1f77b4')
        axes.set_ylabel(f'{name} [m]')
    axes = figure.add_subplot(grid[3, 1])
    if monitor.commands:
        commands = np.array(monitor.commands)
        axes.plot(commands[:, 0] - start, commands[:, 1:], linewidth=0.8)
        axes.legend(['M1', 'M2', 'M3', 'M4'], ncols=4, fontsize='small')
    axes.set(xlabel='time [s]', ylabel='your motors [N]')
    rmse = f', RMSE {result["rmse"] * 100:.1f} cm' if 'rmse' in result else ''
    figure.suptitle(f'{result["name"]}: {"PASS" if result["passed"] else "FAIL"}{rmse}')
    figure.savefig(path, dpi=120)
    plt.close(figure)


def summary(result):
    lines = [f'{"PASS" if result["passed"] else "FAIL"}  {result["name"]}: {result["outcome"]}']
    if 'rmse' in result:
        lines.append(f'      position error: RMSE {result["rmse"] * 100:.1f} cm, '
                     f'max {result["max_error"] * 100:.1f} cm')
    if 'saturation' in result:
        lines.append(f'      saturated commands: {result["saturation"]:.1%}')
    if result.get('control_time'):
        lines.append(f'      control() time (99 %): {result["control_time"] * 1e3:.2f} ms')
    lines += [f'      - {reason}' for reason in result['reasons']]
    return '\n'.join(lines)
