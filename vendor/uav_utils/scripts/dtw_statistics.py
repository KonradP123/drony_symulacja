"""Median and 25th / 75th percentiles of the tracking error over repeated runs.

The statistics of KNODE-MPC's physical experiments (Chee et al., Figs. 6-7): per run the DTW
(tslearn) between the planned and the flown positions in the plane (x, y) — the paper's metric —
and in 3D, and the position RMSE; per group of runs the median with the 25th and 75th
percentiles, and the change of the median against a baseline group (the paper's "% vs nominal
MPC"). Each run is an experiment directory with reference_trajectory.csv and
extracted_trajectory.csv (extract_trajectory.py), aligned as compare_trajectories.py does.

Usage:
    python3 dtw_statistics.py --group mpc EXP [EXP ...] --group knode_mpc EXP [...] \
        [--baseline mpc] [--csv runs.csv]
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
# -------------------------------------------------------------------------------

import argparse
import csv
from pathlib import Path

from compare_trajectories import align, load_actual, load_ref, POS_COLS
from metrics import tslearn_dtw
import numpy as np

METRICS = ('planar_dtw', 'dtw', 'rmse')


def run_metrics(experiment: Path) -> dict:
    """Planar and 3D DTW [m] and position RMSE [m] of one experiment directory."""
    reference = experiment / 'reference_trajectory.csv'
    flown = experiment / 'extracted_trajectory.csv'
    for path in (reference, flown):
        if not path.exists():
            raise FileNotFoundError(
                f'{path} is missing (record:=true writes the reference; run extract_trajectory.py '
                'for the flown trajectory)'
            )
    df = align(load_ref(reference), load_actual(flown))
    planned = df[POS_COLS].to_numpy()
    actual = df[[f'act_{c}' for c in POS_COLS]].to_numpy()
    return {
        'planar_dtw': tslearn_dtw(planned[:, :2], actual[:, :2]),
        'dtw': tslearn_dtw(planned, actual),
        'rmse': float(np.sqrt(np.mean(np.sum((planned - actual) ** 2, axis=1)))),
        'samples': len(df),
    }


def quartiles(values) -> tuple[float, float, float]:
    """(median, 25th percentile, 75th percentile), numpy's linear interpolation."""
    median, low, high = np.percentile(values, [50, 25, 75])
    return float(median), float(low), float(high)


def summarize(groups: dict[str, list[Path]], baseline: str | None = None) -> dict:
    """Return per group the runs' metrics and the quartiles of each metric.

    With a baseline group, also the change of the median planar DTW against the baseline's [%].
    """
    if baseline is not None and baseline not in groups:
        raise ValueError(f'baseline {baseline!r} is not one of the groups {list(groups)}')
    summary = {}
    for label, experiments in groups.items():
        runs = [{'experiment': str(e), **run_metrics(Path(e))} for e in experiments]
        summary[label] = {
            'runs': len(runs),
            'per_run': runs,
            **{m: quartiles([run[m] for run in runs]) for m in METRICS},
        }
    if baseline is not None:
        reference = summary[baseline]['planar_dtw'][0]
        for group in summary.values():
            group['change'] = 100.0 * (group['planar_dtw'][0] / reference - 1.0)
    return summary


def format_report(summary: dict) -> str:
    """Table of the groups: runs, median [25th, 75th percentile] of each metric, change."""
    header = f'{"group":<16} {"runs":>4}  ' + '  '.join(
        f'{name:<24}' for name in ('planar DTW [m]', 'DTW [m]', 'RMSE [m]')
    )
    if any('change' in group for group in summary.values()):
        header += '  median planar DTW vs baseline'
    lines = [header]
    for label, group in summary.items():
        cells = [f'{m[0]:.4f} [{m[1]:.4f}, {m[2]:.4f}]' for m in (group[k] for k in METRICS)]
        line = f'{label:<16} {group["runs"]:>4}  ' + '  '.join(f'{c:<24}' for c in cells)
        if 'change' in group:
            line += f'  {group["change"]:+.1f} %'
        lines.append(line)
    return '\n'.join(lines)


def write_csv(summary: dict, path: Path) -> None:
    """One row per run: group, experiment and its metrics."""
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['group', 'experiment', *METRICS, 'samples'])
        for label, group in summary.items():
            for run in group['per_run']:
                writer.writerow(
                    [label, run['experiment'], *(f'{run[m]:.6f}' for m in METRICS), run['samples']]
                )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument(
        '--group',
        nargs='+',
        action='append',
        required=True,
        metavar=('LABEL', 'EXPERIMENT'),
        help='a label and its experiment directories (repeat for each group)',
    )
    parser.add_argument('--baseline', help='group whose median the others are compared with')
    parser.add_argument('--csv', type=Path, help='write the metrics of every run here')
    args = parser.parse_args()
    groups = {}
    for label, *experiments in args.group:
        if not experiments:
            parser.error(f'group {label!r} has no experiment directories')
        groups[label] = [Path(e).expanduser() for e in experiments]
    summary = summarize(groups, args.baseline)
    print(format_report(summary))
    if args.csv:
        write_csv(summary, args.csv)


if __name__ == '__main__':
    main()
