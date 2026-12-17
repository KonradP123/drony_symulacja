"""Tests for dtw_statistics (median and quartiles of the tracking error over repeated runs)."""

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

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

from dtw_statistics import format_report, quartiles, run_metrics, summarize  # noqa: E402

COLUMNS = 'x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz'


def write_run(directory: Path, offset=(0.0, 0.0, 0.0), samples=50) -> Path:
    """Write an experiment directory: a reference line flown with a constant position offset."""
    directory.mkdir(parents=True)
    t = np.arange(samples) * 0.01
    reference = [f'time_from_start,{COLUMNS}']
    flown = [f'{COLUMNS},timestamp']
    for i, time in enumerate(t):
        x, y, z = time, 0.0, 1.0
        reference.append(f'{int(time * 1e6)},{x},{y},{z},1,0,0,0,1,0,0,0,0,0')
        fx, fy, fz = x + offset[0], y + offset[1], z + offset[2]
        flown.append(f'{fx},{fy},{fz},1,0,0,0,1,0,0,0,0,0,{1_000_000 + i * 10_000}')
    (directory / 'reference_trajectory.csv').write_text('\n'.join(reference) + '\n')
    (directory / 'extracted_trajectory.csv').write_text('\n'.join(flown) + '\n')
    return directory


def test_run_metrics_of_a_constant_offset(tmp_path):
    # Out of plane only: the planar DTW ignores z, the 3D DTW and the RMSE do not
    metrics = run_metrics(write_run(tmp_path / 'run', offset=(0.0, 0.0, 0.1), samples=50))
    assert metrics['planar_dtw'] == pytest.approx(0.0, abs=1e-12)
    assert metrics['dtw'] == pytest.approx(np.sqrt(50 * 0.1**2))
    assert metrics['rmse'] == pytest.approx(0.1)
    assert metrics['samples'] == 50


def test_run_metrics_needs_both_trajectories(tmp_path):
    run = write_run(tmp_path / 'run')
    (run / 'extracted_trajectory.csv').unlink()
    with pytest.raises(FileNotFoundError, match='extract_trajectory'):
        run_metrics(run)


def test_quartiles_are_the_median_and_the_25th_and_75th_percentiles():
    assert quartiles([4.0, 1.0, 3.0, 2.0, 5.0]) == pytest.approx((3.0, 2.0, 4.0))


def test_summarize_groups_and_compares_medians_with_the_baseline(tmp_path):
    groups = {
        'mpc': [
            write_run(tmp_path / f'mpc{i}', offset=(0.0, 0.1 * (i + 1), 0.0)) for i in range(3)
        ],
        'knode': [write_run(tmp_path / f'knode{i}', offset=(0.0, 0.05, 0.0)) for i in range(2)],
    }
    summary = summarize(groups, baseline='mpc')
    mpc, knode = summary['mpc'], summary['knode']
    assert mpc['runs'] == 3
    assert mpc['planar_dtw'][0] == pytest.approx(np.sqrt(50 * 0.2**2))  # median of 0.1/0.2/0.3
    assert mpc['change'] == pytest.approx(0.0)
    assert knode['change'] == pytest.approx(-75.0)  # 0.05 against 0.2 m: -75 %
    report = format_report(summary)
    assert 'knode' in report and '-75.0 %' in report


def test_summarize_rejects_an_unknown_baseline(tmp_path):
    with pytest.raises(ValueError, match='baseline'):
        summarize({'mpc': [write_run(tmp_path / 'run')]}, baseline='gp_mpc')
