"""Tests for the trajectory tracking metrics."""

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

from metrics import dtw, tslearn_dtw  # noqa: E402


def test_identical_sequences_have_zero_distance():
    path = np.random.default_rng(0).normal(size=(50, 3))
    assert dtw(path, path) == pytest.approx(0.0)


def test_time_shift_costs_less_than_pointwise_error():
    t = np.linspace(0.0, 2.0 * np.pi, 100)
    reference = np.stack([np.cos(t), np.sin(t)], axis=1)
    delayed = np.stack([np.cos(t - 0.2), np.sin(t - 0.2)], axis=1)
    pointwise = np.linalg.norm(reference - delayed, axis=1).sum()
    assert dtw(reference, delayed) < 0.5 * pointwise


def test_distance_is_symmetric():
    rng = np.random.default_rng(1)
    a, b = rng.normal(size=(20, 3)), rng.normal(size=(30, 3))
    assert dtw(a, b) == pytest.approx(dtw(b, a))


# tslearn_dtw: expected values of tslearn 0.9.0 tslearn.metrics.dtw() (the DTW of Chee et al.,
# KNODE-MPC), as uav_offline_sim's test_dtw.cpp
LINE = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])


def test_tslearn_dtw_of_identical_sequences_is_zero():
    assert tslearn_dtw(LINE, LINE) == pytest.approx(0.0)


def test_tslearn_dtw_is_the_root_of_the_squared_offsets():
    assert tslearn_dtw(LINE, LINE + [0.0, 1.0, 0.0]) == pytest.approx(np.sqrt(3.0))


def test_tslearn_dtw_matches_tslearn_on_a_lagging_circle():
    t = 0.25 * np.arange(9)
    planned = np.stack([np.cos(t), np.sin(t), np.zeros_like(t)], axis=1)
    flown = np.stack([np.cos(t - 0.3), np.sin(t - 0.3), np.full_like(t, 0.1)], axis=1)
    assert tslearn_dtw(planned, flown) == pytest.approx(0.5464886798261388, abs=1e-12)


def test_tslearn_dtw_handles_sequences_of_different_lengths():
    short = np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
    assert tslearn_dtw(short, LINE) == pytest.approx(1.0)
    assert tslearn_dtw(LINE, short) == pytest.approx(1.0)


def _loop_dtw(s1, s2, squared):
    """Textbook O(n m) recursion: the reference of the vectorised dtw() / tslearn_dtw()."""
    cost = np.full((len(s1) + 1, len(s2) + 1), np.inf)
    cost[0, 0] = 0.0
    for i in range(1, len(s1) + 1):
        for j in range(1, len(s2) + 1):
            d = np.sum((s1[i - 1] - s2[j - 1]) ** 2)
            d = d if squared else np.sqrt(d)
            cost[i, j] = d + min(cost[i - 1, j], cost[i, j - 1], cost[i - 1, j - 1])
    return np.sqrt(cost[-1, -1]) if squared else cost[-1, -1]


@pytest.mark.parametrize('n, m', [(1, 1), (1, 7), (7, 1), (23, 40), (40, 23), (31, 31)])
def test_dtw_matches_the_textbook_recursion(n, m):
    rng = np.random.default_rng(n * 100 + m)
    a, b = rng.normal(size=(n, 3)), rng.normal(size=(m, 3))
    assert dtw(a, b) == pytest.approx(_loop_dtw(a, b, squared=False), rel=1e-12)
    assert tslearn_dtw(a, b) == pytest.approx(_loop_dtw(a, b, squared=True), rel=1e-12)
