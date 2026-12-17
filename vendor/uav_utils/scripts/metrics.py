"""Script for computing metrics quality of the trajectory tracking."""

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

import numpy as np


def _accumulated_cost(s1: np.ndarray, s2: np.ndarray, squared: bool) -> float:
    """Smallest sum of point distances (squared distances if squared) over the warping paths.

    The recursion cost[i, j] = d(i, j) + min(cost[i - 1, j], cost[i, j - 1], cost[i - 1, j - 1])
    evaluated one anti-diagonal (i + j = k) at a time, vectorised over i: O(n m) work but only
    n + m numpy steps, so flights of thousands of samples take seconds instead of minutes.
    """
    s1, s2 = np.asarray(s1, dtype=float), np.asarray(s2, dtype=float)
    n, m = len(s1), len(s2)
    before_last = np.full(n + 1, np.inf)  # diagonal k - 2, indexed by i
    before_last[0] = 0.0
    last = np.full(n + 1, np.inf)  # diagonal k - 1
    for k in range(2, n + m + 1):
        i = np.arange(max(1, k - m), min(n, k - 1) + 1)
        d = np.sum((s1[i - 1] - s2[k - i - 1]) ** 2, axis=1)
        if not squared:
            d = np.sqrt(d)
        current = np.full(n + 1, np.inf)
        current[i] = d + np.minimum(np.minimum(last[i - 1], last[i]), before_last[i - 1])
        before_last, last = last, current
    return float(last[n])


def dtw(s1: np.ndarray, s2: np.ndarray) -> float:
    """Compute DTW distance between two multi-dimensional sequences.

    Parameters
    ----------
    s1 : np.ndarray
        First sequence of shape (n, d), where n is the number of time steps and d is the number \
        of dimensions.
    s2 : np.ndarray
        Second sequence of shape (m, d), where m is the number of time steps and d is the number \
        of dimensions.

    Returns
    -------
    float
        DTW distance between the two sequences.
    """
    return _accumulated_cost(s1, s2, squared=False)


def tslearn_dtw(s1: np.ndarray, s2: np.ndarray) -> float:
    """Compute the DTW of KNODE-MPC (Chee et al.): tslearn.metrics.dtw.

    The square root of the smallest sum of squared point distances over the warping paths (dtw()
    sums the distances themselves), as uav_offline_sim's dtw_distance. Sequences of shape (n, d)
    and (m, d).
    """
    return float(np.sqrt(_accumulated_cost(s1, s2, squared=True)))
