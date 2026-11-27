"""Display decimation for report.html: Largest-Triangle-Three-Buckets (NumPy).

`decimate(x, y, cap)` thins one series to about `cap` points for drawing. NaN
values are gaps: each unbroken run of finite samples is thinned on its own (with
a share of the cap proportional to its length) and runs stay separated by one
NaN, so lines still break there. Every run keeps its first and last point and its
minimum and maximum (plain LTTB usually but not always keeps the extremes), so a
decimated chart never hides a peak. Series at or under the cap are returned
unthinned (consecutive NaNs collapsed to one).
"""
from __future__ import annotations

import numpy as np


def _runs(finite: np.ndarray) -> list[tuple[int, int]]:
    """[start, stop) of each run of True."""
    edges = np.diff(np.concatenate([[0], finite.astype(np.int8), [0]]))
    return list(zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)))


def lttb_indices(x: np.ndarray, y: np.ndarray, points: int) -> np.ndarray:
    """Indices LTTB keeps from finite x, y (x increasing), including both ends."""
    n = x.size
    if points >= n or n <= 2:
        return np.arange(n)
    points = max(points, 3)
    edges = np.linspace(1, n - 1, points - 1).astype(int)     # buckets between the two ends
    keep = np.empty(points, dtype=int)
    keep[0], keep[-1] = 0, n - 1
    a = 0
    for i in range(points - 2):
        lo, hi = edges[i], max(edges[i + 1], edges[i] + 1)
        nlo, nhi = edges[i + 1], (edges[i + 2] if i + 2 < edges.size else n)
        if nhi <= nlo:
            nlo, nhi = n - 1, n
        cx, cy = x[nlo:nhi].mean(), y[nlo:nhi].mean()
        bx, by = x[lo:hi], y[lo:hi]
        area = np.abs((x[a] - cx)*(by - y[a]) - (x[a] - bx)*(cy - y[a]))
        a = lo + int(np.argmax(area))
        keep[i + 1] = a
    return np.unique(keep)


def decimate(x, y, cap: int) -> tuple[np.ndarray, np.ndarray, bool]:
    """(x, y, thinned) with about `cap` finite points; see the module docstring."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    finite = np.isfinite(x) & np.isfinite(y)
    runs = _runs(finite)
    total = int(np.count_nonzero(finite))
    thin = total > cap
    xs, ys = [], []
    for number, (start, stop) in enumerate(runs):
        if number:
            xs.append(np.array([np.nan]))
            ys.append(np.array([np.nan]))
        rx, ry = x[start:stop], y[start:stop]
        if thin:
            budget = max(2, int(round(cap*(stop - start)/total)))
            index = lttb_indices(rx, ry, budget)
            index = np.union1d(index, [int(np.argmin(ry)), int(np.argmax(ry)), 0, ry.size - 1])
            rx, ry = rx[index], ry[index]
        xs.append(rx)
        ys.append(ry)
    if not xs:
        return np.array([]), np.array([]), False
    return np.concatenate(xs), np.concatenate(ys), thin
