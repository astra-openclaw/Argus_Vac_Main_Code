"""Offline static-room scoring from sampled axle poses, independent of scans.

Clearance measures physical separation without planning margin or braking
horizon. Neither contacts nor cleaning between samples are interpolated;
motion per update should be small relative to the 5 cm grid.

For reference reachability we approximate the body as a translating disk
of half-width radius. This may overestimate access around tight bends and
miss sub-grid passages. The assumed 16 cm strip is lateral through the axle,
one cell deep for sampling. Grid alignment and pose jitter affect entries;
these comparative metrics do not establish real cleaning or safety.
"""

import math

import cv2
import numpy as np


_CELL = .05
_HALF_SWATH = .08
_EPS = 1e-12


def _reference(room, radius):
    """Flood four-connected axle cells from start, then allow any strip yaw."""
    x = np.arange(.5 * _CELL, room.width, _CELL)[None, :]
    y = np.arange(.5 * _CELL, room.height, _CELL)[:, None]
    free = ((np.minimum(x, room.width - x) > radius + _EPS)
            & (np.minimum(y, room.height - y) > radius + _EPS))
    for left, bottom, right, top in room.boxes:
        dx = np.maximum(0, np.maximum(left - x, x - right))
        dy = np.maximum(0, np.maximum(bottom - y, y - top))
        free &= dx * dx + dy * dy > (radius + _EPS) ** 2
    for cx, cy, r in room.posts:
        free &= (x - cx) ** 2 + (y - cy) ** 2 > (radius + r + _EPS) ** 2

    # Allow a local snap when rounding puts the start in a blocked cell.
    sx, sy, _ = room.start
    distances = np.where(free, (x - sx) ** 2 + (y - sy) ** 2, np.inf)
    if not distances.size or distances.min() > _CELL ** 2 + _EPS:
        return np.zeros_like(free)
    row, col = np.unravel_index(distances.argmin(), free.shape)
    labels = free.astype(np.uint8)
    cv2.floodFill(labels, None, (int(col), int(row)), 2, flags=4)
    n = int(_HALF_SWATH / _CELL)
    i, j = np.ogrid[-n:n+1, -n:n+1]
    kernel = (i*i + j*j <= (_HALF_SWATH / _CELL) ** 2).astype(np.uint8)
    return cv2.dilate((labels == 2).astype(np.uint8), kernel).astype(bool)


def _rect_gap(dx, dy, a, b):
    """Distance from a point to a centered solid rectangle of half-sizes a,b."""
    return math.hypot(max(0., abs(dx) - a), max(0., abs(dy) - b))


def _clearance(room, envelope, x, y, c, s):
    a = (envelope.front + envelope.rear) / 2
    b = envelope.half_width
    offset = (envelope.front - envelope.rear) / 2
    x, y = x + offset*c, y + offset*s  # body center
    ex, ey = a*abs(c) + b*abs(s), a*abs(s) + b*abs(c)
    gap = min(x - ex, room.width - x - ex, y - ey, room.height - y - ey)
    for px, py, radius in room.posts:
        dx, dy = px - x, py - y
        gap = min(gap, _rect_gap(c*dx + s*dy, c*dy - s*dx, a, b) - radius)

    for left, bottom, right, top in room.boxes:
        u, v = (right - left) / 2, (top - bottom) / 2
        dx, dy = left + u - x, bottom + v - y
        # World-axis gaps are cheap lower bounds. Test both body axes too:
        # crossing edges can intersect with no vertex inside either solid.
        world_gap = max(abs(dx) - u - ex, abs(dy) - v - ey)
        if world_gap >= gap:
            continue
        f, l = c*dx + s*dy, c*dy - s*dx
        if (world_gap <= _EPS
                and abs(f) <= a + u*abs(c) + v*abs(s) + _EPS
                and abs(l) <= b + u*abs(s) + v*abs(c) + _EPS):
            return 0.
        # Disjoint rectangles: closest pair includes a vertex of one of them.
        for i, j in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            gap = min(gap,
                      _rect_gap(i*a*c - j*b*s - dx, i*a*s + j*b*c - dy, u, v),
                      _rect_gap(f + i*u*c + j*v*s, l - i*u*s + j*v*c, a, b))
    return 0. if gap <= _EPS else gap


def _indices(center, count):
    reach = math.hypot(_HALF_SWATH, _CELL / 2)
    return range(max(0, int((center - reach) / _CELL)),
                 min(count, int((center + reach) / _CELL) + 1))


class Scorer:
    """One trajectory per instance; update for each (x, y, yaw) in m, rad."""

    def __init__(self, room, envelope):
        self._room = room
        self._envelope = envelope
        self._reachable = _reference(room, envelope.half_width)
        self._total = int(self._reachable.sum())
        self._seen = set()
        self._active = set()
        self._passes = 0
        self._minimum = None

    def update(self, pose):
        """Return closest separation in metres, zero on contact or overlap."""
        x, y, yaw = map(float, pose)
        if not all(map(math.isfinite, (x, y, yaw))):
            raise ValueError("Expected finite pose")
        c, s = math.cos(yaw), math.sin(yaw)
        gap = float(_clearance(self._room, self._envelope, x, y, c, s))
        self._minimum = gap if self._minimum is None else min(self._minimum, gap)
        if not gap:  # no cleaning credit for invalid poses
            self._active.clear()
            return gap

        active = set()
        rows, cols = self._reachable.shape
        columns = _indices(x, cols)
        for row in _indices(y, rows):
            dy = (row + .5)*_CELL - y
            for col in columns:
                dx = (col + .5)*_CELL - x
                forward = c*dx + s*dy
                if (-_CELL/2 <= forward + _EPS < _CELL/2
                        and abs(c*dy - s*dx) <= _HALF_SWATH + _EPS
                        and self._reachable[row, col]):
                    active.add((row, col))
        self._passes += len(active - self._active)
        self._seen.update(active)
        self._active = active
        return gap

    def report(self):
        """Repeat = share of cell entries beyond first visits; null gap until sampled."""
        unique = len(self._seen)
        return dict(coverage_pct=100. * unique / max(1, self._total),
                    repeat_pct=100. * (self._passes - unique) / max(1, self._passes),
                    min_clearance_m=self._minimum, reachable_cells=self._total,
                    covered_cells=unique, cell_passes=self._passes)
