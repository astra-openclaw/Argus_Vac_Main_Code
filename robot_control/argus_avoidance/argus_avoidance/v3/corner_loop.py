"""Detect short, repeated return shuttles using only estimated turn sites."""

from collections import deque
from math import hypot, isfinite

import numpy as np


class CornerLoop:
    """Keep recent turn starts and temporarily exclude repeated route goals."""

    WINDOW_S = 30.0
    COOLDOWN_S = 60.0
    SITE_TOLERANCE_M = 0.12
    MIN_LEG_M = 0.12
    MAX_LEG_M = 0.75
    GOAL_RADIUS_CELLS = 6

    def __init__(self):
        self._turns = deque(maxlen=3)
        self._cooldown = {}
        self._last_now = None
        self._matched = False

    def _advance(self, now):
        if not isfinite(now):
            raise ValueError("corner loop requires a finite timestamp")
        if self._last_now is not None and now < self._last_now:
            self._turns.clear()
            self._cooldown.clear()
            self._matched = False
        self._last_now = now
        while self._turns and now - self._turns[0][0] > self.WINDOW_S:
            self._turns.popleft()
        self._cooldown = {
            goal: until for goal, until in self._cooldown.items() if now < until
        }

    @staticmethod
    def _distance(a, b):
        return hypot(a[0] - b[0], a[1] - b[1])

    def select(self, now, xy, goal):
        """Evaluate a proposed turn without counting it as actual motion."""
        self._advance(now)
        if self._matched or len(self._turns) != 3:
            return False
        a, b, c = (turn[1] for turn in self._turns)
        d = tuple(xy)
        if (self._distance(a, c) > self.SITE_TOLERANCE_M
                or self._distance(b, d) > self.SITE_TOLERANCE_M):
            return False

        legs = [(q[0] - p[0], q[1] - p[1]) for p, q in ((a, b), (b, c), (c, d))]
        lengths = [hypot(*leg) for leg in legs]
        if any(not self.MIN_LEG_M <= length <= self.MAX_LEG_M for length in lengths):
            return False
        # Both consecutive leg pairs must reverse within roughly 45 degrees.
        for u, v, length_u, length_v in zip(legs, legs[1:], lengths, lengths[1:]):
            if u[0] * v[0] + u[1] * v[1] > -0.707 * length_u * length_v:
                return False

        goals = [turn[2] for turn in self._turns] + [goal]
        for endpoint in goals:
            if endpoint is not None:
                self._cooldown[tuple(endpoint)] = now + self.COOLDOWN_S
        self._matched = True
        return True

    def record(self, now, xy, goal):
        """Record one actual turn start, not a repeated assessment."""
        self._advance(now)
        self._turns.append((now, tuple(xy), None if goal is None else tuple(goal)))
        self._matched = False

    def active(self, now):
        self._advance(now)
        return bool(self._cooldown)

    def excluded(self, now, shape):
        """Return a goal-only exclusion mask for (x, y) map cell coordinates."""
        self._advance(now)
        mask = np.zeros(shape, dtype=bool)
        height, width = shape
        radius = self.GOAL_RADIUS_CELLS
        for x, y in self._cooldown:
            left, right = max(0, x - radius), min(width, x + radius + 1)
            top, bottom = max(0, y - radius), min(height, y + radius + 1)
            if left >= right or top >= bottom:
                continue
            yy, xx = np.ogrid[top:bottom, left:right]
            mask[top:bottom, left:right] |= (xx - x) ** 2 + (yy - y) ** 2 <= radius ** 2
        return mask
