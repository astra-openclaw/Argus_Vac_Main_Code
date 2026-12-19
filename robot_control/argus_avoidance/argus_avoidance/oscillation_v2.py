"""Local direction memory for offline turn selection. Never approves motion."""
from collections import deque
import math


class HeadingHistory:
    def __init__(self):
        self._anchor = None
        self._departures = deque(maxlen=8)

    def moved(self, x, y):
        if self._anchor is not None and math.dist(self._anchor, (x, y)) >= .12:
            self._departures.clear()
            self._anchor = None

    def depart(self, x, y, yaw):
        self.moved(x, y)
        if self._anchor is None:
            self._anchor = x, y
        self._departures.append(yaw)

    def penalty(self, x, y, yaw):
        self.moved(x, y)
        return 1.5 * sum(1 for old in self._departures
                   if math.cos(old-yaw) >= math.cos(math.radians(22.5)))

    def __bool__(self):
        return bool(self._departures)
