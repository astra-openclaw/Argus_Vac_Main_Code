"""Offline V2.2 preferences. No room model, score feedback or motor interface."""
from collections import Counter, deque
import math

from .coverage_v21 import CoverageTrail, VisitGrid
from .oscillation_v2 import HeadingHistory


class PassGrid(VisitGrid):
    """Count returns after travelling away, not samples taken on one pass."""

    def __init__(self):
        super().__init__()
        self.entries = Counter()
        self.last_distance = {}
        self.distance = 0.
        self.previous = (0., 0.)

    def mark(self, x, y, yaw):
        self.distance += math.dist(self.previous, (x, y))
        self.previous = x, y
        cells = self.strip(x, y, yaw)
        self.visited.update(cells)
        for cell in cells:
            if self.distance - self.last_distance.get(cell, -math.inf) >= .25:
                self.entries[cell] += 1
            self.last_distance[cell] = self.distance

    def repeats(self, x, y, yaw):
        """Fraction repeatedly traversed in the next metre, saturating at three passes."""
        c, s = math.cos(yaw), math.sin(yaw)
        total = 0.
        for i in range(1, 21):
            d = i * self.cell
            cells = self.strip(x + c*d, y + s*d, yaw)
            total += sum(min(2, max(0, self.entries[p] - 1)) for p in cells) / len(cells)
        return total / 40.


class LoopTrail(CoverageTrail):
    def __init__(self):
        super().__init__()
        self.grid = PassGrid()

    def penalty(self, now, relative_radians):
        # CoverageTrail subtracts one quarter of this cost. Never veto transit.
        repeat = self.grid.repeats(self.x, self.y, self.yaw + relative_radians)
        return super().penalty(now, relative_radians) + 3. * repeat


class AttemptHistory(HeadingHistory):
    """Remember actual selected targets until the axle leaves the pivot site."""

    def __init__(self):
        super().__init__()
        self.targets = deque(maxlen=8)

    def moved(self, x, y):
        super().moved(x, y)
        if not self:
            self.targets.clear()

    def selected(self, x, y, yaw, relative_angle):
        self.depart(x, y, yaw)
        self.targets.append(yaw + relative_angle)

    def penalty(self, x, y, yaw):
        departure = super().penalty(x, y, yaw)
        count = sum(math.cos(yaw - target) >= math.cos(math.radians(22.5))
                    for target in self.targets)
        return departure + count * .9


def approach_reserve(base, horizon):
    """Leave an extra 3.5 cm for pivoting, within the existing checked horizon."""
    return min(horizon, base + .035)
