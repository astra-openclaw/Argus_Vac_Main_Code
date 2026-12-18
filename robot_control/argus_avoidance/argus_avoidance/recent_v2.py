"""Offline, finite-horizon path preference. Never supplies clearance evidence."""
from collections import deque
import math

from .clearance_v2 import clearance
from .pivot_v2 import pivot_gap


class Trail:
    """Local dead reckoning; no ground-truth coordinates or global map."""
    def __init__(self):
        self.x = self.y = self.yaw = 0.
        self.points = deque(maxlen=900)

    def _expire(self, now):
        while self.points and now - self.points[0][0] >= 90:
            self.points.popleft()

    def advance(self, now, metres, radians):
        self._expire(now)
        mid = self.yaw + radians / 2
        self.yaw += radians
        if not metres:
            return
        count = math.ceil(abs(metres) / .05)
        for _ in range(count):
            self.points.append((now, self.x, self.y))
            self.x += metres / count * math.cos(mid)
            self.y += metres / count * math.sin(mid)

    def penalty(self, now, relative_radians):
        """Fraction of the next metre close to a recent axle track."""
        self._expire(now)
        theta = self.yaw + relative_radians
        c, s = math.cos(theta), math.sin(theta)
        hits = set()
        for _, x, y in self.points:
            dx, dy = x-self.x, y-self.y
            along = dx*c + dy*s
            if .15 <= along < 1.15 and abs(dy*c - dx*s) < .18:
                hits.add(int((along-.15)*10))
        return len(hits) / 10

    def suggest(self, now, sweep, pose, envelope, angles, pivot_travel=None, history=None):
        """Rank exit probes only; the adapter rechecks the chosen candidates."""
        if sweep is None or len(sweep.ranges) != 72 or not all(
                math.isfinite(v) and .05 <= v <= 12 for v in sweep.ranges):
            return None, angles[0], angles[0]
        scan = sweep.scan(*pose)
        preserve = pivot_travel is not None and pivot_gap(scan, envelope, pivot_travel) <= 0
        if history is not None:
            history.moved(self.x, self.y)
            if history:
                angles = (*angles, 25, 180)
        best = {}
        for deg in angles:
            bounds = clearance(scan, envelope, left_deg=deg, right_deg=deg)
            if bounds['forward'] > 0 and not preserve:
                return None, angles[0], angles[0]
            for side, sign in [('left', 1), ('right', -1)]:
                if bounds[side] <= 0:
                    continue
                heading = sign*math.radians(deg)
                # A soft preference for open space, not a clearance test.
                reach = min(r for i, r in enumerate(scan.ranges)
                            if math.cos(scan.sensor_yaw+scan.angle_min+
                                        i*scan.angle_increment-heading) > .985)
                value = (min(reach, 2.5)*.18 + min(bounds[side], .3)
                         - self.penalty(now, heading) - deg*.0006)
                if len(angles) == 1:
                    value = bounds[side] - self.penalty(now, heading)
                if history:
                    value -= history.penalty(self.x, self.y, self.yaw + heading)
                if side not in best or value > best[side][0]:
                    best[side] = value, deg
        preferred = max(best, key=lambda k: best[k][0], default=None)
        return (preferred, best.get('left', (0, angles[0]))[1],
                best.get('right', (0, angles[0]))[1])
