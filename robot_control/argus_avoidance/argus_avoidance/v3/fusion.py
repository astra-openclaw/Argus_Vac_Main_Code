"""Short-lived observed endpoints in the first axle frame. Never marks free space."""
from collections import Counter, deque
import math

import numpy as np

CELL = .05
WINDOW = 2.


def consistent(previous, step, absolute):
    """Compose current-to-previous with previous-to-reference."""
    x, y, yaw = previous
    u, v, angle = step
    c, s = math.cos(yaw), math.sin(yaw)
    dx = x+c*u-s*v-absolute[0]
    dy = y+s*u+c*v-absolute[1]
    return (math.hypot(dx, dy) <= .012 and
            abs(math.remainder(yaw+angle-absolute[2], math.tau)) <= math.radians(.75))


class EndpointMap:
    def __init__(self):
        self.frames = deque()
        self.votes = Counter()
        self.accepted = 0
        self.last = -math.inf

    def expire(self, now):
        if not math.isfinite(now) or now < self.last:
            raise ValueError('Invalid map time')
        self.last = now
        while self.frames and now-self.frames[0][0] >= WINDOW:
            _, cells = self.frames.popleft()
            for cell in cells:
                self.votes[cell] -= 1
                if not self.votes[cell]:
                    del self.votes[cell]

    def observe(self, stamp, points, pose):
        if stamp <= self.last or not np.isfinite(points).all() or not np.isfinite(pose).all():
            raise ValueError('Duplicate or invalid observation')
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        aligned = points @ np.array([[c, s], [-s, c]]) + [x, y]
        cells = set(map(tuple, np.floor(aligned/CELL).astype(int).tolist()))
        self.expire(stamp)
        self.frames.append((stamp, cells))
        self.votes.update(cells)
        self.accepted += 1

    def summary(self):
        latest = self.frames[-1][1] if self.frames else set()
        repeated = {p for p, count in self.votes.items() if count >= 2}
        return dict(accepted=self.accepted, window_scans=len(self.frames),
                    latest_cells=len(latest), observed_cells=len(self.votes),
                    repeated_cells=len(repeated), history_only_repeated=len(repeated-latest))

    def export(self):
        return dict(frame='initial_axle', cell_m=CELL, window_s=WINDOW,
                    meaning='endpoint observations only; all other space unknown',
                    cells=[[x, y, self.votes[x, y]] for x, y in sorted(self.votes)])
