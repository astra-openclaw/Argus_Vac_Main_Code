"""Persistent offline strip and missed-region guidance. Never grants motion."""
from collections import Counter
import math

import cv2
import numpy as np

from .mapping import CELL, MID, Footprint, pixel
from .pilot import Pilot
from .planner import Route, lanes, shortest_path
from .registration import WallMap


def patches(free, fresh, start):
    """Rank connected, reachable groups before choosing a transit endpoint."""
    x, y = start
    if not free[y, x]:
        return ()
    reachable = free.astype('uint8')
    cv2.floodFill(reachable, None, start, 2, flags=4)
    mask = (reachable == 2) & fresh
    count, labels, stats, centers = cv2.connectedComponentsWithStats(
        mask.astype('uint8'), connectivity=4)
    ranked = []
    for k in range(1, count):
        size = int(stats[k, cv2.CC_STAT_AREA])
        if size >= 12:
            ranked.append((min(size, 150)/(12+math.dist(start, centers[k])), k))
    for _, k in sorted(ranked, reverse=True):
        path = shortest_path(free, start, labels == k)
        if path:
            return path
    return ()


class Tracker(Pilot):
    def __init__(self, width):
        super().__init__(width)
        self.grid = WallMap(Footprint(width))
        self.path = Route('explore', ())
        self.cooldown = {}
        self.best = math.inf
        self.arrivals = self.abandoned = 0
        self.last_progress = 0.
        self.arrived = False
        self.reassess = False
        self.resume_at = 0.
        self.reasons = Counter()
        self.discard_reasons = Counter()

    def discard(self, now, reason='unspecified'):
        if self.path.cells:
            self.cooldown[self.path.cells[-1]] = now + 45.
            self.abandoned += 1
            self.discard_reasons[reason] += 1
        self.path = Route('explore', ())
        self.chosen = None

    def observe(self, now, sweep, pose):
        self.arrived = False
        super().observe(now, sweep, pose)
        if not self.fresh or not self.path.cells:
            return
        here = (self.x/CELL+MID, self.y/CELL+MID)
        cells = self.path.cells
        # Count an arrival only within 8 cm of the intended end. Passing a
        # bend or braking for an obstacle never completes the strip.
        if math.dist(here, cells[-1]) <= 1.6:
            self.arrivals += 1
            self.arrived = True
            self.path = Route('explore', ())
            return
        nearest = min(range(min(10, len(cells))), key=lambda i: math.dist(here, cells[i]))
        if math.dist(here, cells[nearest]) > 6:
            self.discard(now, 'deviation')
            return
        self.path = Route(self.path.mode, cells[nearest:])
        remaining = len(cells)-nearest + math.dist(here, cells[nearest])
        if remaining < self.best - 1:
            self.best, self.last_progress = remaining, now
        elif now-self.last_progress > 9.:
            self.discard(now, 'stalled')

    def suggest(self, now, sweep, pose, body, angles, pivot_travel, history):
        self.reassess = False
        choice = super().suggest(now, sweep, pose, body, angles, pivot_travel, history)
        if self.path.cells and choice[0] == 'forward' and self.brake(pivot_travel):
            # A veto must also suppress the adapter's default forward fallback.
            # Resume free exploration only after a fresh stationary assessment.
            self.reassess = True
            self.resume_at = now + 3.
            self.discard(now, 'forward_veto')
            return None, 1., 1.
        if choice[0] is None:
            self.discard(now, 'no_clear_exit')
        return choice

    def brake(self, reserve):
        """Request a stationary recheck for an upcoming bend or lane deviation."""
        if self.arrived:
            return True
        if not self.fresh or not self.path.cells:
            return False
        cells = self.path.cells
        here = (self.x/CELL+MID, self.y/CELL+MID)
        u, v = cells[min(10, len(cells)-1)]
        angle = math.atan2(v-here[1], u-here[0])
        # Pivot reserve includes margin beyond physical coast-down.
        return (math.dist(here, cells[-1])*CELL <= max(.08, reserve-.065)
                or abs(math.remainder(angle-self.yaw, math.tau)) > .40)

    def guidance(self, now, radius):
        reasons = self.reasons = Counter()
        if now < self.resume_at:
            reasons['cooldown'] += 1
            return self.path
        g = self.grid
        start = pixel(self.x, self.y)
        free = (g.evidence < 0) & (g.distance*CELL > radius)
        reasons.update(observed=int((g.evidence < 0).sum()), free=int(free.sum()),
                       start_free=int(free[start[1], start[0]]))
        if self.path.cells:
            if all(free[y, x] for x, y in self.path.cells):
                return self.path
            self.discard(now, 'invalid_route')
        self.cooldown = {p: t for p, t in self.cooldown.items() if t > now}
        fresh = g.covered == 0
        for x, y in [start, *self.cooldown]:
            fresh[max(0, y-6):y+7, max(0, x-6):x+7] = False
        if self.revisit:
            path = patches(free, fresh, start)
            if path:
                return self.commit('return', path, now)
        # Score whole straight strips on either axis. A short connector
        # precedes the lane. Include wall-parallel strips at the perimeter.
        choices = []
        for vertical, mask in enumerate((free, free.T)):
            for a, b in lanes(mask, g.footprint.pitch):
                reasons['strips'] += 1
                if vertical:
                    a, b = a[::-1], b[::-1]
                if math.dist(a, start) > 10 or math.dist(b, start) < 13:
                    reasons['start_far' if math.dist(a, start) > 10 else 'end_near'] += 1
                    continue
                length = int(math.dist(a, b))
                dx, dy = (b[0]-a[0])//length, (b[1]-a[1])//length
                # Finish before the forward horizon forces a stop at the wall.
                length -= 4
                if length < 8 or not fresh[a[1]+dy*length, a[0]+dx*length]:
                    reasons['short_or_excluded'] += 1
                    continue
                strip = tuple((a[0]+i*dx, a[1]+i*dy) for i in range(length+1))
                gain = sum(fresh[y, x] for x, y in strip)
                if gain < 8:
                    reasons['low_gain'] += 1
                    continue
                edge = sum(g.distance[y, x]*CELL < radius+.16 for x, y in strip)
                mode = 'perimeter' if edge > length/2 else 'lane'
                score = gain + .25*edge - 2*math.dist(start, a)
                choices.append((score, mode, strip))
        reasons['candidates'] = len(choices)
        for _, mode, strip in sorted(choices, reverse=True)[:3]:
            goal = np.zeros_like(free)
            x, y = strip[0]
            goal[y, x] = True
            path = shortest_path(free, start, goal)
            if path and len(path) <= 13:
                return self.commit(mode, path[:-1]+strip, now)
            reasons['no_path' if not path else 'connector_long'] += 1
        return self.path

    def commit(self, mode, cells, now):
        self.best, self.last_progress = len(cells), now
        self.path = Route(mode, cells)
        return self.path

    def preference(self, deg, reach, target, gain, history):
        parallel = abs(math.sin(2*(self.yaw+math.radians(deg)))) < .15
        score = .35 if parallel and reach > .6 else 0.
        if target is not None and reach > .35:
            score += 2.5*math.cos(math.radians(deg)-target)
        if not deg and history:
            score += 5.
        return score

    def diagnostics(self):
        route = self.path if self.fresh else Route('hold', ())
        return dict(super().diagnostics(), mode=route.mode, route=route.cells,
                    ambiguous=self.grid.ambiguous,
                    registration_issue=self.grid.registration_issue,
                    arrivals=self.arrivals, abandoned=self.abandoned,
                    discard_reasons=dict(self.discard_reasons),
                    planner_reasons=dict(self.reasons))
