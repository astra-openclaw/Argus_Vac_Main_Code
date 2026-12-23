"""Pilot for synthetic sweeps only. No map grants motion permission."""
from collections import deque
import math

import numpy as np

from ..clearance_v2 import clearance
from ..pivot_v2 import pivot_gap
from .mapping import CELL, MID, SIZE, Footprint, LocalMap, endpoints
from .planner import Route, bearing, plan


class Pilot:
    def __init__(self, width):
        self.grid = LocalMap(Footprint(width))
        self.route = Route('assess', ())
        self.fresh = False
        self.chosen = None
        self.gains = deque()
        self.revisit = False

    @property
    def x(self):
        return self.grid.x

    @property
    def y(self):
        return self.grid.y

    @property
    def yaw(self):
        return self.grid.yaw

    def advance(self, now, metres, radians):
        self.grid.advance(metres, radians)

    def observe(self, now, sweep, pose):
        self.fresh = self.grid.observe(now, sweep, pose)
        if not self.fresh:
            self.grid.confidence = 0.
            self.chosen = None
            self.route = Route('hold', ())
            return
        # Compare one minute of estimated growth to one metre of new strip.
        # The scorer is deliberately inaccessible here.
        self.gains.append((now, int(np.count_nonzero(self.grid.covered))))
        while len(self.gains) > 1 and self.gains[1][0] <= now - 60.:
            self.gains.popleft()
        start, count = self.gains[0]
        area = (self.gains[-1][1] - count) * CELL**2
        self.revisit = now - start >= 60. and area < self.grid.footprint.width_cm / 100

    def guidance(self, now, radius):
        return plan(self.grid, radius, revisit=self.revisit)

    def preference(self, deg, reach, target, gain, history):
        return 0.

    def suggest(self, now, sweep, pose, body, angles, pivot_travel, history):
        if not self.fresh:
            return None, 90., 90.
        scan = sweep.scan(*pose)
        history.moved(self.x, self.y)
        radius = math.hypot(max(body.front, body.rear), body.half_width) + body.margin
        self.route = self.guidance(now, radius)
        target = bearing(self.route, self.yaw)
        px, py = endpoints(scan)
        forward = pivot_gap(scan, body, pivot_travel) > 0
        # Probe wall-parallel headings, lane transitions and alternate escapes.
        probes = {0, 45, -45, 90, -90, 135, -135, 180, -180}
        for i in range(4):
            rel = math.remainder(i*math.pi/2 - self.yaw, math.tau)
            probes.add(round(math.degrees(rel)))
        if target is not None:
            probes.add(round(math.degrees(target)))
        if history:
            probes.update((25, -25, 65, -65, 115, -115, 160, -160))
        probes.update(self.extra_probes())
        ranked = []
        for deg in sorted(probes):
            if (deg == 0 and not forward) or 0 < abs(deg) < 15:
                continue
            a = math.radians(deg)
            c, s = math.cos(a), math.sin(a)
            along, across = c*px+s*py, abs(c*py-s*px)
            # Disc lookahead discounts a cul-de-sac before the next pivot.
            near = (along > 0) & (across < radius + .03)
            limit = along[near] - np.sqrt((radius+.03)**2 - across[near]**2)
            reach = max(0., min(4., float(limit.min(initial=4.))))
            yaw = self.yaw + a
            c, s = math.cos(yaw), math.sin(yaw)
            steps = np.arange(.1, reach, CELL)
            u = np.rint((self.x+c*steps)/CELL).astype(int) + MID
            v = np.rint((self.y+s*steps)/CELL).astype(int) + MID
            ok = (u >= 0) & (v >= 0) & (u < SIZE) & (v < SIZE)
            u, v = u[ok], v[ok]
            new = self.grid.covered[v, u] == 0
            edge = self.grid.distance[v, u]*CELL < radius+.16
            gain = CELL * (new.sum() + .35*(new & edge).sum())
            score = gain + .16*reach - .15*abs(a)
            if target is not None:
                weight = 1.6 if self.route.mode == 'return' else .42
                score += weight*math.cos(a-target)
            if deg:
                score -= history.penalty(self.x, self.y, yaw)
            else:
                score += .45 if not history else 4.
            score += self.preference(deg, reach, target, gain, history)
            ranked.append((score, deg))
        return self.choose(ranked, scan, body, pivot_travel, history)

    def extra_probes(self):
        return ()

    def choose(self, ranked, scan, body, pivot_travel, history):
        # Check proposed exits in rank order. The adapter independently checks
        # the final choice on this sweep and vetoes later obstructions.
        for _, deg in sorted(ranked, reverse=True):
            mag = abs(deg) or 90
            side = 'left' if deg > 0 else 'right' if deg < 0 else 'forward'
            bounds = clearance(scan, body, left_deg=mag if deg > 0 else 1.,
                               right_deg=mag if deg < 0 else 1.)
            if bounds[side] > 0:
                self.chosen = self.yaw + math.radians(deg)
                return side, mag, mag
        self.chosen = None
        return None, 90., 90.

    def diagnostics(self):
        return dict(estimate=[self.x, self.y, self.yaw], confidence=self.grid.confidence,
                    mode=self.route.mode, route=self.route.cells, heading=self.chosen)
