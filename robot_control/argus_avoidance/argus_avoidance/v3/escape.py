"""V3.5 offline turning and return-loop recovery. No plant or score inputs."""
from collections import deque
from dataclasses import replace
import math

from ..pivot_v2 import pivot_gap
from .corner_loop import CornerLoop
from .mapping import Footprint, pixel
from .pilot import Pilot
from .planner import plan
from .registration import WallMap


class RegisteredPilot(Pilot):
    """V3 heading and route selection with the V3.1 wall estimator."""
    def __init__(self, width):
        super().__init__(width)
        self.grid = WallMap(Footprint(width))

    def diagnostics(self):
        return dict(super().diagnostics(), ambiguous=self.grid.ambiguous,
                    registration_issue=self.grid.registration_issue)


def exit_reserve(scan, angle, body, travel):
    """Project the current polar sectors into the proposed exit frame.

    The origin rotates around the axle too. This is only for ranking.
    After the turn the adapter still requires a new checked forward sweep.
    """
    c, s = math.cos(angle), math.sin(angle)
    aligned = replace(scan, sensor_yaw=scan.sensor_yaw-angle,
                      sensor_x=c*scan.sensor_x+s*scan.sensor_y,
                      sensor_y=c*scan.sensor_y-s*scan.sensor_x)
    return pivot_gap(aligned, body, travel)


class EscapePilot(RegisteredPilot):
    def __init__(self, width):
        super().__init__(width)
        self.loop = CornerLoop()
        self.anchor = None
        self.failures = deque(maxlen=8)
        self.pending = self.landing = None
        self.turns = self.shuttles = 0
        self.cooling = self.early = False
        self.extra_gap = None
        self.last_outcome = None

    @property
    def xy(self):
        return self.x, self.y

    @property
    def goal(self):
        return self.route.cells[-1] if self.route.cells else None

    def observe(self, now, sweep, pose):
        super().observe(now, sweep, pose)
        self.cooling = self.loop.active(now)
        if self.fresh and self.anchor is not None and math.dist(self.anchor, self.xy) >= .12:
            self.anchor = self.pending = self.landing = None
            self.last_outcome = 'translated'
            self.failures.clear()

    def started(self, now, relative):
        if self.anchor is None:
            self.anchor = self.xy
        self.turns += 1
        self.loop.record(now, self.xy, self.goal or pixel(*self.xy))
        self.landing = None
        self.pending = self.yaw + relative
        self.early = False

    def approach(self, scan, body, travel, speed):
        # Extra braking room is only an approach preference. Never require it
        # to start forward from rest or add it to the escape clearance gate.
        self.early = (speed >= .14 and 0 < pivot_gap(scan, body, travel) < .04
                      and pivot_gap(scan, body, min(body.horizon, travel+.04)) <= 0)
        return self.early

    def guidance(self, now, radius):
        if not self.cooling:
            return super().guidance(now, radius)
        return plan(self.grid, radius, revisit=True,
                    excluded=self.loop.excluded(now, self.grid.covered.shape))

    def extra_probes(self):
        return range(-180, 181, 15) if len(self.failures) >= 2 or self.cooling else ()

    def suggest(self, now, sweep, pose, body, angles, pivot_travel, history):
        if not self.fresh:
            return None, 1., 1.
        if self.pending is not None and self.landing is None:
            self.landing = self.yaw
            self.last_outcome = 'awaiting_travel'
        suggestion = super().suggest(now, sweep, pose, body, angles, pivot_travel, history)
        if self.pending is not None and suggestion[0] != 'forward':
            # Count the attempt only when the exit cannot continue forward.
            self.failures.append((self.pending, self.landing))
            self.pending = self.landing = None
            self.last_outcome = 'no_exit'
            suggestion = super().suggest(now, sweep, pose, body, angles, pivot_travel, history)
        if suggestion[0] in ('left', 'right') and self.loop.select(
                now, self.xy, self.goal or pixel(*self.xy)):
            self.shuttles += 1
            self.cooling = self.loop.active(now)
            suggestion = super().suggest(now, sweep, pose, body, angles, pivot_travel, history)
        self.early = False
        return suggestion

    def preference(self, deg, reach, target, gain, history):
        if len(self.failures) >= 2:
            return 1.5*reach
        if self.cooling and target is not None:
            return 2.5*math.cos(math.radians(deg)-target)
        # Reward a long useful run over multiple short pivots.
        return .25*reach - .12*abs(math.radians(deg))

    def choose(self, ranked, scan, body, pivot_travel, history):
        # Prefer the original policy's top choice if it also leaves pivot room.
        # Try other clear directions before repeating an unproductive turn.
        self.extra_gap = None
        choices = []
        for score, deg in ranked:
            angle = math.radians(deg)
            retry = deg != 0 and any(
                abs(math.remainder(self.yaw+angle-yaw, math.tau)) <= math.pi/8
                for attempt in self.failures for yaw in attempt)
            if deg == 0 and self.early:
                score -= 5.
            choices.append((not retry, score, deg))
        fallback = []
        for novel, score, deg in sorted(choices, reverse=True):
            gap = exit_reserve(scan, math.radians(deg), body, pivot_travel)
            if gap <= 0:
                if len(self.failures) < 2:
                    fallback.append((score, deg, gap))
                continue
            selected = super().choose([(score, deg)], scan, body, pivot_travel, history)
            if selected[0] is not None:
                self.extra_gap = gap
                return selected
        # The projected scan is conservative. At most two fully checked
        # reorientations may seek a better observation before bounded retry.
        for score, deg, gap in fallback:
            selected = super().choose([(score, deg)], scan, body, pivot_travel, history)
            if selected[0] is not None:
                self.extra_gap = gap
                return selected
        self.chosen = None
        return None, 1., 1.

    def diagnostics(self):
        return dict(super().diagnostics(), turns=self.turns, shuttle_count=self.shuttles,
                    escape=len(self.failures) >= 2, cooling=self.cooling,
                    attempts=len(self.failures), exit_reserve=self.extra_gap,
                    early_brake=self.early, last_outcome=self.last_outcome)
