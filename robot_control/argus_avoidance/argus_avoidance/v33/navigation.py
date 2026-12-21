"""Offline relative navigation supervisor. Its route is advisory only."""
import math

import cv2
import numpy as np

from ..v3.fusion import consistent
from ..v3.mapping import CELL, Footprint, LocalMap, inside, pixel
from ..v3.planner import Route, plan
from ..v3.relative import align, binned
from ..v3.shadow import reject
from ..v3.travel32 import compose


TERMINAL = {'FAULT_STOP', 'CANCELLED'}


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


class VerifiedMap(LocalMap):
    """Use the existing mapping raster with externally verified registration."""

    def register(self, scan, points):
        self.confidence = 1.

    def observe(self, now, sweep, pose):
        if not super().observe(now, sweep, pose):
            return False
        # A newly observed obstacle immediately vetoes historically free space.
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        for x, y in binned(sweep, pose):
            u, v = pixel(self.x+c*x-s*y, self.y+s*x+c*y)
            if inside(u, v):
                self.evidence[v, u] = max(5, self.evidence[v, u])
        self.distance = cv2.distanceTransform((self.evidence < 2).astype(np.uint8),
                                              cv2.DIST_L2, 5)
        return True


class Navigation:
    """Consume fresh offline sweeps and independent axle increments.

    Measurements cover the interval since the preceding tick. Without one,
    localization may continue but no new coverage is recorded.
    """

    def __init__(self, pose, width=16, radius=.331):
        if (len(pose) != 3 or not all(map(finite_number, pose))
                or not finite_number(radius) or radius < .331):
            raise ValueError('Invalid sensor pose or planning radius')
        self.sensor = tuple(pose)
        self.radius = radius
        self.grid = VerifiedMap(Footprint(width))
        self.pose = self.base = (0., 0., 0.)
        self.key = self.previous = None
        self.state = 'STOPPED'
        self.route = Route('hold', ())
        self.last = 0
        self.finish = -math.inf
        self.last_tick = None
        self.hold_since = None
        self.hold_ticks = 0
        self.provisional = None
        self.reason = None

    def result(self, accepted=False):
        return dict(state=self.state, reason=self.reason, accepted=accepted,
                    pose=self.pose, route=self.route.cells, proposal=None,
                    covered_cells=int(np.count_nonzero(self.grid.covered)),
                    drive_enabled=False)

    def stop(self, state, reason):
        self.state, self.reason = state, reason
        self.route = Route('hold', ())
        self.provisional = None
        return self.result()

    def hold(self, now, reason):
        if self.hold_since is None:
            self.hold_since = now
        self.hold_ticks += 1
        if now-self.hold_since >= 1. or self.hold_ticks >= 5:
            return self.stop('FAULT_STOP', 'reacquisition_exhausted')
        self.state, self.reason = 'HOLD', reason
        self.route = Route('hold', ())
        self.provisional = None
        return self.result()

    def scan_issue(self, now, sweep):
        if not finite_number(now):
            return 'invalid_timestamp'
        if self.last_tick is not None and not 0 < now-self.last_tick <= .30:
            return 'poll_deadline'
        if sweep is None:
            return 'missing'
        if not all(map(finite_number, (sweep.started, sweep.finished))):
            return 'invalid_timestamp'
        if not isinstance(sweep.ranges, (tuple, list)) or not all(map(finite_number, sweep.ranges)):
            return 'incomplete'
        return reject(sweep, now, self.last, self.finish)

    def match(self, points):
        if self.key is None:
            # A first scan must itself contain observable, non-aliased geometry.
            match = align(points, points)
            return self.pose, match.pose, match.reason
        anchor = align(self.key, points)
        if anchor.pose is None:
            return None, None, anchor.reason
        step = anchor if self.key is self.previous else align(self.previous, points)
        if step.pose is None:
            return None, None, 'pair_'+step.reason
        candidate = compose(self.base, anchor.pose)
        if not consistent(self.pose, step.pose, candidate):
            return None, None, 'pose_disagreement'
        return candidate, step.pose, 'matched'

    def mark_coverage(self, before, after):
        # Mark only the supported cleaning swath along this small verified step.
        # Sampling no farther apart than one half map cell joins successive swaths.
        length = math.dist(before[:2], after[:2])
        count = max(1, math.ceil(length/(CELL/2)))
        offset = self.grid.footprint.width_cm/200
        for i in range(count+1):
            t = i/count
            x, y, yaw = (a+(b-a)*t for a, b in zip(before, after))
            dx, dy = -offset*math.sin(yaw), offset*math.cos(yaw)
            cv2.line(self.grid.covered, pixel(x-dx, y-dy), pixel(x+dx, y+dy), 1)

    def tick(self, now, sweep, *, measurement=None, cancel=False, error=None):
        if self.state in TERMINAL:
            return self.result()
        if cancel:
            return self.stop('CANCELLED', 'cancelled')
        if error:
            return self.stop('FAULT_STOP', error)
        issue = self.scan_issue(now, sweep)
        if issue:
            return self.stop('FAULT_STOP', issue)
        if measurement is not None and (
                type(measurement.stopped) is not bool
                or not all(map(finite_number, (measurement.metres, measurement.radians)))
                or abs(measurement.metres) > .10 or abs(measurement.radians) > math.radians(6)):
            return self.stop('FAULT_STOP', 'invalid_measurement')
        self.last, self.finish, self.last_tick = sweep.sequence, sweep.finished, now
        stationary = (measurement is not None and measurement.stopped
                      and abs(measurement.metres) <= .005
                      and abs(measurement.radians) <= math.radians(.5))
        points = binned(sweep, self.sensor)
        candidate, step, issue = self.match(points)
        if step is None:
            return self.hold(now, issue)
        recovering = self.state == 'HOLD'
        if recovering:
            if now-self.hold_since >= 1. or self.hold_ticks >= 5:
                return self.stop('FAULT_STOP', 'reacquisition_exhausted')
            if not stationary:
                return self.hold(now, 'reacquisition_requires_stationary')
            self.hold_ticks += 1
            if self.provisional is None:
                self.provisional = (points, candidate)
                return self.result()
            prior_points, prior_pose = self.provisional
            check = align(prior_points, points)
            if (check.pose is None or math.hypot(*check.pose[:2]) > .012
                    or abs(check.pose[2]) > math.radians(.75)
                    or not consistent(prior_pose, check.pose, candidate)):
                return self.hold(now, 'reacquisition_disagreement')
        elif self.key is None and measurement is not None and not stationary:
            return self.hold(now, 'initial_reference_requires_stationary')
        elif measurement is not None:
            # Compare independent axle increments with the LiDAR fit in the
            # previous axle frame. Commanded travel never enters this gate.
            angle = measurement.radians
            expected = (measurement.metres*math.cos(angle/2),
                        measurement.metres*math.sin(angle/2), angle)
            if (not consistent((0., 0., 0.), expected, step)
                    or (measurement.stopped and not stationary)):
                return self.hold(now, 'motion_disagreement')

        if not inside(*pixel(*candidate[:2])):
            return self.stop('FAULT_STOP', 'outside_map')
        self.grid.x, self.grid.y, self.grid.yaw = candidate
        if not self.grid.observe(now, sweep, self.sensor):
            return self.stop('FAULT_STOP', 'mapping_rejected')
        if (self.previous is not None and not recovering and measurement is not None
                and not measurement.stopped and abs(measurement.metres) > .012
                and math.dist(self.pose[:2], candidate[:2]) > .012):
            self.mark_coverage(self.pose, candidate)
        self.pose = candidate
        if (self.key is None or math.dist(self.base[:2], candidate[:2]) >= .04
                or abs(math.remainder(candidate[2]-self.base[2], math.tau)) >= math.radians(2.5)):
            self.key, self.base = points, candidate
        self.previous = points
        self.hold_since, self.hold_ticks, self.provisional = None, 0, None
        self.state, self.reason = 'ASSESS', 'reacquired' if recovering else 'matched'
        # The existing planner searches connected, observed-free cells with
        # clearance and does not bridge unknown space.
        self.route = plan(self.grid, self.radius, revisit=True)
        return self.result(accepted=True)
