"""Offline Manhattan-world registration for minimum-range C1 bins."""
import math

import numpy as np

from .mapping import LocalMap


def walls(scan, prior=None, *, diagnostics=None):
    """Find a common wall orientation and runs of consistent normal distances.

    The simulated minimum of five rays is generally off the bin centre. Use
    the ray closest to each candidate normal, separately for each axis.
    Never change the raw sweep supplied to the clearance checks.
    """
    if prior is None:
        headings = np.radians(np.arange(-45., 45., .5))
    else:
        headings = prior + np.radians(np.arange(-4., 4.01, .25))
    a = scan.sensor_yaw + scan.angle_min + np.arange(72) * scan.angle_increment
    angles = headings[:, None] + a
    c, s = np.cos(angles), np.sin(angles)
    r = np.asarray(scan.ranges)
    # Within 2 degrees of normal the projection is effectively one.
    half = math.radians(2.)
    def project(u, v):
        mag = abs(u)*math.cos(half) + abs(v)*math.sin(half)
        return r * np.copysign(np.where(abs(v) < math.sin(half), 1., mag), u)
    d = np.stack([project(c, s), project(s, c)])
    # Prefer straight spans of four adjacent returns. Short spans alone
    # (e.g. a circular post) are weak evidence for a heading.
    span = abs(d - np.roll(d, 3, axis=2))
    step = abs(d - np.roll(d, 1, axis=2))
    valid = (step < .025) & (np.roll(step, 1, axis=2) < .025)
    support = valid & np.roll(valid, 1, axis=2) & (span < .025)
    scores = (support * (1. - (span/.025)**2)).sum(axis=(0, 2))
    if diagnostics is not None:
        best = int(scores.argmax())
        diagnostics.update(score=float(scores[best]),
                           spans=support[:, best].sum(axis=1).tolist())
    if scores.max() < 5:
        return None
    i = int(scores.argmax())
    yaw = float(headings[i])
    x, y = scan.sensor_x, scan.sensor_y
    offsets = (x*math.cos(yaw)-y*math.sin(yaw), x*math.sin(yaw)+y*math.cos(yaw))
    lines = []
    for values, mask, offset in zip(d[:, i], valid[:, i], offsets):
        # Interior points have neighbours on both sides on the same line.
        sample = np.sort(values[np.roll(mask, -1)] + offset)
        groups = np.split(sample, np.flatnonzero(np.diff(sample) > .022)+1)
        lines.append([(float(np.median(g)), len(g)) for g in groups if len(g) >= 2])
    return yaw, lines


def correction(anchors, observations, predicted):
    """Consensus of signed offsets. Reject competing, separated solutions."""
    votes = [(a - predicted - d, n) for d, n in observations for a in anchors
             if abs(a - predicted - d) <= .085]
    if not votes:
        return None
    # One decision interval is 3.2 cm of commanded travel. Prefer a tight
    # consensus near the prediction over a more distant parallel surface.
    local = [(v, n) for v, n in votes if abs(v) <= .025]
    if local and sum(n for _, n in local) >= .35*sum(n for _, n in votes):
        votes = local
    modes = []
    for delta, _ in votes:
        close = [(v, n) for v, n in votes if abs(v-delta) <= .022]
        weight = sum(n for _, n in close)
        modes.append((weight, sum(v*n for v, n in close)/weight))
    weight, shift = max(modes)
    if any(w >= .75*weight and abs(v-shift) > .035 for w, v in modes):
        return None
    return shift


class WallMap(LocalMap):
    """Maintain fixed line coordinates independently of the occupancy image."""
    def __init__(self, footprint):
        super().__init__(footprint)
        self.anchors = ([], [])
        self.ambiguous = False
        self.registration_issue = None

    def register(self, scan, points):
        initial = self.distance is None
        fit = walls(scan, None if initial else self.yaw)
        self.ambiguous = True
        self.confidence = 0.
        self.registration_issue = None
        if fit is None:
            self.registration_issue = 'Insufficient straight wall support'
            return
        yaw, lines = fit
        if not all(lines):
            missing = ', '.join(axis for axis, group in zip('XY', lines) if not group)
            self.registration_issue = 'Missing wall-normal axis: ' + missing
            return
        if not initial:
            shifts = [correction(bank, obs, p) for bank, obs, p in
                      zip(self.anchors, lines, (self.x, self.y))]
            if None in shifts:
                self.registration_issue = 'No unambiguous position correction'
                return
            self.x += shifts[0]
            self.y += shifts[1]
        self.yaw = yaw
        self.ambiguous = False
        for bank, obs, p in zip(self.anchors, lines, (self.x, self.y)):
            for d, n in sorted(obs, key=lambda item: -item[1]):
                if all(abs(p+d-a) > .045 for a in bank):
                    bank.append(p+d)
        self.confidence = 1.  # Binary registration gate, not a probability.
