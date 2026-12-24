"""Offline only: python -m argus_avoidance.heading_replay < private.jsonl

One record per line: {"packet": <C1 /points response>, "elapsed_ms": <request duration>}.
A new process represents a new recording. No serial, network or motion interface.
"""
import json
import math
import sys
from .core import Scan
from .straight_escape import _geometry, analyze, argus_study_outline


def number(x):
    return type(x) in (int, float) and -math.inf < x < math.inf


class Replay:
    def __init__(self):
        self.last = 0
        self.stopped = False
        self._route = None
        self._count = 0
        self._straight = 0
        self._consensus = 0

    def compare(self, packet, elapsed_ms):
        """Filter only the advisory. Never delay a veto or change drive status."""
        previous, count, last = self._route, self._count, self.last
        prior_consensus = self._consensus
        self._consensus = 0
        prior_straight = self._straight
        self._route, self._count, self._straight = None, 0, 0
        report = self._classify(packet, elapsed_ms)
        route = report.get('conservative')
        if (route in ('ordinary_forward_candidate', 'straight_escape_candidate')
                and report.get('sensitive') is False):
            self._route = route
            consecutive = previous == route and self.last == last + 1
            self._count = min(3, count + 1) if consecutive else 1
            # Same vetoes, adjacent sweeps and travel envelope as the baseline.
            # Never inherit ordinary pivot permission across an escape.
            self._straight = min(3, prior_straight + 1) if self.last == last + 1 else 1
        # Study only: all four checks must accept the identical straight path.
        labels = report.get('single_angle', {})
        eligible = ('ordinary_forward_candidate', 'straight_escape_candidate')
        if (route in eligible and set(labels) == {'0.0','7.5','-5.74'}
                and all(label in eligible for label in labels.values())):
            self._consensus = min(3, prior_consensus + 1) if self.last == last + 1 else 1
        report['consensus_count'] = self._consensus
        report['consensus_direction'] = 'straight_only' if self._consensus == 3 else None
        report['direction_count'] = self._straight
        report['stable_direction'] = 'straight_only' if self._straight == 3 else None
        report['agreement_count'] = self._count
        report['stable_candidate'] = self._route if self._count == 3 else None
        return report

    def _classify(self, packet, elapsed_ms):
        report = {'status': 'hold', 'drive_enabled': False}
        if self.stopped:
            return dict(report, reason='recording_ended')
        if not isinstance(packet, dict):
            return dict(report, reason='bad_packet')
        seq = packet.get('sequence')
        if type(seq) is not int or seq <= self.last:
            self.stopped = True
            return dict(report, reason='duplicate_or_reset')
        self.last = seq
        age = packet.get('age_ms')
        if (type(age) is not int or age < 0 or not number(elapsed_ms)
                or elapsed_ms < 0 or age + .5 + elapsed_ms > 300):
            return dict(report, reason='stale')
        if packet.get('front') != 7.5:
            self.stopped = True
            return dict(report, reason='profile_changed')
        points = packet.get('points')
        if not isinstance(points, (list, tuple)) or len(points) < 100:
            return dict(report, reason='too_few_returns')
        bins = [math.inf]*72
        for ray in points:
            if not isinstance(ray, (tuple, list)) or len(ray) != 3:
                return dict(report, reason='bad_point')
            a, d, q = ray
            if not (number(a) and 0 <= a < 360 and number(d) and .05 <= d <= 12
                    and type(q) is int and 1 <= q <= 63):
                return dict(report, reason='bad_point')
            i = int(a//5)
            bins[i] = min(bins[i], d)
        missing = [i for i, d in enumerate(bins) if not math.isfinite(d)]
        if missing:
            return dict(report, reason='missing_bins', missing=missing)
        if min(bins) == 12:
            return dict(report, reason='all_at_limit')
        # Relative time at packet receipt. This is replay, not a latency test.
        scan = Scan(tuple(bins), -math.pi/72, -math.pi/36, .05, 12, 0.,
                    .08, 0., math.radians(packet['front']))
        parts, axle = argus_study_outline(), (-.08, 0.)
        full = analyze(scan, parts, axle, now=(age+.5+elapsed_ms)/1000)
        # Identical geometry, but no yaw expansion in these counterfactuals.
        labels = {str(yaw): _geometry(scan, parts, axle, .40, .04,
                                     math.radians(yaw), math.pi/72).reason
                  for yaw in (0., 7.5, -5.74)}
        return dict(report, reason='unverified_geometry_and_heading',
                    conservative=full.reason, single_angle=labels,
                    sensitive=len(set(labels.values()) | {full.reason}) > 1)


if __name__ == '__main__':
    replay = Replay()
    for line in sys.stdin:
        row = json.loads(line)
        print(json.dumps(replay.compare(row['packet'], row['elapsed_ms'])))
