"""Summarize individual returns, including unusable startup sweeps. Offline only."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median

from .scan_study import exact_points, read, reject, unpack


def audit(pose, rows):
    if not rows:
        raise ValueError('No revolutions')
    outcomes = Counter()
    widest, nodes, valid, intervals, duration = [], [], [], [], []
    last, finish = 0, -math.inf
    for row in rows:
        if row.get('cancel') or row.get('error'):
            raise ValueError('Interrupted capture')
        s = unpack(row['sweep'])
        reason = reject(s, row['now'], last, finish)
        if reason not in (None, 'incomplete') or len(s.ranges) != 72 or s.nodes < 100:
            raise ValueError('Invalid revolution')
        last, finish = s.sequence, s.finished
        points = row['returns']
        if len(points) > s.nodes:
            raise ValueError('Too many returns')
        minima = [math.inf]*72
        for angle, r, q in points:
            if not (0 <= angle < 360 and .05 <= r <= 12 and type(q) is int and 1 <= q <= 63):
                raise ValueError('Invalid return')
            i = int(angle//5)
            minima[i] = min(minima[i], r)
        if any(not (v == m or (math.isnan(v) and math.isinf(m)))
               for v, m in zip(s.ranges, minima)):
            raise ValueError('Detail disagrees with recorded minima')
        nodes.append(s.nodes)
        valid.append(len(points))
        duration.append(1000*(s.finished-s.started))
        angles = sorted(a for a, _, _ in points)
        if angles:
            gaps = [(b-a, a) for a, b in zip(angles, angles[1:]+[angles[0]+360])]
            gap, start = max(gaps)
            bearing = (pose[0]-start-gap/2+180) % 360-180
            widest.append((gap, bearing))
            intervals.append(median(d for d, _ in gaps))
        if reason:
            outcomes['incomplete'] += 1
            continue
        try:
            exact_points(s, points, pose)
        except ValueError as exc:
            if str(exc) != 'Missing arc':
                raise
            outcomes['missing_arc'] += 1
        else:
            outcomes['eligible'] += 1

    def span(values):
        return [round(min(values), 3), round(max(values), 3)] if values else None

    return dict(drive_enabled=False, revolutions=len(rows), nodes=sum(nodes),
                valid_returns=sum(valid), valid_per_turn=span(valid),
                duration_ms=span(duration), median_spacing_deg=span(intervals),
                largest_gap_deg=span([v for v, _ in widest]),
                largest_gap_center_deg=span([v for _, v in widest]),
                outcomes=dict(outcomes))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    result = audit(*read(parser.parse_args().file))
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result['outcomes'].get('eligible') == result['revolutions'] else 2)
