"""Compare two stopped LiDAR recordings against one independent ruler reading."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median

from .relative import align, binned
from .scan_study import exact_points, read, study
from .shadow import unpack


def describe(values):
    if not values:
        return None
    return {key: round(f(values), 3) for key, f in
            (('min', min), ('median', median), ('max', max))}


def estimate(before, after, forward_mm):
    """One physical offset, repeated observations. Only forward has a reference."""
    outcomes = Counter()
    forward, left, yaw = [], [], []
    for reference, current in zip(before, after, strict=True):
        result = align(reference, current)
        outcomes[result.reason] += 1
        if result.pose is not None:
            x, y, angle = result.pose
            forward.append(1000*x)
            left.append(1000*y)
            yaw.append(math.degrees(angle))
    return dict(pairs=len(before), outcomes=dict(outcomes), matched=len(forward),
                forward_mm=describe(forward), left_mm=describe(left), yaw_deg=describe(yaw),
                signed_forward_error_mm=describe([v-forward_mm for v in forward]))


def compare_offset(before, after, forward_mm):
    pose, a = before
    other_pose, b = after
    if not math.isfinite(forward_mm):
        raise ValueError('Expected finite forward reference in mm')
    if tuple(pose) != tuple(other_pose) or len(a) != len(b):
        raise ValueError('Sensor pose and sample counts must agree')
    controls = []
    for rows in (a, b):
        run = study(pose, rows)
        if run['stream_fault']:
            raise ValueError('Unusable recording: ' + run['stream_fault'])
        counts = [row['sweep']['nodes'] for row in rows]
        typical = median(counts)
        controls.append(dict(outcomes=run['to_first'], drift_mm=run['relative_mm'],
                             drift_deg=run['relative_deg'],
                             high_node_counts=sum(n > 1.5*typical for n in counts)))
    if (a[-1]['now'] >= b[0]['sweep']['started'] or
            a[-1]['sweep']['sequence'] >= b[0]['sweep']['sequence']):
        raise ValueError('Overlapping, reversed or reset recordings')
    if ('returns' in a[0]) != ('returns' in b[0]):
        raise ValueError('Both recordings must have the same resolution')
    # Changing the reference never seeds or enlarges the matcher's window.
    # A range change may also reflect a moving object or a different surface.
    center = int((pose[0] % 360.)//5)
    start, end = (median(row['sweep']['ranges'][center] for row in rows) for rows in (a, b))
    result = dict(drive_enabled=False, reference_forward_mm=forward_mm,
                  outside_local_window=abs(forward_mm) > 100.,
                  front_range_reduction_mm=round((start-end)*1000., 3),
                  stationary_controls=controls)
    for mode in ('sectors', 'detail'):
        if mode == 'detail' and 'returns' not in a[0]:
            continue
        def points(row):
            sweep = unpack(row['sweep'])
            if mode == 'detail':
                return exact_points(sweep, row['returns'], pose)
            return binned(sweep, pose)
        result[mode] = estimate(list(map(points, a)), list(map(points, b)), forward_mm)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('before', type=Path)
    parser.add_argument('after', type=Path)
    parser.add_argument('--forward-mm', required=True, type=float)
    args = parser.parse_args()
    report = compare_offset(read(args.before), read(args.after), args.forward_mm)
    print(json.dumps(report, indent=2, allow_nan=False))
    return 2 if any(report[k]['matched'] == 0 for k in ('sectors', 'detail') if k in report) else 0


if __name__ == '__main__':
    raise SystemExit(main())
