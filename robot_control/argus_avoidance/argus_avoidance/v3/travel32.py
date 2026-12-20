"""Offline or motor-off keyframe tracking study. Never controls motion."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median
from urllib.error import HTTPError

from .fusion import EndpointMap, consistent
from .relative import align, binned, cloud
from .shadow import reject, unpack
from .stationary_capture import FORMAT, BridgeC1Reader, capture

INTERRUPTED_FORMAT = 'argus-stopped-interrupted-1'


def compose(origin, change):
    x, y, yaw = origin
    dx, dy, turn = change
    c, s = math.cos(yaw), math.sin(yaw)
    return x+c*dx-s*dy, y+s*dx+c*dy, yaw+turn


def study_gap_index(item):
    """Validate raw replay values, allowing exactly one explicit null ray."""
    raw = item['sweep']
    stamps = [item['now']]
    if raw is not None:
        stamps.extend((raw['started'], raw['finished']))
    if not all(type(v) in (int, float) and math.isfinite(v) for v in stamps):
        raise ValueError('Invalid timestamp')
    if raw is None:
        return None
    ranges = raw['ranges']
    if not isinstance(ranges, (list, tuple)) or len(ranges) != 72:
        raise ValueError('Expected 72 bins')
    gaps = [i for i, value in enumerate(ranges) if value is None]
    if len(gaps) > 1 or not all(
            type(v) in (int, float) and .05 <= v <= 12.
            for v in ranges if v is not None):
        raise ValueError('Invalid ranges')
    return gaps[0] if gaps else None


def compare(reference, current, reference_gap, current_gap, study_fit):
    options = {}
    if reference_gap is not None or current_gap is not None:
        options.update(reference_gap=reference_gap, current_gap=current_gap)
    if study_fit:
        options['study_fit'] = True
    return align(reference, current, **options)


def track(data, *, study_gap=False, study_fit=False):
    if data.get('format', FORMAT) != FORMAT:
        raise ValueError('Unsupported recording format')
    rows = data['rows']
    if len(rows) < 2 or len(rows) != data['samples']:
        raise ValueError('Incomplete recording')
    grid = EndpointMap()
    key = previous = None
    key_gap = previous_gap = None
    base = pose = (0., 0., 0.)
    last, finish, prior = 0, -math.inf, None
    outcomes = Counter()
    poses = []
    keyframes = misses = partials = 0
    lost = None
    for item in rows:
        gap = None
        if study_gap:
            try:
                gap = study_gap_index(item)
                now, sweep = item['now'], unpack(item['sweep'])
                issue = reject(sweep, now, last, finish)
            except (KeyError, TypeError, ValueError, OverflowError):
                lost = 'invalid_recording'
                break
            if (gap is not None and issue == 'incomplete'
                    and type(sweep.nodes) is int and sweep.nodes >= 100):
                issue = 'repeated_gap' if partials else None
        else:
            now, sweep = item['now'], unpack(item['sweep'])
            issue = reject(sweep, now, last, finish)
        if item.get('cancel') or item.get('error') or issue:
            lost = issue or 'interrupted'
            break
        if prior is not None and not 0 < now-prior <= .30:
            lost = 'poll_deadline'
            break
        last, finish, prior = sweep.sequence, sweep.finished, now
        if gap is None:
            points = binned(sweep, data['pose'])
        else:
            partials += 1
            points = cloud([v for i, v in enumerate(sweep.ranges) if i != gap],
                           [i*5.+2.5 for i in range(72) if i != gap], data['pose'])
        if key is None:
            key, key_gap = points, gap
        else:
            anchor = compare(key, points, key_gap, gap, study_fit)
            step = anchor if key is previous else compare(
                previous, points, previous_gap, gap, study_fit)
            if anchor.pose is None or step.pose is None:
                issue = anchor.reason if anchor.pose is None else 'pair_'+step.reason
            else:
                candidate = compose(base, anchor.pose)
                if not consistent(pose, step.pose, candidate):
                    issue = 'disagreement'
            if issue:
                outcomes[issue] += 1
                grid.expire(finish)
                misses += 1
                if misses >= 3:
                    lost = 'registration'
                    break
                continue
            misses = 0
            outcomes['matched'] += 1
            pose = candidate
            # Keep one overlapping scan between successive keyframes.
            if (math.hypot(*anchor.pose[:2]) >= (.025 if study_fit else .04) or
                    abs(anchor.pose[2]) >= math.radians(2.5)):
                key, key_gap, base = points, gap, pose
                keyframes += 1
        previous, previous_gap = points, gap
        poses.append((pose[0]*1000, pose[1]*1000, math.degrees(pose[2])))
        grid.observe(finish, points, pose)
    if misses and not lost:
        lost = 'unconfirmed_end'
    end = final_five_median = None
    if not lost and poses:
        end = [round(value, 2) for value in poses[-1]]
    if not lost and len(poses) >= 5:
        final_five_median = [round(median(values), 2) for values in zip(*poses[-5:])]
    return dict(result='LOST' if lost else 'STUDY_ONLY' if final_five_median else 'INCONCLUSIVE',
                drive_enabled=False, fault=lost, recorded=len(rows), accepted=len(poses),
                study_gap=study_gap, study_fit=study_fit, partial_sweeps=partials,
                comparisons=dict(outcomes), keyframe_changes=keyframes,
                final_forward_mm_left_mm_ccw_deg=end,
                last_five_median_forward_mm_left_mm_ccw_deg=final_five_median,
                endpoint_map=grid.summary())


def capture_to_file(path, profile, reader, samples):
    rows = []
    try:
        data = capture(profile, reader, samples, progress=rows.append)
    except (Exception, KeyboardInterrupt) as error:
        fault = type(error).__name__
        if isinstance(error, HTTPError):
            fault = f'HTTP {error.code}'
        elif isinstance(error, ValueError) and str(error) in {
                'Controller changed during capture', 'Capture interrupted: missing',
                'Capture interrupted: duplicate_or_reset', 'Capture interrupted: stale_or_clock'}:
            fault = str(error)
        data = dict(format=INTERRUPTED_FORMAT, result='INTERRUPTED',
                    drive_enabled=False, fault=fault, recorded=len(rows),
                    samples=samples, rows=rows)
    with path.open('x') as f:
        json.dump(data, f, allow_nan=False)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    parser.add_argument('--profile', type=Path, help='Record stopped bridge before replay')
    parser.add_argument('--samples', type=int, default=120)
    parser.add_argument('--study-gap', action='store_true', help='Allow one missing ray in offline replay')
    parser.add_argument('--study-fit', action='store_true', help='Use experimental fit in offline replay')
    args = parser.parse_args()
    if args.profile and (args.study_gap or args.study_fit):
        parser.error('--study-gap and --study-fit require offline replay')
    if args.profile:
        data = capture_to_file(args.file, json.loads(args.profile.read_text()),
                               BridgeC1Reader(), args.samples)
        if data['format'] == INTERRUPTED_FORMAT:
            print(json.dumps(dict(result=data['result'], drive_enabled=False,
                                  fault=data['fault'], recorded=data['recorded'],
                                  samples=data['samples']), allow_nan=False))
            return 2
    else:
        data = json.loads(args.file.read_text())
    report = track(data, study_gap=args.study_gap, study_fit=args.study_fit)
    print(json.dumps(report, allow_nan=False))
    return 0 if report['result'] == 'STUDY_ONLY' else 2


if __name__ == '__main__':
    raise SystemExit(main())
