"""Offline or motor-off keyframe tracking study. Never controls motion."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median

from .fusion import EndpointMap, consistent
from .relative import align, binned
from .shadow import reject, unpack
from .stationary_capture import BridgeC1Reader, capture


def compose(origin, change):
    x, y, yaw = origin
    dx, dy, turn = change
    c, s = math.cos(yaw), math.sin(yaw)
    return x+c*dx-s*dy, y+s*dx+c*dy, yaw+turn


def track(data):
    rows = data['rows']
    if len(rows) < 2 or len(rows) != data['samples']:
        raise ValueError('Incomplete recording')
    grid = EndpointMap()
    key = previous = None
    base = pose = (0., 0., 0.)
    last, finish, prior = 0, -math.inf, None
    outcomes = Counter()
    poses = []
    keyframes = misses = 0
    lost = None
    for item in rows:
        now, sweep = item['now'], unpack(item['sweep'])
        issue = reject(sweep, now, last, finish)
        if item.get('cancel') or item.get('error') or issue:
            lost = issue or 'interrupted'
            break
        if prior is not None and not 0 < now-prior <= .30:
            lost = 'poll_deadline'
            break
        last, finish, prior = sweep.sequence, sweep.finished, now
        points = binned(sweep, data['pose'])
        if key is None:
            key = points
        else:
            anchor = align(key, points)
            step = anchor if key is previous else align(previous, points)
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
            if (math.hypot(*anchor.pose[:2]) >= .04 or
                    abs(anchor.pose[2]) >= math.radians(2.5)):
                key, base = points, pose
                keyframes += 1
        previous = points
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
                comparisons=dict(outcomes), keyframe_changes=keyframes,
                final_forward_mm_left_mm_ccw_deg=end,
                last_five_median_forward_mm_left_mm_ccw_deg=final_five_median,
                endpoint_map=grid.summary())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    parser.add_argument('--profile', type=Path, help='Record stopped bridge before replay')
    parser.add_argument('--samples', type=int, default=120)
    args = parser.parse_args()
    if args.profile:
        data = capture(json.loads(args.profile.read_text()), BridgeC1Reader(), args.samples)
        with args.file.open('x') as f:
            json.dump(data, f, allow_nan=False)
    else:
        data = json.loads(args.file.read_text())
    report = track(data)
    print(json.dumps(report, allow_nan=False))
    return 0 if report['result'] == 'STUDY_ONLY' else 2


if __name__ == '__main__':
    raise SystemExit(main())
