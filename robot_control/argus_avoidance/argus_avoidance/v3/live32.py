"""Bounded stationary V3.2 preview. GET only, no actuator or pose integration."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import time

from .relative import align, binned
from .fusion import EndpointMap, consistent
from .stationary_capture import BridgeC1Reader, controller, stationary, reject


def preview(profile, reader, count=40, fetch=controller, clock=time.monotonic, sleep=time.sleep,
            *, map_path=None):
    if type(count) is not int or not 2 <= count <= 300:
        raise ValueError('Expected 2 to 300 samples')
    pose = [profile[k] for k in ('front_deg', 'sensor_x', 'sensor_y')]
    identity = stationary(fetch())
    finish = clock()
    sleep(.25)
    first = previous = prior = None
    grid = EndpointMap()
    previous_pose = (0., 0., 0.)
    last = 0
    worst_age = peak_shift = peak_yaw = 0.
    outcomes = Counter()
    for _ in range(count):
        due = clock()+.2
        sweep = reader.latest
        now = clock()
        issue = reject(sweep, now, last, finish)
        # Leave time for matching and controller verification. Only replace
        # a valid sweep, and never retry a rejected or expired input.
        if not issue and now-sweep.started > .15:
            sleep(.05)
            newest = reader.latest
            now = clock()
            issue = reject(newest, now, sweep.sequence-1, finish)
            sweep = newest
        if issue or (prior is not None and now-prior > .30):
            raise ValueError(issue or 'poll_deadline')
        points = binned(sweep, pose)
        if first is not None:
            anchor = align(first, points)
            pair = anchor if previous is first else align(previous, points)
        if stationary(fetch()) != identity:
            raise ValueError('Controller changed during preview')
        age = clock()-sweep.started
        if not 0 <= age <= .30:
            raise ValueError(f'Stale result at sweep {_+1} ({age*1000:.0f} ms)')
        worst_age = max(worst_age, age)
        if first is None:
            first = previous = points
            grid.observe(sweep.finished, points, previous_pose)
        elif anchor.pose is None:
            outcomes['reference_'+anchor.reason] += 1
            grid.expire(sweep.finished)
        elif pair.pose is None:
            outcomes['pair_'+pair.reason] += 1
            grid.expire(sweep.finished)
        elif not consistent(previous_pose, pair.pose, anchor.pose):
            outcomes['pose_disagreement'] += 1
            grid.expire(sweep.finished)
        else:
            outcomes['matched'] += 1
            previous = points
            previous_pose = anchor.pose
            grid.observe(sweep.finished, points, anchor.pose)
            x, y, yaw = anchor.pose
            peak_shift = max(peak_shift, math.hypot(x, y))
            peak_yaw = max(peak_yaw, abs(yaw))
        last, finish, prior = sweep.sequence, sweep.finished, now
        if _ < count-1:
            sleep(max(0., due-clock()))
    if map_path is not None:
        with map_path.open('x') as output:
            json.dump(grid.export(), output)
    return dict(result='PREVIEW_ONLY' if outcomes['matched'] == count-1 else 'INCONCLUSIVE',
                endpoint_map=grid.summary(),
                drive_enabled=False, sweeps=count, comparisons=dict(outcomes),
                peak_mm=round(1000*peak_shift, 2) if outcomes['matched'] else None,
                peak_deg=round(math.degrees(peak_yaw), 3) if outcomes['matched'] else None,
                max_age_ms=round(1000*worst_age))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--samples', type=int, default=40)
    parser.add_argument('--map', type=Path, help='New private endpoint JSON file')
    args = parser.parse_args()
    try:
        result = preview(json.loads(args.profile.read_text()), BridgeC1Reader(), args.samples,
                         map_path=args.map)
    except (OSError, ValueError, TypeError, KeyError, KeyboardInterrupt) as exc:
        result = dict(result='BLOCKED', drive_enabled=False, reason=str(exc) or 'Interrupted')
    print(json.dumps(result, allow_nan=False))
    return 0 if result['result'] == 'PREVIEW_ONLY' else 2


if __name__ == '__main__':
    raise SystemExit(main())
