"""Offline-only wall and relative-pose comparisons. No actuator or map updates."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median

import numpy as np

from .registration import walls
from .relative import align, binned, cloud
from .shadow import reject, unpack
from .stationary_capture import FORMAT


def read(path):
    """Support stationary captures and the original shadow JSONL format."""
    text = path.read_text(encoding='utf8')
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        header, *rows = map(json.loads, text.splitlines())
        return header['pose'], rows
    if data['format'] != FORMAT or len(data['rows']) != data['samples']:
        raise ValueError('Incomplete or unknown recording')
    return data['pose'], data['rows']


def exact_points(sweep, returns, pose):
    """Reject mixed frames or invalid detail. Never synthesize missing rays."""
    if not 36 <= len(returns) <= min(sweep.nodes, 1024):
        raise ValueError('Invalid return count')
    minima = [math.inf]*72
    for angle, distance, quality in returns:
        if (type(angle) not in (int, float) or not 0 <= angle < 360
                or type(distance) not in (int, float) or not .05 <= distance <= 12.
                or type(quality) is not int or not 1 <= quality <= 63):
            raise ValueError('Invalid detail')
        i = int(angle//5)
        minima[i] = min(minima[i], distance)
    if tuple(minima) != sweep.ranges:
        raise ValueError('Returns do not reproduce safety bins')
    angles, depths, _ = zip(*returns)
    return cloud(depths, angles, pose)


def stats(values):
    if not values:
        return None
    return dict(median=round(median(values), 4), maximum=round(max(values), 4))


def study(pose, rows):
    """Compare independently to the first sweep and to the previous one.

    Stop at the first stream fault. Failure to find walls is an observation,
    so the offline comparisons can continue even if the pilot would stop.
    """
    if len(pose) != 3 or not all(type(x) in (int, float) and math.isfinite(x) for x in pose):
        raise ValueError('Invalid sensor pose')
    if len(rows) < 2:
        raise ValueError('Need at least two observations')
    first = previous = dense_first = initial = None
    detailed = 'returns' in rows[0]
    dense_matches = Counter()
    last, finish, prior = 0, -math.inf, None
    anchor, pairs, wall = Counter(), Counter(), Counter()
    scores, nodes, translation, heading, spans = [], [], [], [], []
    fault = None
    for item in rows:
        now, raw = item['now'], item['sweep']
        if item.get('error') or item.get('cancel'):
            fault = 'bridge_error_or_cancel'
            break
        if type(now) not in (int, float) or not math.isfinite(now):
            raise ValueError('Invalid timestamp')
        if prior is not None and not 0 < now-prior <= .30:
            fault = 'poll_deadline'
            break
        if raw is not None and (not all(type(raw[k]) in (int, float) and math.isfinite(raw[k])
                                       for k in ('started', 'finished'))
                                or any(v is not None and type(v) not in (int, float)
                                       for v in raw['ranges'])):
            raise ValueError('Malformed sweep')
        sweep = unpack(raw)
        fault = reject(sweep, now, last, finish)
        if fault:
            break
        last, finish, prior = sweep.sequence, sweep.finished, now
        nodes.append(sweep.nodes)
        diag = {}
        fit = walls(sweep.scan(*pose), diagnostics=diag)
        scores.append(diag['score'])
        spans.append(diag['spans'])
        wall['weak' if fit is None else 'two_axes' if all(fit[1]) else 'missing_axis'] += 1
        points = binned(sweep, pose)
        if detailed != ('returns' in item):
            raise ValueError('Inconsistent detail stream')
        if detailed:
            dense = exact_points(sweep, item['returns'], pose)
            if dense_first is None:
                dense_first = dense
            else:
                dense_matches[align(dense_first, dense).reason] += 1
        if first is None:
            initial = sweep
            first = previous = points
            continue
        match = align(first, points)
        anchor[match.reason] += 1
        pairs[(match if previous is first else align(previous, points)).reason] += 1
        previous = points
        if match.pose is not None:
            x, y, yaw = match.pose
            translation.append(1000*math.hypot(x, y))
            heading.append(abs(math.degrees(yaw)))
    # Count dropout evidence over the entire recording, but never match past
    # a fault. Show the full denominator even when the first sweep was bad.
    missing_bins = Counter(i for row in rows if row.get('sweep')
                           for i, v in enumerate(row['sweep']['ranges']) if v is None)
    # Readers poll a subset of revolutions. Use the sequence delta, not
    # the number of samples saved, to estimate the acquisition frequency.
    hz = ((last-initial.sequence)/(finish-initial.finished) if len(nodes) > 1 else None)
    return dict(drive_enabled=False, recorded=len(rows), sweeps=len(nodes),
                observed_sweep_hz=round(hz, 3) if hz else None,
                stream_fault=fault, missing_bins=dict(missing_bins),
                detailed_to_first=dict(dense_matches) if detailed else None,
                nodes=stats(nodes), walls=dict(wall), wall_score=stats(scores),
                median_spans_xy=np.median(spans, axis=0).tolist() if spans else None,
                to_first=dict(anchor), consecutive=dict(pairs),
                relative_mm=stats(translation), relative_deg=stats(heading))


def sector_minima(rays, degrees):
    """Match C1 integer sector indexing even with unequal samples per bin."""
    bins = np.full(72, np.inf)
    np.minimum.at(bins, (degrees//5).astype(int), rays)
    return bins


def compare(ray_count=360):
    """Paired known-motion tests using identical simulated rays for both paths."""
    from ..rooms_v2 import ROOMS, Sensor
    from .experiments import EXTRA_ROOMS, NEW_ROOMS
    rooms = [*ROOMS.values(), *NEW_ROOMS.values(), *EXTRA_ROOMS.values()]
    offsets = ((.04, -.03, 2.), (-.025, .02, -3.), (.03, 0., 0.), (0., 0., 4.))
    result = {}
    degrees = (np.arange(ray_count)+.5)*360/ray_count
    bearings = np.radians(7.5-degrees)
    for n in (72, ray_count):
        position, heading, outcomes = [], [], Counter()
        for room in rooms:
            x, y, yaw = room.start
            c, s = math.cos(yaw), math.sin(yaw)
            for seed in (37, 97):
                sensor = Sensor(room, seed, .005)
                def sample(pose):
                    rays = sensor.rays(pose, bearings)
                    data = sector_minima(rays, degrees) if n == 72 else rays
                    return cloud(data, (np.arange(n)+.5)*360/n, (7.5, .08, 0.))
                ref = sample(room.start)
                for dx, dy, deg in offsets:
                    target = (x+c*dx-s*dy, y+s*dx+c*dy, yaw+math.radians(deg))
                    fit = align(ref, sample(target))
                    outcomes[fit.reason] += 1
                    if fit.pose is not None:
                        u, v, theta = fit.pose
                        position.append(1000*math.hypot(u-dx, v-dy))
                        heading.append(abs(math.degrees(theta)-deg))
        result[n] = dict(outcomes=dict(outcomes), position_error_mm=stats(position),
                         heading_error_deg=stats(heading))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--replay', type=Path)
    source.add_argument('--synthetic', action='store_true')
    source.add_argument('--synthetic-500', action='store_true',
                        help='Ideal 0.72 degree spacing versus the same rays in 72 bins')
    args = parser.parse_args()
    result = study(*read(args.replay)) if args.replay else compare(500 if args.synthetic_500 else 360)
    print(json.dumps(result, indent=2, allow_nan=False))
    return 2 if result.get('stream_fault') else 0


if __name__ == '__main__':
    raise SystemExit(main())
