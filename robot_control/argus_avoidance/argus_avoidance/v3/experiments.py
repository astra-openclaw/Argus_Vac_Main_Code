"""Isolated simulation scenarios for the V3 alpha. Run as a module."""
import argparse
import csv
import json
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from ..closed_loop_v2 import run
from ..heldout_v2 import CASES
from ..rooms_v2 import Room

# Frozen before evaluation. Obstacles are visible in the simulated scan plane.
NEW_ROOMS = {
    'elbow': Room('elbow', 4.6, 3.9, ((0., 1.25, 3.25, 3.9),),
                  (), (.65, .60, 0.)),
    'pocket': Room('pocket', 4.6, 4.2,
                   ((1., 1., 1.25, 3.3), (1., 3.05, 3.6, 3.3),
                    (3.35, 1., 3.6, 3.3)), (), (2.3, .55, math.pi/2)),
    'split': Room('split', 5.6, 3.6,
                  ((2.65, 0., 2.85, 1.3), (2.65, 2.25, 2.85, 3.6)),
                  ((4.2, 1.8, .13),), (.6, 1.78, 0.)),
}


EXTRA_ROOMS = {
    'zigzag': Room('zigzag', 5.8, 4.4,
                   ((1.75, 0., 2., 2.85), (3.75, 1.55, 4., 4.4)),
                   (), (.75, .80, .32)),
    'pillars': Room('pillars', 4.8, 4.,
                    (), tuple((x, y, .14) for x in (1.5, 3.3)
                              for y in (1.2, 2.8)), (.65, 2., -.18)),
}


def simulate(job):
    folder, room, policy, seconds, seed, stress, width = job
    result = run(room, seconds=seconds, seed=seed, stress=stress, policy=policy,
                 width_cm=width, delay_aware=True, record_minutes=True)
    filename = f'{room.name}-{policy}-{stress}.json'
    (folder / filename).write_text(json.dumps(result, allow_nan=False), encoding='utf8')
    stats = result['result']
    return {key: stats[key] for key in (
        'room', 'policy', 'stress', 'seed', 'elapsed', 'outcome',
        'coverage_pct', 'repeat_pct', 'min_clearance_m', 'distance_m')}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('demo', 'new-rooms', 'extra', 'hour'))
    parser.add_argument('--policies', nargs='+', choices=('loops', 'v3', 'v31', 'v34', 'v34rank', 'v35'),
                        default=['loops', 'v3'])
    parser.add_argument('folder', type=Path)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--width-cm', type=int, choices=(16, 38, 44), default=16)
    args = parser.parse_args()
    if args.mode != 'demo' and args.width_cm != 16:
        parser.error('Keep the planner strip at 16 cm for paired evaluations')
    if len(set(args.policies)) != len(args.policies):
        parser.error('Duplicate policy')
    if args.mode in ('new-rooms', 'extra'):
        rooms = EXTRA_ROOMS if args.mode == 'extra' else NEW_ROOMS
        jobs = [(args.folder, room, policy, 300, 97, stress, 16)
                for room in rooms.values() for stress in ('nominal', 'combined')
                for policy in args.policies]
    else:
        duration = 3600 if args.mode == 'hour' else 60
        jobs = [(args.folder, CASES['alcove-a'], policy, duration, 41, 'nominal',
                 args.width_cm if policy != 'loops' else 16) for policy in args.policies]
    args.folder.mkdir(parents=True, exist_ok=False)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(simulate, jobs))
    with (args.folder / 'summary.csv').open('w', newline='', encoding='utf8') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for r in rows:
        print(r['room'], r['policy'], r['stress'], r['outcome'],
              f"{r['coverage_pct']:.2f}% reference traversal")


if __name__ == '__main__':
    main()
