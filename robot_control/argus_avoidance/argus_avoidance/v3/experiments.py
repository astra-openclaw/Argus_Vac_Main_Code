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
    parser.add_argument('mode', choices=('demo', 'new-rooms', 'hour'))
    parser.add_argument('folder', type=Path)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--width-cm', type=int, choices=(16, 38, 44), default=16)
    args = parser.parse_args()
    if args.mode != 'demo' and args.width_cm != 16:
        parser.error('Keep the planner strip at 16 cm for paired evaluations')
    if args.mode == 'new-rooms':
        jobs = [(args.folder, room, policy, 300, 97, stress, 16)
                for room in NEW_ROOMS.values() for stress in ('nominal', 'combined')
                for policy in ('loops', 'v3')]
    else:
        duration = 3600 if args.mode == 'hour' else 60
        jobs = [(args.folder, CASES['alcove-a'], policy, duration, 41, 'nominal',
                 args.width_cm if policy == 'v3' else 16) for policy in ('loops', 'v3')]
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
