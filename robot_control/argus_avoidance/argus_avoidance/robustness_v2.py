"""Offline paired generalization benchmark. Never tune on the held-out traces."""
import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .closed_loop_v2 import run
from .heldout_v2 import CASES

PROFILES = ('nominal', 'slip', 'lag', 'combined')
SEEDS = (41, 73)


def trial(item):
    folder, case, seed, profile, aware, *selection = item
    policy = selection[0] if selection else 'recovery'
    record = run(CASES[case], seed=seed, policy=policy, stress=profile, delay_aware=aware)
    out = folder / f'{case}-{seed}-{profile}.json'
    out.write_text(json.dumps(record, allow_nan=False))
    result = record['result']
    return record['trace'][0]['ranges'], {
        k: result[k] for k in ('room', 'seed', 'stress', 'outcome', 'elapsed',
                               'coverage_pct', 'repeat_pct', 'min_clearance_m',
                               'distance_m', 'reachable_cells')}


def benchmark(folder, workers, aware=False, policy='recovery'):
    folder.mkdir(parents=True, exist_ok=False)
    jobs = [(folder, case, seed, profile, aware, policy) for case in sorted(CASES)
            for seed in SEEDS for profile in PROFILES]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        results = list(pool.map(trial, jobs))
    for start in range(0, len(results), len(PROFILES)):
        if any(scan != results[start][0] for scan, _ in results[start:start+len(PROFILES)]):
            raise ValueError('Initial scans differ across matched conditions')
    with (folder/'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0][1]))
        writer.writeheader()
        writer.writerows(row for _, row in results)
    print(len(results), 'trials; matching initial scans verified')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--workers', type=int, default=8)
    parser.add_argument('--delay-aware', action='store_true')
    parser.add_argument('--policy', choices=('recovery', 'coverage', 'loops', 'v3', 'v31', 'v34', 'v34rank', 'v35'), default='recovery')
    args = parser.parse_args()
    benchmark(args.folder, args.workers, args.delay_aware, args.policy)
