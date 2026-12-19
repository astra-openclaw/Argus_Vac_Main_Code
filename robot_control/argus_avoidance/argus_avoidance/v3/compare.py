"""Verify matched offline traces and publish small evaluation tables only."""
import argparse
import csv
import json
from pathlib import Path

from .metrics import localization, measurements


def identity(data):
    result = data['result']
    return tuple(result[k] for k in ('room', 'seed', 'stress'))


def validate(data, reference):
    result = data['result']
    if (data['room'] != reference['room'] or data['envelope'] != reference['envelope']
            or data['trace'][0]['ranges'] != reference['trace'][0]['ranges']
            or result.get('planner_width_cm', 16) != 16
            or not result['delay_aware'] or any(
                result[key] != reference['result'][key]
                for key in ('seed', 'stress', 'noise_m', 'angle_deg', 'reachable_cells'))):
        raise ValueError(f'Unmatched benchmark {identity(data)}')


def tables(groups, expected):
    trials, widths, minutes = [], [], []
    indexed = {}
    keys = None
    for policy, paths in groups.items():
        records = {}
        for path in sorted(paths):
            data = json.loads(path.read_text(encoding='utf8'))
            if data['result']['policy'] != policy:
                continue
            key = identity(data)
            if key in records:
                raise ValueError(f'Duplicate {key}')
            records[key] = path
        if len(records) != expected or (keys is not None and records.keys() != keys):
            raise ValueError(f'Unmatched set for {policy} ({len(records)} records)')
        keys = records.keys()
        indexed[policy] = records
    for key in sorted(keys):
        reference = None
        for policy, records in indexed.items():
            data = json.loads(records[key].read_text(encoding='utf8'))
            if reference is None:
                reference = data
            validate(data, reference)
            result, trace = data['result'], data['trace']
            row = {k: result[k] for k in (
                'room', 'seed', 'stress', 'policy', 'outcome', 'elapsed', 'coverage_pct',
                'repeat_pct', 'distance_m', 'min_clearance_m', 'reachable_cells')}
            row['contacts'] = int(any(q['clearance'] <= 0 for q in trace))
            errors = localization(data) if policy != 'loops' else {}
            for name in ('max_position_m', 'p95_position_m', 'max_yaw_deg', 'p95_yaw_deg'):
                row[name] = errors.get(name)
            for name in ('arrivals', 'abandoned'):
                row[name] = trace[-1].get(name)
            row['ambiguous_ticks'] = (sum(q['ambiguous'] for q in trace)
                                      if policy == 'v31' else None)
            trials.append(row)
            widths.extend(measurements(data))
            for minute, coverage in result.get('minutes', []):
                minutes.append(dict(room=key[0], seed=key[1], stress=key[2], policy=policy,
                                    minute=minute, coverage_pct=coverage))
    return {'trials': trials, 'widths': widths, 'minutes': minutes}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--count', required=True, type=int)
    parser.add_argument('--loops', type=Path)
    parser.add_argument('--v3', type=Path, required=True)
    parser.add_argument('--v31', type=Path, required=True)
    args = parser.parse_args()
    groups = {p: getattr(args, p).glob('*.json') for p in ('loops', 'v3', 'v31')
              if getattr(args, p)}
    result = tables(groups, args.count)
    args.output.mkdir(parents=True, exist_ok=False)
    for name, rows in result.items():
        if not rows:
            continue
        with (args.output/f'{name}.csv').open('x', newline='', encoding='utf8') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
    print(f'Checked {len(groups)} policies across {args.count} matched trials')


if __name__ == '__main__':
    main()
