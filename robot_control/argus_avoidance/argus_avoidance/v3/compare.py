"""Verify matched offline traces and publish small evaluation tables only."""
import argparse
import csv
import json
from pathlib import Path

from .metrics import localization, measurements
from .corner_metrics import corner_stats


def identity(data):
    result = data['result']
    return tuple(result[k] for k in ('room', 'seed', 'stress'))


def validate(data, reference, *, benchmark=True):
    """Demos may share a wider planner, but scoring always uses the 16 cm strip."""
    result = data['result']
    baseline = reference['result']
    width = result.get('planner_width_cm', 16)
    if (data['room'] != reference['room'] or data['envelope'] != reference['envelope']
            or data['trace'][0]['ranges'] != reference['trace'][0]['ranges']
            or width != baseline.get('planner_width_cm', 16)
            or width not in (16, 38, 44) or (benchmark and width != 16)
            or result.get('duration_s') != baseline.get('duration_s')
            or result['delay_aware'] != baseline['delay_aware']
            or (benchmark and not result['delay_aware']) or any(
                result[key] != baseline[key]
                for key in ('room', 'seed', 'stress', 'noise_m', 'angle_deg', 'reachable_cells'))):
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
            row['duration_s'] = result.get('duration_s')
            row['turns'] = result['transitions'].get('REORIENT', 0)
            if 'v35' in groups:
                # The terminal contact substep has a pose but no pilot diagnostics.
                row.update(corner_stats(trace))
            # A substep contact can end the trace between sensor samples.
            # Keep its score and failure even when pose/strip replay is unavailable.
            errors = localization(data) if policy != 'loops' and not row['contacts'] else {}
            for name in ('max_position_m', 'p95_position_m', 'max_yaw_deg', 'p95_yaw_deg'):
                row[name] = errors.get(name)
            tracker = next((q for q in reversed(trace) if 'abandoned' in q), {})
            for name in ('arrivals', 'abandoned'):
                row[name] = tracker.get(name)
            row['ambiguous_ticks'] = (sum(q.get('ambiguous', False) for q in trace)
                                      if 'ambiguous' in trace[0] else None)
            reasons = tracker.get('discard_reasons')
            if reasons is not None and sum(reasons.values()) != row['abandoned']:
                raise ValueError(f'Inconsistent discard counts for {key}')
            for reason in ('deviation', 'stalled', 'forward_veto', 'no_clear_exit', 'invalid_route'):
                row[reason] = reasons.get(reason, 0) if reasons is not None else None
            trials.append(row)
            if not row['contacts'] and result['min_clearance_m'] > .03:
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
    parser.add_argument('--v3', type=Path)
    parser.add_argument('--v31', type=Path)
    parser.add_argument('--v34', type=Path)
    parser.add_argument('--v34rank', type=Path)
    parser.add_argument('--v35', type=Path)
    args = parser.parse_args()
    groups = {p: getattr(args, p).glob('*.json') for p in ('loops', 'v3', 'v31', 'v34', 'v34rank', 'v35')
              if getattr(args, p)}
    if len(groups) < 2:
        parser.error('Select at least two policies')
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
