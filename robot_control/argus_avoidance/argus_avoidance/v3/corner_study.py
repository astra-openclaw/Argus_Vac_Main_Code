"""Recreate short approach trials from saved V3.4 simulation poses."""
import argparse
from dataclasses import replace
import json
from pathlib import Path

from ..closed_loop_v2 import run
from ..heldout_v2 import CASES
from .compare import validate
from .corner_metrics import corner_stats


def pairs(old, new):
    for folder, name in [('v34', 'galley-a-41-combined'), ('v34', 'office-a-41-combined'),
                         ('hour', 'alcove-a-v34-nominal')]:
        destination = 'hour' if folder == 'hour' else 'v35'
        yield old/folder/(name+'.json'), new/destination/(name.replace('-v34-', '-v35-')+'.json')


def approaches(old, output):
    output.mkdir(parents=True, exist_ok=False)
    for (before, _), second in zip(pairs(old, output), (97, 205, 411)):
        data = json.loads(before.read_text(encoding='utf8'))
        info = data['result']
        assert info['policy'] == 'v34'
        # Only the plant starts at this pose. Both pilots start with blank maps,
        # empty command queues, a fresh mission and the same noise sequence.
        frame = data['trace'][second*5]
        if frame['t'] != second:
            raise ValueError('Unexpected trace cadence')
        room = replace(CASES[info['room']], start=tuple(frame['pose']))
        reference = None
        for policy in ('v34', 'v35'):
            trial = run(room, seconds=45, seed=info['seed'], stress=info['stress'],
                        noise=info['noise_m'], angle=info['angle_deg'], policy=policy,
                        delay_aware=True)
            if reference is None:
                reference = trial
            validate(trial, reference)
            name = f'{room.name}-{policy}.json'
            (output/name).write_text(json.dumps(trial, allow_nan=False), encoding='utf8')
            print(name, trial['result']['outcome'], corner_stats(trial['trace']), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    approaches(args.baseline, args.output)
