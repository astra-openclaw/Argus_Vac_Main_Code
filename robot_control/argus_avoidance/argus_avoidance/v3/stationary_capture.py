"""Privately record stopped bridge sweeps, independently of wall matching."""
import argparse
import json
import math
from pathlib import Path
import time
import urllib.request

from argus_avoidance.c1_bridge import BridgeC1Reader
from argus_avoidance.v3.floor_check import STATE, stationary
from argus_avoidance.v3.shadow import record, reject

FORMAT = 'argus-stopped-1'


def controller():
    with urllib.request.urlopen(STATE, timeout=.4) as response:
        return json.load(response)


def capture(profile, reader, samples, fetch=controller, clock=time.monotonic,
            sleep=time.sleep, *, detailed=False, progress=None):
    """No serial port or drive client. Discard the session on ownership changes."""
    if type(samples) is not int or not 2 <= samples <= 300:
        raise ValueError('Expected 2 to 300 samples')
    pose = [profile[k] for k in ('front_deg', 'sensor_x', 'sensor_y')]
    if not all(type(v) in (float, int) and math.isfinite(v) for v in pose):
        raise ValueError('Invalid sensor pose')
    identity = stationary(fetch())
    start = clock()
    # Discard the sweep in progress when stopped state was first observed.
    sleep(.25)
    rows = []
    last, finish = 0, start
    for _ in range(samples):
        due = clock() + .2
        # Detailed snapshots require the existing serial owner's opt-in.
        # Read one immutable revolution so a concurrent update cannot mix frames.
        frame = reader.detail if detailed else None
        if detailed and frame is None:
            raise ValueError('No detailed revolution available')
        s = frame.sweep if detailed else reader.latest
        now = clock()
        if stationary(fetch()) != identity:
            raise ValueError('Controller changed during capture')
        issue = reject(s, now, last, finish)
        if issue not in (None, 'incomplete'):
            raise ValueError('Capture interrupted: ' + issue)
        row = dict(now=now, sweep=record(s))
        if detailed:
            row['returns'] = frame.returns
        rows.append(row)
        last, finish = s.sequence, s.finished
        if progress is not None:
            progress(row)
        if len(rows) < samples:
            sleep(max(0., due-clock()))
    return dict(format=FORMAT, pose=pose, samples=samples, rows=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--samples', type=int, default=40)
    args = parser.parse_args()
    data = capture(json.loads(args.profile.read_text()), BridgeC1Reader(), args.samples)
    args.file.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with args.file.open('x', encoding='utf8') as out:
        json.dump(data, out, allow_nan=False)
    print(f'Stopped capture saved locally ({args.samples} samples). No motion requested.')


if __name__ == '__main__':
    main()
