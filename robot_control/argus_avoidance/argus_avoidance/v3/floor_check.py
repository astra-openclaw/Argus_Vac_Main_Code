"""Stationary floor check. Reads existing bridge endpoints. Never arms or drives."""
import argparse
import json
import math
from pathlib import Path
import time

from ..c1_bridge import BridgeC1Reader
from ..manual_guard import observation_code, raw_clock, read_observation
from .shadow import Shadow, inspect_floor

STATE = 'http://127.0.0.1:8766/state'
CAMERA = 'http://127.0.0.1:8767/status'


def stationary(data):
    if (not isinstance(data, dict) or data.get('mode') != 'stopped'
            or data.get('follow_pending') is not False
            or any(type(data.get(k)) is not int or data[k] != 0 for k in ('left', 'right'))
            or any(type(data.get(k)) is not int for k in ('boot_id', 'epoch'))):
        raise ValueError('Stopped, zero commands and no pending start required')
    return data['boot_id'], data['epoch']


def check(profile, reader, fetch=read_observation, clock=time.monotonic,
          sleep=time.sleep, camera_clock=raw_clock):
    pose = [profile[k] for k in ('front_deg', 'sensor_x', 'sensor_y')]
    session = Shadow(pose, 8.)
    issues = set()
    initial = None
    last_camera = -math.inf
    worst_age = 0.
    min_forward = min_pivot = math.inf
    ticks = 0

    def status():
        nonlocal initial, last_camera
        state = fetch(STATE)
        stamp = stationary(state)
        if initial is not None and initial != stamp:
            raise ValueError('Controller restarted or ownership changed')
        initial = stamp
        if state.get('guard') != 'clear' or state.get('guard_latched') is not False:
            issues.add('ESP32 guard unavailable, blocked or latched')
        frame = fetch(CAMERA)
        if observation_code(frame, camera_clock()) != 0:
            reason = frame.get('reason', '') if isinstance(frame, dict) else ''
            issues.add('Floor calibration expired' if 'calibration expired' in str(reason)
                       else 'Camera blocked, stale or unavailable')
        elif frame['captured_at'] <= last_camera:
            issues.add('Repeated camera frame')
        else:
            last_camera = frame['captured_at']

    status()
    due = clock()
    while True:
        sleep(max(0., due-clock()))
        due = clock()+.20
        sweep = reader.latest
        now = clock()
        row = session.tick(now, sweep)
        ticks += 1
        if not row['accepted'] or row['state'] == 'FAULT_STOP':
            reason = row['fault'] or row['reason']
            issues.add('Scan check failed: ' + str(reason))
            if reason == 'registration' and session.pilot.grid.registration_issue:
                issues.add(session.pilot.grid.registration_issue)
            return dict(result='BLOCKED', drive_enabled=False, ticks=ticks,
                        issues=sorted(issues))
        worst_age = max(worst_age, now-sweep.started)
        if not row['bounds_m'] or row['pivot_gap_m'] is None:
            raise ValueError('Clearance evidence unavailable')
        min_forward = min(min_forward, row['bounds_m'][0])
        min_pivot = min(min_pivot, row['pivot_gap_m'])
        if row['state'] == 'TIMEOUT':
            break
        if row['state'] in ('CANCELLED', 'INCOMPLETE') or ticks >= 50:
            raise ValueError('Stationary sample window incomplete')
        if ticks % 5 == 0:
            status()
    probe = inspect_floor(session.pilot)
    status()
    if min_forward <= 0:
        issues.add('Forward path vetoed')
    if min_pivot <= 0:
        issues.add('Insufficient pivot reserve')
    if not probe.get('start_free'):
        issues.add('Start cell excluded')
    if not probe.get('possible_cells'):
        issues.add('No eligible route')
    return dict(result='BLOCKED' if issues else 'STATIONARY_CHECK_ONLY',
                drive_enabled=False, ticks=ticks, max_scan_age_ms=round(1000*worst_age),
                min_forward_bound_cm=round(100*min_forward, 1),
                min_pivot_gap_cm=round(100*min_pivot, 1),
                strips=probe.get('strips', 0), candidates=probe.get('candidates', 0),
                issues=sorted(issues))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', required=True, type=Path)
    args = parser.parse_args()
    try:
        result = check(json.loads(args.profile.read_text()), BridgeC1Reader(timeout=.12))
    except (OSError, ValueError, KeyError, TypeError, OverflowError, KeyboardInterrupt) as exc:
        result = dict(result='BLOCKED', drive_enabled=False, issues=[str(exc) or 'Interrupted'])
    print(json.dumps(result, indent=2, allow_nan=False))
    return 2 if result['result'] == 'BLOCKED' else 0


if __name__ == '__main__':
    raise SystemExit(main())
