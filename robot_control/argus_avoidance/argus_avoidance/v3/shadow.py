"""Read-only C1 navigation. No serial owner, drive client or start endpoint."""
import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import signal
import time

from ..c1 import Sweep
from ..c1_bridge import BridgeC1Reader
from ..clearance_v2 import Envelope
from ..delay_v2 import DelayBudget
from ..lidar_v2 import LidarNavigator
from ..loops_v22 import AttemptHistory, approach_reserve
from ..mission_v2 import Supervisor
from .mapping import CELL, pixel
from .tracking import Tracker

# Uncommissioned geometry for diagnostic comparisons only.
BODY = Envelope(.22, .18, .19, .04, .32)
END = {'CANCELLED', 'FAULT_STOP', 'INCOMPLETE', 'TIMEOUT', 'COMPLETE'}


class DisabledDrive:
    """No transport or arming switch. Never forward shadow proposals."""
    def send(self, direction):
        if direction is not None:
            raise PermissionError('Physical drive is disabled')


@dataclass(frozen=True)
class Measurement:
    """Optional independently measured axle increment for replay tests only."""
    metres: float
    radians: float
    stopped: bool


def reject(s, now, last, finish):
    if s is None:
        return 'missing'
    if type(s.sequence) is not int or s.sequence <= last:
        return 'duplicate_or_reset'
    if not (finish <= s.started < s.finished <= now and now-s.started <= .30):
        return 'stale_or_clock'
    if (type(s.nodes) is not int or s.nodes < 100 or len(s.ranges) != 72
            or not all(.05 <= r <= 12. for r in s.ranges)):
        return 'incomplete'
    return None


def inspect_floor(pilot):
    """Probe current lane feasibility without changing the active plan."""
    probe = Tracker(16)
    g = probe.grid = pilot.grid
    if g.distance is None:
        return {}
    radius = math.hypot(max(BODY.front, BODY.rear), BODY.half_width)+BODY.margin
    u, v = pixel(g.x, g.y)
    if not (0 <= u < g.evidence.shape[1] and 0 <= v < g.evidence.shape[0]):
        return {'outside_map': True}
    path = probe.guidance(0., radius)
    return dict(probe.reasons, start_observed=bool(g.evidence[v, u] < 0),
                start_gap_m=float(g.distance[v, u]*CELL),
                required_m=radius, possible_cells=len(path.cells))


class Shadow:
    def __init__(self, pose, seconds):
        self.pose = pose
        self.pilot = Tracker(16)
        self.history = AttemptHistory()
        self.reserve = approach_reserve(DelayBudget().reserve, BODY.horizon)
        self.nav = LidarNavigator(Supervisor(seconds, 1., 18., 4, 1.6), BODY,
                                  front_deg=pose[0], x=pose[1], y=pose[2],
                                  pivot_travel=self.reserve)
        self.last, self.finish = 0, -math.inf
        self.state = 'STOPPED'
        self.remaining = None
        self.started = self.previous = None
        self.fault = None
        self.drive = DisabledDrive()

    def tick(self, now, sweep, *, measurement=None, cancel=False, error=None):
        if self.state in END:
            raise RuntimeError('Terminal session. A fresh explicit run is required.')
        if self.started is None:
            self.started = now
        pilot, previous = self.pilot, self.state
        # No requests are executed, so the virtual actuator is always at rest
        # unless an independent replay measurement explicitly says otherwise.
        stopped, progress = True, False
        if measurement is not None:
            m = measurement
            if (type(m.stopped) is not bool or not math.isfinite(m.metres)
                    or not math.isfinite(m.radians)):
                error = 'invalid_measurement'
            else:
                stopped = m.stopped
                pilot.advance(now, m.metres, m.radians)
                progress = m.metres > .01 and not stopped
                if self.remaining is not None:
                    sign = 1 if self.nav.navigator.direction == 'left' else -1
                    self.remaining -= sign*math.degrees(m.radians)
                    if self.remaining > 180.000001:
                        error = 'turn_out_of_bounds'
        reason = error or reject(sweep, now, self.last, self.finish)
        if self.previous is not None and now-self.previous > .30:
            reason = 'poll_deadline'
        self.previous = now
        if not reason:
            self.last, self.finish = sweep.sequence, sweep.finished
        pilot.observe(now, None if reason else sweep, self.pose)
        if not pilot.fresh:
            reason = reason or 'registration'
        # A broken stream latches immediately. A single registration miss
        # gets a supervised HOLD, with the existing one-second deadline.
        hard = not cancel and reason is not None and reason != 'registration'
        if previous == 'STOPPED' and reason and not cancel:
            hard = True
        if hard:
            self.fault = reason
        accepted = None if reason else sweep
        preferred = None
        left = right = 1.
        pause = False
        if not cancel and accepted and previous == 'ASSESS' and stopped:
            preferred, left, right = pilot.suggest(
                now, sweep, self.pose, BODY, (), self.reserve, self.history)
            pause = pilot.reassess or preferred is None
        elif previous == 'EXPLORE':
            pause = pilot.brake(self.reserve)
        done = self.remaining is not None and self.remaining <= 1.
        if self.remaining is not None:
            magnitude = min(180., max(.1, self.remaining))
            if self.nav.navigator.direction == 'left':
                left = magnitude
            else:
                right = magnitude
        state = self.nav.step(now, accepted, start=previous == 'STOPPED',
                              stopped=stopped, progress=progress, pause=pause,
                              cancel=cancel, fault=hard, turn_done=done,
                              left_deg=left, right_deg=right, preferred=preferred)
        if state == 'STOPPED':
            state = 'CANCELLED' if cancel else 'FAULT_STOP'
        if state == 'FAULT_STOP':
            self.fault = self.fault or reason or 'supervisor_deadline'
        direction = self.nav.navigator.direction if state not in END else None
        if state == 'REORIENT' and self.remaining is None:
            self.remaining = left if direction == 'left' else right
            angle = self.remaining if direction == 'left' else -self.remaining
            self.history.selected(pilot.x, pilot.y, pilot.yaw, math.radians(angle))
        if state != 'REORIENT':
            self.remaining = None
        self.state = state
        self.drive.send(None)
        return dict(state=state, proposal=direction, remaining_deg=self.remaining,
                    reason=reason or self.nav.observation.reason, fault=self.fault,
                    accepted=pilot.fresh, bounds_m=self.nav.observation.bounds,
                    pivot_gap_m=self.nav.reserve, reserve_m=self.reserve,
                    progress=progress, measured=measurement is not None,
                    mode=pilot.path.mode if pilot.fresh else 'hold',
                    route_cells=len(pilot.path.cells) if pilot.fresh else 0,
                    candidates=dict(pilot.reasons), drive_enabled=False,
                    no_progress_limit=state == 'INCOMPLETE' and now-self.started >= 18.)


def recovery_probe(reader, last, finish, clock=time.monotonic, sleep=time.sleep):
    """Bounded read-only recheck. Never reset a fault, start a service or drive."""
    good = 0
    for _ in range(5):
        sleep(.20)
        try:
            s = reader.latest
            if reject(s, clock(), last, finish):
                good = 0
                continue
        except OSError:
            good = 0
            continue
        last, finish = s.sequence, s.finished
        good += 1
        if good == 3:
            return 'fresh_again_restart_required'
    return 'still_faulted'


def record(sweep):
    if sweep is None:
        return None
    row = asdict(sweep)
    row['ranges'] = [v if math.isfinite(v) else None for v in sweep.ranges]
    return row


def unpack(row):
    if row is None:
        return None
    return Sweep(row['sequence'], row['started'], row['finished'],
                 tuple(math.nan if v is None else v for v in row['ranges']), row['nodes'])


def run(args, cancelled=lambda: False):
    from .shadow_view import draw
    args.folder.mkdir(mode=0o700, parents=True, exist_ok=False)
    if args.replay:
        records = iter(json.loads(line) for line in args.replay.read_text().splitlines())
        header = next(records)
        pose, seconds = header['pose'], header['seconds']
    else:
        config = json.loads(args.profile.read_text())
        pose = [config[k] for k in ('front_deg', 'sensor_x', 'sensor_y')]
        seconds = args.seconds
    session = Shadow(pose, seconds)
    reader = None if args.replay else BridgeC1Reader(timeout=.12)
    counts, transitions = Counter(), []
    total = 0
    deadline = time.monotonic()
    with (args.folder/'capture.jsonl').open('x') as log:
        print(json.dumps(dict(pose=pose, seconds=seconds)), file=log)
        while session.state not in END:
            if reader is None:
                item = next(records, None)
                if item is None:
                    raise ValueError('Replay ended before a terminal state')
            else:
                error, s, cancel = None, None, False
                try:
                    time.sleep(max(0., deadline-time.monotonic()))
                    deadline = time.monotonic()+.20
                    s = reader.latest
                except OSError:
                    error = 'bridge_unavailable'
                except KeyboardInterrupt:
                    cancel = True
                if s and not (math.isfinite(s.started) and math.isfinite(s.finished)):
                    s, error = None, 'invalid_timestamp'
                item = dict(now=time.monotonic(), sweep=record(s), error=error,
                            cancel=cancel or cancelled())
            if cancelled():
                item['cancel'] = True
            print(json.dumps(item, allow_nan=False), file=log)
            row = session.tick(item['now'], unpack(item['sweep']),
                               cancel=item['cancel'], error=item['error'])
            total += 1
            counts[row['reason']] += 1
            if not transitions or row['state'] != transitions[-1]:
                transitions.append(row['state'])
                print(json.dumps(row), flush=True)
            if total % 5 == 0 or session.state in END:
                row['floor_probe'] = inspect_floor(session.pilot)
                draw(args.folder/'map.png', session.pilot, row)
    result = dict(ticks=total, transitions=transitions, reasons=counts, final=row)
    if session.state == 'FAULT_STOP' and reader and not cancelled():
        result['recheck'] = recovery_probe(reader, session.last, session.finish)
    (args.folder/'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--profile', type=Path)
    source.add_argument('--replay', type=Path)
    parser.add_argument('--seconds', type=int, default=20)
    import threading
    interrupted = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: interrupted.set())
    signal.signal(signal.SIGTERM, lambda *_: interrupted.set())
    run(parser.parse_args(), interrupted.is_set)
