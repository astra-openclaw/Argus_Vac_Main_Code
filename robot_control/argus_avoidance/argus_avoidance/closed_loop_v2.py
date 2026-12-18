"""Synthetic offline V2 trial. No map or scoring data is supplied to navigation."""
import argparse
from collections import Counter
from dataclasses import asdict
import json
import math
from pathlib import Path

from .clearance_v2 import Envelope
from .lidar_v2 import LidarNavigator
from .mission_v2 import Supervisor
from .rooms_v2 import ROOMS, Sensor
from .score_v2 import Scorer
from .recent_v2 import Trail
from .oscillation_v2 import HeadingHistory

BODY = Envelope(.22, .18, .19, .04, .32)
DT = .2
SUBSTEPS = 5
# Current decision interval + queued request + braking + 3 cm model allowance.
PIVOT_TRAVEL = .16*(2*DT) + .16**2/(2*.6) + .03
END = {'INCOMPLETE', 'TIMEOUT', 'FAULT_STOP', 'CANCELLED', 'COMPLETE'}


def approach(value, target, limit):
    return value + min(limit, max(-limit, target-value))


def run(room, seconds=300, seed=1, noise=.005, angle=90, dropout=(),
        policy='baseline'):
    """Five decisions/s; perfect simulated standstill, turn and translation feedback."""
    if not 0 < angle <= 180 or seconds <= 0:
        raise ValueError('Invalid trial')
    nav = LidarNavigator(Supervisor(seconds, 1., 18., 4, 1.6), BODY,
                         front_deg=7.5, x=.08, y=0,
                         pivot_travel=PIVOT_TRAVEL if policy in ('predictive', 'recovery') else None)
    sensor, score = Sensor(room, seed, noise), Scorer(room, BODY)
    x, y, yaw = room.start
    if policy not in ('baseline', 'memory', 'adaptive', 'wide', 'predictive', 'recovery'):
        raise ValueError('Unknown policy')
    trail = Trail()
    history = HeadingHistory() if policy == 'recovery' else None
    angles = (angle, 45, 65, 115, 140, 165) if policy in ('adaptive', 'wide', 'predictive', 'recovery') else (angle,)
    if policy == 'wide':
        angles += (25, 180)
    gap = score.update((x, y, yaw))
    speed = omega = distance = 0.
    pending = None
    target = None
    trace, transitions = [], Counter()
    previous = None
    progress = False
    for tick in range(math.ceil((seconds + 3) / DT)):
        now = tick / 5
        sweep = sensor.sweep((x, y, yaw), tick, now)
        if tick in dropout:
            sweep = None
        turning = nav.navigator.direction
        sign = 1 if turning == 'left' else -1
        remaining = angle if target is None else math.degrees(target-yaw)*sign
        # Stop early for queued command and angular deceleration.
        done = target is not None and remaining <= math.degrees(
            abs(omega)*DT + omega**2/(2*4.0)) + 1.
        left = right = angle
        preferred = None
        if policy != 'baseline' and previous == 'ASSESS' and speed == omega == 0:
            preferred, left, right = trail.suggest(now, sweep, nav.pose, BODY, angles, nav.pivot_travel, history)
        state = nav.step(now, sweep, start=tick == 0, stopped=speed == omega == 0,
                         progress=progress, turn_done=done,
                         left_deg=max(.1, remaining) if turning == 'left' else left,
                         right_deg=max(.1, remaining) if turning == 'right' else right,
                         preferred=preferred)
        command = nav.navigator.direction
        if state == 'REORIENT':
            if target is None:
                if history is not None:
                    history.depart(trail.x, trail.y, trail.yaw)
                target = yaw + math.radians(left if command == 'left' else -right)
        else:
            target = None
        if previous != state:
            transitions[state] += 1
        previous = state
        trace.append(dict(t=now, pose=[x,y,yaw], state=state, direction=command,
                          ranges=[r if math.isfinite(r) else None for r in sweep.ranges] if sweep else None,
                          reason=nav.observation.reason, clearance=gap, pivot_gap=nav.reserve))
        if gap <= 0:
            state = 'CONTACT'
            break
        if state in END:
            break
        # Only the previous tick's request reaches the simulated wheels.
        linear = .16 if pending == 'forward' else 0.
        spin = {'left': .8, 'right': -.8}.get(pending, 0.)
        pending = command
        h = DT/SUBSTEPS
        before = distance
        for j in range(SUBSTEPS):
            speed = approach(speed, linear, .6*h)
            omega = approach(omega, spin, 4.*h)
            delta = (omega + .02*speed)*h
            x += speed*h*math.cos(yaw+delta/2)
            y += speed*h*math.sin(yaw+delta/2)
            if policy != 'baseline':
                # Estimated wheel travel; unmodelled steering drift is NOT supplied.
                trail.advance(now+(j+1)*h, speed*h, omega*h)
            yaw += delta
            distance += speed*h
            gap = score.update((x,y,yaw))
            if gap <= 0:
                trace.append(dict(t=now+(j+1)*h, pose=[x,y,yaw], state='CONTACT',
                                  direction=None, ranges=None, clearance=gap, reason='contact'))
                state = 'CONTACT'
                break
        if gap <= 0:
            break
        progress = distance-before > .01
    else:
        raise RuntimeError('No terminal state')
    result = dict(policy=policy, room=room.name, seed=seed, noise_m=noise, angle_deg=angle,
                  outcome=state, elapsed=trace[-1]['t'], distance_m=round(distance,3),
                  transitions=dict(transitions), **score.report())
    return dict(room=asdict(room), envelope=asdict(BODY), result=result, trace=trace)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('room', choices=ROOMS)
    p.add_argument('--seconds', type=int, default=300)
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--angle', type=float, default=90)
    p.add_argument('--noise', type=float, default=.005)
    p.add_argument('--output', type=Path)
    p.add_argument('--policy', choices=('baseline','memory','adaptive','wide','predictive','recovery'), default='baseline')
    a = p.parse_args()
    trial = run(ROOMS[a.room], a.seconds, a.seed, a.noise, a.angle, policy=a.policy)
    if a.output:
        a.output.write_text(json.dumps(trial, allow_nan=False))
    print(json.dumps(trial['result']))
