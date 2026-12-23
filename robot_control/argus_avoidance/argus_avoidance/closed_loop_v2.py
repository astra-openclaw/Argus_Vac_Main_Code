"""Synthetic offline V2 trial. No map or scoring data is supplied to navigation."""
import argparse
from collections import Counter
from dataclasses import asdict
import json
import math
from pathlib import Path

from .clearance_v2 import Envelope
from .delay_v2 import DelayBudget
from .lidar_v2 import LidarNavigator
from .mission_v2 import Supervisor
from .rooms_v2 import ROOMS, Sensor
from .score_v2 import Scorer
from .recent_v2 import Trail
from .coverage_v21 import CoverageTrail
from .loops_v22 import AttemptHistory, LoopTrail, approach_reserve
from .oscillation_v2 import HeadingHistory
from .v3.pilot import Pilot
from .v3.escape import EscapePilot, RegisteredPilot
from .v3.tracking import Tracker

BODY = Envelope(.22, .18, .19, .04, .32)
DT = .2
SUBSTEPS = 5
# Current decision interval + queued request + braking + 3 cm model allowance.
PIVOT_TRAVEL = .16*(2*DT) + .16**2/(2*.6) + .03
END = {'INCOMPLETE', 'TIMEOUT', 'FAULT_STOP', 'CANCELLED', 'COMPLETE'}


class RankingTracker(Tracker):
    """Ablate only the additional V3.1 heading preferences."""
    preference = Pilot.preference


def approach(value, target, limit):
    return value + min(limit, max(-limit, target-value))


def run(room, seconds=300, seed=1, noise=.005, angle=90, dropout=(),
        policy='baseline', stress='nominal', delay_aware=False, *, width_cm=16,
        cancel_at=None, record_minutes=False):
    """Five decisions/s. Stress changes plant and feedback, never controller limits."""
    if stress not in ('nominal', 'slip', 'lag', 'combined'):
        raise ValueError('Unknown stress condition')
    slip = stress in ('slip', 'combined')
    lag = stress in ('lag', 'combined')
    accel, angular_accel = (.35, 2.5) if lag else (.6, 4.)

    if not 0 < angle <= 180 or seconds <= 0:
        raise ValueError('Invalid trial')
    tracking = policy in ('v31', 'v34rank')
    escape = policy == 'v35'
    registered = tracking or policy == 'v34' or escape
    v3 = registered or policy == 'v3'
    loops = policy == 'loops' or v3
    if not v3 and width_cm != 16:
        raise ValueError('Configurable planner width requires v3')
    recovery = policy in ('recovery', 'coverage') or loops
    nav = LidarNavigator(Supervisor(seconds, 1., 18., 4, 1.6), BODY,
                         front_deg=7.5, x=.08, y=0,
                         pivot_travel=PIVOT_TRAVEL if policy == 'predictive' or recovery else None)
    sensor, score = Sensor(room, seed, noise), Scorer(room, BODY)
    x, y, yaw = room.start
    if policy not in ('baseline', 'memory', 'adaptive', 'wide', 'predictive', 'recovery', 'coverage', 'loops', 'v3', 'v31', 'v34', 'v34rank', 'v35'):
        raise ValueError('Unknown policy')
    if delay_aware and not recovery:
        raise ValueError('Delay candidate requires recovery policy')
    budget = DelayBudget() if delay_aware else None
    if loops:
        pilots = {'v3': Pilot, 'v31': Tracker, 'v34': RegisteredPilot,
                  'v34rank': RankingTracker, 'v35': EscapePilot}
        trail = pilots[policy](width_cm) if v3 else LoopTrail()
        history = AttemptHistory()
    else:
        trail = CoverageTrail() if policy == 'coverage' else Trail()
        history = HeadingHistory() if recovery else None
    angles = (angle, 45, 65, 115, 140, 165) if policy in ('adaptive', 'wide', 'predictive') or recovery else (angle,)
    if policy == 'wide':
        angles += (25, 180)
    gap = score.update((x, y, yaw))
    speed = omega = distance = 0.
    pending = [None] * (2 if lag else 1)
    estimated_yaw = yaw
    target = wall_target = None
    trace, transitions = [], Counter()
    minutes = []
    previous = None
    progress = False
    for tick in range(math.ceil((seconds + 3) / DT)):
        now = tick / 5
        sweep = sensor.sweep((x, y, yaw), tick, now)
        if tick in dropout:
            sweep = None
        if record_minutes and tick % 300 == 0:
            minutes.append((tick // 300, score.report()['coverage_pct']))
        if v3:
            trail.observe(now, sweep, nav.pose)
            if not trail.fresh:
                # Withhold stale or poorly registered observations. The normal
                # HOLD and sensor timeout still supervise braking.
                sweep = None
        turning = nav.navigator.direction
        sign = 1 if turning == 'left' else -1
        remaining = angle if target is None else math.degrees(target-estimated_yaw)*sign
        if escape and target is not None and trail.fresh and omega != 0:
            # Correct wheel-slip error once the turn starts. The wall frame is
            # continuous, so the signed remaining sweep never wraps at pi.
            remaining = math.degrees(wall_target-trail.yaw)*sign
        # Subtracting absolute headings can round a half-turn above 180 degrees.
        if target is not None and 180 < remaining <= 180 + 1e-10:
            remaining = 180.
        if budget or loops:
            reserve = max(PIVOT_TRAVEL, budget.reserve) if budget else PIVOT_TRAVEL
            nav.pivot_travel = approach_reserve(reserve, BODY.horizon) if loops else reserve
        # Stop early for queued command and angular deceleration.
        done = target is not None and remaining <= math.degrees(
            budget.turn_tail(omega) if budget else abs(omega)*DT + omega**2/(2*4.0)) + 1.
        # While driving forward there is no turn selection. Only the active
        # direction can continue. ASSESS below restores full candidate angles.
        left = right = 1. if v3 and previous != 'ASSESS' else angle
        preferred = None
        if policy != 'baseline' and previous == 'ASSESS' and speed == omega == 0 and not any(pending):
            preferred, left, right = trail.suggest(now, sweep, nav.pose, BODY, angles, nav.pivot_travel, history)
        pause = tracking and ((previous == 'EXPLORE' and trail.brake(nav.pivot_travel))
                              or (previous == 'ASSESS' and trail.reassess))
        if escape and previous == 'EXPLORE' and sweep is not None:
            pause = trail.approach(sweep.scan(*nav.pose), BODY, nav.pivot_travel, speed)
        state = nav.step(now, sweep, start=tick == 0, stopped=speed == omega == 0 and not any(pending),
                         progress=progress, turn_done=done,
                         cancel=cancel_at is not None and now >= cancel_at,
                         left_deg=max(.1, remaining) if turning == 'left' else left,
                         right_deg=max(.1, remaining) if turning == 'right' else right,
                         preferred=preferred, pause=pause,
                         selected_only=escape and previous == 'ASSESS')
        if registered and state == 'STOPPED' and tick == 0:
            # A rejected initial registration cannot generate another start edge.
            state = 'CANCELLED' if cancel_at is not None and now >= cancel_at else 'FAULT_STOP'
        command = nav.navigator.direction
        if budget:
            budget.observe(now, command, speed != 0 or omega != 0)
        if state == 'REORIENT':
            if target is None:
                relative = math.radians(left if command == 'left' else -right)
                if loops:
                    history.selected(trail.x, trail.y, trail.yaw, relative)
                elif history is not None:
                    history.depart(trail.x, trail.y, trail.yaw)
                if escape:
                    trail.started(now, relative)
                    wall_target = trail.yaw + relative
                target = estimated_yaw + relative
        else:
            target = None
        if previous != state:
            transitions[state] += 1
        previous = state
        trace.append(dict(t=now, pose=[x,y,yaw], state=state, direction=command,
                          heading_estimate=estimated_yaw, queued=list(pending),
                          delay_s=budget.delay if budget else None,
                          ranges=[r if math.isfinite(r) else None for r in sweep.ranges] if sweep else None,
                          reason=nav.observation.reason, clearance=gap, pivot_gap=nav.reserve))
        if v3:
            trace[-1].update(trail.diagnostics())
            trace[-1].update(preferred=preferred, left_deg=left, right_deg=right,
                             pause=bool(pause), registration_fresh=trail.fresh)
        if gap <= 0:
            state = 'CONTACT'
            break
        if state in END:
            break
        pending.append(command)
        applied = pending.pop(0)
        linear = .16 if applied == 'forward' else 0.
        spin = {'left': .8, 'right': -.8}.get(applied, 0.)
        h = DT/SUBSTEPS
        measured = 0.
        for j in range(SUBSTEPS):
            speed = approach(speed, linear, accel*h)
            omega = approach(omega, spin, angular_accel*h)
            # Scripted traction variation depends only on time, never map truth.
            traction = .86 + .06*math.sin(.7*(now+j*h)) if slip else 1.
            travel = speed*h*traction
            delta = (.90*omega + .06*speed)*h if slip else (omega + .02*speed)*h
            observed = speed*h*1.03 if slip else travel
            measured += observed
            turn = omega*h*(1.04 if slip else 1.)
            x += travel*math.cos(yaw+delta/2)
            y += travel*math.sin(yaw+delta/2)
            if policy != 'baseline':
                # Estimated wheel travel; unmodelled steering drift is NOT supplied.
                trail.advance(now+(j+1)*h, observed, turn)
            yaw += delta
            estimated_yaw = estimated_yaw + turn if slip or v3 else yaw
            distance += travel
            gap = score.update((x,y,yaw))
            if gap <= 0:
                trace.append(dict(t=now+(j+1)*h, pose=[x,y,yaw], state='CONTACT',
                                  direction=None, ranges=None, clearance=gap, reason='contact'))
                state = 'CONTACT'
                break
        if gap <= 0:
            break
        progress = measured > .01
    else:
        raise RuntimeError('No terminal state')
    result = dict(delay_aware=delay_aware, stress=stress, policy=policy, room=room.name, seed=seed, noise_m=noise, angle_deg=angle, duration_s=seconds,
                  outcome=state, elapsed=trace[-1]['t'], distance_m=round(distance,3),
                  transitions=dict(transitions), **score.report())
    if v3:
        result['planner_width_cm'] = width_cm
    if record_minutes:
        result['minutes'] = minutes
    return dict(room=asdict(room), envelope=asdict(BODY), result=result, trace=trace)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('room', choices=ROOMS)
    p.add_argument('--seconds', type=int, default=300)
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--angle', type=float, default=90)
    p.add_argument('--noise', type=float, default=.005)
    p.add_argument('--output', type=Path)
    p.add_argument('--policy', choices=('baseline','memory','adaptive','wide','predictive','recovery','coverage','loops','v3','v31','v34','v34rank','v35'), default='baseline')
    p.add_argument('--delay-aware', action='store_true')
    p.add_argument('--width-cm', type=int, default=16)
    a = p.parse_args()
    trial = run(ROOMS[a.room], a.seconds, a.seed, a.noise, a.angle, policy=a.policy, delay_aware=a.delay_aware, width_cm=a.width_cm)
    if a.output:
        a.output.write_text(json.dumps(trial, allow_nan=False))
    print(json.dumps(trial['result']))
