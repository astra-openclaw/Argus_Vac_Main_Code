"""Reproducible virtual-time brake tests. No connection to robot hardware."""
from collections import deque
from dataclasses import replace
from ..closed_loop_v2 import approach
from .protected_straight import Feedback, ProtectedStraight, BrakeEnvelope


def scene(seq, blocked=False):
    return dict(sequence=seq, age_ms=100, front=7.5,
                points=[(a, .24 if blocked and a==7 else 3., 1) for a in range(360)])


def trial(delay_ticks, decel, *, obstacle=False, speed=.16, event=None, trace=None, predicted_lag=0., predicted_braking=.60):
    # Reuse the V2 velocity ramp. Test speed is hypothetical, not a
    # conversion of 10% duty into measured speed.
    dt = .02
    queue = deque([False]*delay_ticks)
    applied = False
    ack_id = 0
    path = velocity = 0.
    base = Feedback(0.,0.,0.,0.,0.,0,True,True,True,True,True)
    # Lag and braking are injected plant changes, not visible to the controller.
    run = ProtectedStraight(BrakeEnvelope(.16,predicted_lag,predicted_braking,dt))
    try:
        run.start(0.,base)
        for i in range(1,101):
            now = i*dt
            velocity = approach(velocity, speed if applied else 0., decel*dt)
            path += velocity*dt
            f = replace(base,stamp=now,path=path,left_speed=velocity,right_speed=velocity,
                        pending=sum(queue),stop_ack=not applied,ack_id=ack_id)
            if event:
                f = event(i,f)
            p = scene(i//5,obstacle and i>=30) if i%5==0 else None
            demand = run.tick(now,f,packet=p,requested_at=now-.005)
            if trace is not None:
                trace.append(dict(t=now, v=velocity, x=path, phase=run.phase,
                                  reason=run.reason, command=demand[0],
                                  stop_path=run.stop_path, pending=sum(queue)))
            queue.append(demand == (10,10))
            previous = applied
            applied = queue.popleft()
            if previous and not applied or (run.stop_at is not None and not run.commanded):
                ack_id = 1
            # Continue observing the plant after the fault. Do not erase
            # delayed commands or reset speed when the controller stops.
            if run.phase == 'fault':
                assert demand == (0,0)
        run.close()
        return run.phase, run.reason, (round(1000*(path-run.stop_path),2) if run.stop_path is not None else None), run.proven_at
    finally:
        run.close()


if __name__ == '__main__':
    for lag in (0,10,20):
        for decel in (.60,.35):
            print('lag_ms',lag*20,'decel',decel,trial(lag,decel))
