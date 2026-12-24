"""Motor-off engineering model. No serial, network, or powered output binding.

A simulator supplies independent observations, not requested wheel targets.
Numbers below are test hypotheses, NOT certified limits for the physical robot.
All times are monotonic seconds, distances metres, velocities metres/second.
"""
from dataclasses import dataclass
import math

from .straight_run import StraightRun


@dataclass(frozen=True)
class Feedback:
    stamp: float
    left_speed: float
    right_speed: float
    path: float  # cumulative absolute chassis travel from independent tracking
    yaw: float   # radians relative to initial heading
    pending: int  # outstanding nonzero commands
    stop_ack: bool
    guard_ok: bool
    link_ok: bool
    cutoff_ok: bool
    supervised: bool
    ack_id: int = 0


@dataclass(frozen=True)
class BrakeEnvelope:
    """Simulation assumptions only, including sampling and fault-response delay."""
    speed: float
    lag: float
    braking: float
    sample_period: float

    def distance(self):
        if (not all(type(v) in (float,int) and 0 <= v < math.inf
                    for v in (self.speed,self.lag,self.braking,self.sample_period))
                or not 0 < self.speed <= .20 or not self.braking
                or not 0 < self.sample_period <= .06):
            return math.inf
        return self.speed*(self.lag+2*self.sample_period)+self.speed**2/(2*self.braking)


class ProtectedStraight:
    """One-shot virtual-time supervisor. tick() must run even without scans."""
    def __init__(self, envelope=None):
        self.envelope = envelope
        self._time = 0.
        self._trial = StraightRun(clock=lambda: self._time)
        self.phase = 'idle'
        self.reason = None
        self.last = None
        self.stop_at = self.stop_path = None
        self.quiet = None
        self.peak_tail = 0.
        self.moving_since = None
        self.moved = False
        self.integral = 0.
        self.stop_id = None
        self.commanded = False
        self.proven_at = None

    def _fault(self, reason):
        if self.phase != 'fault':
            self.reason = reason
        self.phase = 'fault'
        self.proven_at = None
        try:
            self._trial.stop(reason)
        except Exception:
            self.reason = 'stop_unconfirmed'
        return (0, 0)

    def _valid(self, now, f):
        if not isinstance(f, Feedback):
            return False
        values = (now, f.stamp, f.path, f.yaw, f.left_speed, f.right_speed)
        return (all(type(v) in (float, int) and -math.inf < v < math.inf for v in values)
                and 0 <= f.stamp <= now and now-f.stamp <= .050
                and type(f.ack_id) is int and f.ack_id >= 0
                and type(f.pending) is int and f.pending >= 0
                and type(f.stop_ack) is bool and f.path >= 0
                and all(x is True for x in
                        (f.guard_ok, f.link_ok, f.cutoff_ok, f.supervised))
                and (self.last is None or (self.last.stamp < f.stamp
                     and f.stamp-self.last.stamp <= .060 and now > self._time
                     and now-self._time <= .060 and f.path >= self.last.path)))

    @staticmethod
    def _quiet(f):
        return max(abs(f.left_speed),abs(f.right_speed)) <= .002

    def start(self, now, f):
        if self.phase != 'idle':
            return self._fault('repeated_start')
        if not self._valid(now,f) or not self._quiet(f) or f.pending or not f.stop_ack:
            return self._fault('unsafe_start')
        if type(self.envelope) is not BrakeEnvelope or self.envelope.distance() >= .040:
            return self._fault('braking_budget')
        self._time, self.last, self.origin = now, f, f.path
        self._trial.readiness(True, f.stamp)
        self._trial.start()
        self.phase = 'assessing'
        return (0,0)

    def tick(self, now, f, *, packet=None, requested_at=None, cancel=False):
        if self.phase in ('idle','fault'):
            return (0,0)
        if cancel is not False:
            return self._fault('cancelled')
        if not self._valid(now,f):
            return self._fault('invalid_feedback_or_interlock')
        if now-self._time > self.envelope.sample_period + 1e-9:
            return self._fault('feedback_gap')
        if (max(abs(f.left_speed),abs(f.right_speed)) > self.envelope.speed
                or min(f.left_speed,f.right_speed) < -.002
                or abs(f.left_speed-f.right_speed) > .025
                or abs(f.yaw) > math.radians(2) or f.path-self.origin > .15):
            return self._fault('motion_limit')
        prior = self.last
        self._time, self.last = now, f
        dt = f.stamp-prior.stamp
        self.integral += dt*(prior.left_speed+prior.right_speed+f.left_speed+f.right_speed)/4
        if abs(f.path-self.origin-self.integral) > .004:
            return self._fault('odometry_disagreement')
        if self.phase == 'assessing' and (
                not self._quiet(f) or f.pending or not f.stop_ack or f.path-self.origin > .001):
            return self._fault('unexpected_motion')
        if self.phase in ('assessing','forward'):
            try:
                self._trial.readiness(True,f.stamp)
                if packet is not None:
                    self._trial.observe(packet,requested_at)
                state = self._trial.status()
            except Exception:
                return self._fault('controller_fault')
            if self.commanded and min(f.left_speed,f.right_speed) >= .04:
                if self.moving_since is None:
                    self.moving_since = f.stamp
                if f.stamp-self.moving_since >= .10:
                    self.moved = True
            else:
                self.moving_since = None
            if state['phase'] == 'forward':
                if state['simulated_wheels'] != (10,10):
                    return self._fault('bad_target')
                self.phase, self.commanded = 'forward', True
                return (10,10)
            if state['phase'] == 'assessing':
                return (0,0)
            if state['phase'] != 'stopped' or state['simulated_wheels'] != (0,0):
                return self._fault('stop_unconfirmed')
            self.phase, self.reason = 'braking', state['reason']
            # Start at previous sample to include motion during the detection gap.
            self.stop_at, self.stop_path = prior.stamp, prior.path
            self.command_zero = now
            self.stop_id = f.ack_id+1
            return (0,0)
        self.peak_tail = f.path-self.stop_path
        if self.peak_tail > .040:
            return self._fault('excess_stop_distance')
        if self.phase == 'braking' and now-self.stop_at > .80:
            return self._fault('stop_timeout')
        if (self._quiet(f) and f.pending == 0 and f.stop_ack
                and f.ack_id == self.stop_id and f.stamp > self.command_zero):
            if self.quiet is None:
                self.quiet = (f.stamp,f.path,f.yaw)
            if f.path-self.quiet[1] > .0003 or abs(f.yaw-self.quiet[2]) > math.radians(.1):
                return self._fault('creep')
            if self.phase == 'braking' and f.stamp-self.quiet[0] >= .15:
                self.phase = 'settled' if self.moved and f.path-self.origin > .001 else 'inconclusive'
                if self.phase == 'settled':
                    self.proven_at = f.stamp
        elif self.phase != 'braking':
            return self._fault('motion_after_stop')
        else:
            self.quiet = None
        return (0,0)

    def close(self):
        self._trial.close()
        if self.phase not in ('fault','settled','inconclusive'):
            self._fault('closed_without_stop_evidence')
