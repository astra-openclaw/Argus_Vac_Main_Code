"""Offline C1 sweep -> clearance evidence -> V2 state. No device I/O."""
from dataclasses import dataclass
import math

from .c1 import Sweep
from .clearance_v2 import Envelope, clearance
from .navigation_v2 import Navigator
from .pivot_v2 import pivot_gap


def _number(x):
    return type(x) in (float, int) and -math.inf < x < math.inf


@dataclass(frozen=True)
class Observation:
    reason: str
    routes: tuple = ()
    bounds: tuple = ()  # signed metres in forward, left, right order


class LidarNavigator:
    """One instance per monotonic capture. Tick even when the scan is absent.

    Supply a measured envelope, including stopping travel in horizon, and
    calibrated C1 pose. These are offline hypotheses, never wheel permission.
    """
    def __init__(self, supervisor, envelope, *, front_deg, x, y, max_age=.30, pivot_travel=None):
        if not isinstance(envelope, Envelope) or not all(
                _number(v) for v in (front_deg, x, y, max_age)):
            raise ValueError('Invalid C1 profile')
        if not (-180 <= front_deg <= 180 and 0 < max_age <= .30 and
                -envelope.rear < x < envelope.front and abs(y) < envelope.half_width):
            raise ValueError('Invalid sensor pose or age limit')
        if pivot_travel is not None and not (
                _number(pivot_travel) and 0 < pivot_travel <= envelope.horizon):
            raise ValueError('Invalid pivot travel')
        self.pivot_travel = pivot_travel
        self.reserve = None
        self.navigator = Navigator(supervisor)
        self.envelope = envelope
        self.pose = front_deg, x, y
        self.max_age = max_age
        self._sequence = -1
        self._finished = -math.inf
        self.observation = Observation('missing')

    def _read(self, now, sweep, left_deg, right_deg):
        self.reserve = None
        if not isinstance(sweep, Sweep):
            return Observation('missing')
        if type(sweep.sequence) is not int or sweep.sequence <= self._sequence:
            return Observation('sequence')
        self._sequence = sweep.sequence
        if not (all(_number(t) for t in (now, sweep.started, sweep.finished))
                and self._finished <= sweep.started < sweep.finished <= now
                and now - sweep.started <= self.max_age):
            return Observation('timing')
        self._finished = sweep.finished
        if not (type(sweep.nodes) is int and sweep.nodes >= 100 and
                type(sweep.ranges) is tuple and len(sweep.ranges) == 72 and
                all(_number(r) and .05 <= r <= 12 for r in sweep.ranges)):
            return Observation('incomplete')
        try:
            scan = sweep.scan(*self.pose)
            scores = clearance(scan, self.envelope,
                               left_deg=left_deg, right_deg=right_deg)
            if self.pivot_travel is not None:
                self.reserve = pivot_gap(scan, self.envelope, self.pivot_travel)
                scores['forward'] = min(scores['forward'], self.reserve)
        except ValueError:
            return Observation('geometry')
        names = ('forward', 'left', 'right')
        bounds = tuple(scores.get(key) for key in names)
        if not all(_number(value) for value in bounds):
            return Observation('geometry')
        # Prefer forward motion, then the wider verified exit.
        order = ('forward', *sorted(names[1:], key=scores.get, reverse=True))
        routes = tuple(key for key in order if scores[key] > 0)
        return Observation('available' if routes else 'blocked', routes, bounds)

    def step(self, now, sweep=None, *, start=False, stopped=False, reset=False,
             cancel=False, fault=False, progress=False, complete=False, turn_done=False,
             left_deg=90., right_deg=90., preferred=None, pause=False, selected_only=False):
        """Angles are candidate remaining rotations relative to this sweep.

        Supply updated angles during a turn; this layer does not estimate yaw.
        The example quarter turns are not a requirement to execute a corner.
        """
        self.observation = obs = self._read(now, sweep, left_deg, right_deg)
        if type(preferred) is str and preferred in obs.routes:
            order = (preferred,) + tuple(r for r in obs.routes if r != preferred)
            self.observation = obs = Observation(obs.reason, order, obs.bounds)
        if selected_only:
            # A rejected proposal must not become a default turn or forward step.
            obs = Observation(obs.reason, (preferred,) if preferred in obs.routes else (), obs.bounds)
            self.observation = obs
        return self.navigator.step(
            now, scan_id=self._sequence if obs.bounds else None, routes=obs.routes,
            start=start, stopped=stopped, reset=reset, cancel=cancel, fault=fault,
            progress=progress, complete=complete, turn_done=turn_done, pause=pause)
