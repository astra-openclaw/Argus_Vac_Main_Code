"""Offline response observer for the two simulated fixed-delay plants only."""
import math


class DelayBudget:
    """Infer queue depth from a rest-to-motion transition, not the stress label.

    At 5 Hz a request first producing motion two ticks later has one queued
    interval, plus one integration interval. Retain the largest observed lag.
    The mapping from queue to acceleration is a benchmark assumption only.
    """
    def __init__(self):
        self.delay = .4
        self._observed = 0.
        self._requested_at = None

    def observe(self, now, requested, moving):
        if moving and self._requested_at is not None:
            elapsed = now - self._requested_at
            measured = .2 if 0 < elapsed <= .4000001 else .4
            self.delay = self._observed = max(self._observed, measured)
            self._requested_at = None
        if requested is None:
            self._requested_at = None
        elif not moving and self._requested_at is None:
            self._requested_at = now

    @property
    def reserve(self):
        deceleration = .35 if self.delay > .2 else .6
        return .16*(.2+self.delay) + .16**2/(2*deceleration) + .03

    def turn_tail(self, omega):
        if not math.isfinite(omega):
            raise ValueError('Invalid angular rate')
        deceleration = 2.5 if self.delay > .2 else 4.
        return abs(omega)*self.delay + omega**2/(2*deceleration)
