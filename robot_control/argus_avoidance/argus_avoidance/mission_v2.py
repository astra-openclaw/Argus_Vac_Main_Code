"""Offline mission arbitration only. ACTIVE never grants motion permission."""

import math


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


class Supervisor:
    """Tick with one monotonic clock, even when no scans arrive.

    blocked requests a stationary pause even on a fresh scan.
    progress means verified translation, retry is one retry event, and
    complete is an already validated predicate. HOLD releases to ACTIVE
    for stationary reassessment only. Reset and start are separate ticks.
    """

    _priority = ('CANCELLED', 'TIMEOUT', 'COMPLETE', 'INCOMPLETE')

    def __init__(self, duration, sensor_timeout, progress_timeout, retry_limit,
                 stop_timeout):
        for value in (duration, sensor_timeout, progress_timeout, stop_timeout):
            if not _finite(value) or value <= 0:
                raise ValueError('Mission intervals must be positive finite seconds')
        if type(retry_limit) is not int or retry_limit <= 0:
            raise ValueError('retry_limit must be a positive integer')
        self._duration = duration
        self._sensor_timeout = sensor_timeout
        self._progress_timeout = progress_timeout
        self._retry_limit = retry_limit
        self._stop_timeout = stop_timeout
        self._last_tick = None
        self._reset()

    def _reset(self):
        self.state = 'STOPPED'
        self._sensor_due = self._stop_due = None
        self._retries = 0
        self.first_cause = None
        self.conditions = set()
        self.stopped_at = None

    def _fault(self):
        self.first_cause = self.first_cause or 'FAULT_STOP'
        self.conditions.add('FAULT_STOP')
        self.state = 'FAULT_STOP'
        return self.state

    def step(self, now, *, start=False, reset=False, stopped=False, fault=False,
             cancel=False, fresh=True, blocked=False, progress=False, retry=False, complete=False):
        """Return mission state. Expired deadlines beat same-tick recovery."""
        if not _finite(now) or (self._last_tick is not None and now < self._last_tick):
            return self._fault()
        self._last_tick = now

        if self.state == 'FAULT_STOP' or self.state in self._priority:
            if fault:
                return self._fault()
            if reset and stopped and (fresh or self.state != 'FAULT_STOP'):
                self._reset()
            elif stopped and self.stopped_at is None:
                self.stopped_at = now
            return self.state

        if self.state == 'STOPPED':
            if fault:
                return self._fault()
            if start and fresh and not blocked and stopped and not (cancel or reset):
                self._end = now + self._duration
                self._progress_due = now + self._progress_timeout
                self.state = 'ACTIVE'
            return self.state

        if self._sensor_due is not None and now >= self._sensor_due:
            fault = True
        if self._stop_due is not None and now >= self._stop_due:
            fault = True
        if fresh:
            self._sensor_due = None
        elif self._sensor_due is None:
            self._sensor_due = now + self._sensor_timeout

        exhausted = now >= self._progress_due
        if not exhausted and self.state != 'STOPPING':
            if progress:
                self._progress_due = now + self._progress_timeout
                self._retries = 0
            elif retry:
                self._retries += 1

        # Retain pending causes; a higher priority event can supersede one
        # during braking but cannot extend the original stop deadline.
        if cancel:
            self.conditions.add('CANCELLED')
        if now >= self._end:
            self.conditions.add('TIMEOUT')
        if complete:
            self.conditions.add('COMPLETE')
        if exhausted or self._retries >= self._retry_limit:
            self.conditions.add('INCOMPLETE')
        if fault:
            if stopped:
                self.stopped_at = now
            return self._fault()

        if self.conditions:
            outcome = next(c for c in self._priority if c in self.conditions)
            self.first_cause = self.first_cause or outcome
            self.state = outcome if stopped else 'STOPPING'
            if stopped:
                self.stopped_at = now
        elif blocked or not fresh or (self.state == 'HOLD' and not stopped):
            self.state = 'HOLD'
        else:
            self.state = 'ACTIVE'

        if stopped:
            self._stop_due = None
        elif self.state in ('HOLD', 'STOPPING') and self._stop_due is None:
            self._stop_due = now + self._stop_timeout
        return self.state
