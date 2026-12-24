"""One bounded forward trial. No network endpoint or physical motor binding."""
import math
import threading
import time

from ..heading_replay import Replay
from .control import Control, SimMotor


class StraightRun:
    """Single use; turn or retry requires a new trial and explicit start.

    Feed observe() one raw C1 packet per sweep, with the monotonic time
    immediately BEFORE requesting it. Readiness is an independent veto.
    Only a private SimMotor is bound: advisory data never arms real hardware.
    """

    def __init__(self, *, clock=time.monotonic):
        self._clock = clock
        self._ready_until = -math.inf
        self._lock = threading.RLock()
        self._input = threading.Lock()
        self._motor = SimMotor()
        self._control = Control(self._motor, lambda mode: mode == 'auto', clock)
        self._replay = Replay()
        self._done = threading.Event()
        self._worker = None
        self._session = None
        self._seq = 0
        self._phase = 'idle'
        self._reason = 'not_started'
        self._last = -math.inf
        self._last_request = -math.inf
        self._expiry = self._end = math.inf
        self._epoch = self._control.epoch

    def _finish(self, reason):
        if self._done.is_set():
            return
        self._done.set()
        self._phase, self._reason = 'stopped', reason
        try:
            # This instance owns a private simulation, never another session.
            self._control.request('/stop', {}, received=0)
        except Exception:
            self._phase, self._reason = 'fault', 'stop_unconfirmed'
            raise
        finally:
            self._session = None

    def readiness(self, ready, sampled_at):
        """Push a nonblocking snapshot. A late update cannot revive a lease."""
        with self._lock:
            if self._done.is_set():
                return
            if self._phase != 'idle' and not self._check():
                return
            now = self._clock()
            if (ready is not True or type(sampled_at) not in (float, int)
                    or not 0 <= now - sampled_at < .300):
                self._finish('readiness_lost')
                return
            self._ready_until = sampled_at + .300

    def _check(self):
        if self._done.is_set() or self._phase == 'idle':
            return False
        try:
            now = self._clock()
            if now >= self._ready_until:
                self._finish('readiness_lost')
                return False
            if not math.isfinite(now) or now < self._last:
                self._finish('clock_fault')
            elif now >= self._end:
                self._finish('time_limit' if self._session else 'start_timeout')
            elif now >= self._expiry:
                self._finish('scan_timeout')
            else:
                self._last = now
                self._control.check()
                if (self._control.session != self._session or
                        self._control.epoch != self._epoch or self._control.fault):
                    self._finish('ownership_lost')
        except Exception:
            self._finish('guard_fault')
            raise
        return not self._done.is_set()

    def _watch(self):
        while not self._done.wait(.01):
            with self._lock:
                try:
                    self._check()
                except Exception:
                    self._finish('watchdog_fault')
                    return

    def start(self):
        with self._lock:
            if self._phase != 'idle':
                raise RuntimeError('Single use only')
            self._phase, self._reason = 'assessing', 'waiting_for_consensus'
            self._started = self._clock()
            self._end = self._started + 2.
            if self._check():
                self._worker = threading.Thread(target=self._watch, daemon=True)
                try:
                    self._worker.start()
                except Exception:
                    self._worker = None
                    self._finish('watchdog_start_failed')
                    raise

    def observe(self, packet, requested_at):
        if not self._input.acquire(blocking=False):
            self.stop('concurrent_input')
            return
        try:
            self._observe(packet, requested_at)
        finally:
            self._input.release()

    def _observe(self, packet, requested_at):
        with self._lock:
            if not self._check():
                return
            try:
                if (type(requested_at) not in (float, int)
                        or not self._started <= requested_at <= self._last
                        or requested_at <= self._last_request):
                    self._finish('request_clock')
                    return
                self._last_request = requested_at
                elapsed = 1000*(self._last-requested_at)
                if type(packet) is not dict:
                    self._finish('bad_packet')
                    return
                seq = packet.get('sequence')
                if self._replay.last and seq != self._replay.last+1:
                    self._finish('sequence_gap')
                    return
                age = packet.get('age_ms')
                if type(age) is not int or not 0 <= age < 300:
                    self._finish('invalid_age')
                    return
            except Exception:
                self._finish('bad_input')
                raise
        # Do expensive scan processing outside the watchdog lock.
        try:
            result = self._replay.compare(packet, elapsed)
        except Exception:
            self.stop('processing_fault')
            raise
        with self._lock:
            if not self._check():
                return
            try:
                if not result['consensus_count']:
                    self._finish(result.get('conservative', result['reason']))
                    return
                expiry = requested_at + .300 - (age+.5)/1000
                if self._last >= expiry:
                    self._finish('scan_timeout')
                    return
                self._expiry = expiry
                if result['consensus_direction'] != 'straight_only':
                    if self._session:
                        self._finish('consensus_lost')
                    return
                if not self._session:
                    self._end = min(self._end, self._last+.50)
                    reply = self._control.request('/auto/arm', {'epoch':self._epoch})
                    self._session, self._epoch = reply['session'], reply['epoch']
                if not self._check():
                    return
                self._seq += 1
                self._control.request('/auto/drive', dict(session=self._session,
                                      seq=self._seq, l=10, r=10))
                self._phase, self._reason = 'forward', 'straight_only'
                self._check()
            except Exception:
                self._finish('command_fault')
                raise

    def stop(self, reason='operator_stop'):
        with self._lock:
            self._finish(reason)

    def status(self):
        with self._lock:
            self._check()
            return dict(phase=self._phase, reason=self._reason,
                        simulated_wheels=self._motor.wheels, commands=self._seq,
                        drive_enabled=False, simulation=True)

    def close(self):
        self.stop()
        if self._worker is not None:
            self._worker.join(timeout=1)
            if self._worker.is_alive():
                raise RuntimeError('Watchdog still active')
