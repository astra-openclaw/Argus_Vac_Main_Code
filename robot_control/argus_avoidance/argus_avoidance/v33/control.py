"""One motion authority. All public operations serialize with watchdog expiry."""
import secrets
import threading
import time


class SimMotor:
    def __init__(self):
        self.stop()

    def arm(self):
        self.armed = True

    def drive(self, left, right):
        if not self.armed:
            raise RuntimeError("Not armed")
        self.wheels = (left, right)

    def stop(self):
        self.armed = False
        self.wheels = (0, 0)

    close = stop


class Control:
    def __init__(self, motor, allowed, clock=time.monotonic):
        self.motor, self.allowed, self.clock = motor, allowed, clock
        self.lock = threading.RLock()
        self.epoch = secrets.randbits(32)
        self.mode, self.session, self.seq = "stopped", None, 0
        self.left = self.right = 0
        self.reason = "Ready for checks"
        self.fault = None
        self.deadline = self.heartbeat = 0.
        self.phone = False

    def _stop(self, reason):
        self.epoch = (self.epoch + 1) & 0xffffffff
        self.mode, self.session, self.reason = "stopped", None, reason
        self.left = self.right = 0
        try:
            self.motor.stop()
        except Exception:
            self.fault = "Stop unconfirmed. Check Mega connection."
            raise

    def check(self):
        with self.lock:
            if self.session is None:
                return
            now = self.clock()
            if now >= self.deadline or (self.phone and now >= self.heartbeat):
                self._stop("Lease expired")
            elif not self.allowed(self.mode):
                self._stop("Readiness lost")

    def state(self):
        with self.lock:
            self.check()
            return dict(mode=self.mode, epoch=self.epoch, reason=self.fault or self.reason,
                        left=self.left, right=self.right, lease_ms=350, max_auto_percent=35,
                        available=[] if self.fault else [
                            m for m in ("manual", "assist", "auto", "follow", "roam")
                            if self.allowed(m)])

    def request(self, path, data, received=None):
        if received is None:
            received = self.clock()
        with self.lock:
            if path == "/stop":
                self._stop("Operator Stop")
                return self.state()
            self.check()
            now = self.clock()
            if path == "/auto/stop" and self.mode == "auto" and self.session == data.get("session"):
                self._stop("Automatic run ended")
                return self.state()
            if self.fault or not 0 <= now - received < .10:
                raise PermissionError("Expired or disabled")
            starts = {"/manual/arm": "manual", "/assist/arm": "assist", "/auto/arm": "auto",
                      "/follow/start": "follow", "/roam/start": "roam"}
            if path in starts:
                mode = starts[path]
                if data.get("epoch") != self.epoch or not self.allowed(mode):
                    raise PermissionError("Readiness or session changed")
                if self.session:
                    if mode not in ("manual", "assist"):
                        raise PermissionError("Already controlled")
                    self._stop("Manual takeover")
                try:
                    self.motor.arm()
                except Exception:
                    self.fault = "Arm unconfirmed"
                    self._stop(self.fault)
                    raise
                self.mode, self.seq = mode, 0
                self.epoch = (self.epoch + 1) & 0xffffffff
                self.session = secrets.token_hex(8)
                self.phone = mode in ("follow", "roam")
                self.deadline, self.heartbeat = now + .35, now + 1.
                self.reason = "Armed"
                status = self.state()
                if not self.session:
                    raise PermissionError("Readiness lost during arm")
                return dict(status, session=self.session)
            if not self.session or self.session != data.get("session"):
                raise PermissionError("No current session")
            if path == "/follow/heartbeat" and self.phone:
                self.heartbeat = now + 1.
                return self.state()
            if path != ("/drive" if self.mode in ("manual", "assist") else "/auto/drive"):
                raise PermissionError("Wrong owner")
            seq, left, right = (data.get(k) for k in ("seq", "l", "r"))
            low = 0 if self.mode == "assist" else -35
            if (type(seq) is not int or seq != self.seq + 1 or
                    any(type(x) is not int or not low <= x <= 35 for x in (left, right))):
                self._stop("Invalid drive input")
                raise ValueError("Invalid drive input")
            try:
                self.motor.drive(left, right)
            except Exception:
                self.fault = "Drive acknowledgement failed"
                self._stop(self.fault)
                raise
            self.left, self.right, self.seq = left, right, seq
            self.deadline = now + .35
            self.reason = "Driving" if left or right else "Holding"
            return self.state()
