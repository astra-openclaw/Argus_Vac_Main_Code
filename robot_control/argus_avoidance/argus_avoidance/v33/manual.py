"""Physical manual driving, independent of the navigation and simulation servers."""
import argparse
import json
import math
import os
import select
from pathlib import Path
import secrets
import ssl
import subprocess
import threading
import time

from .mega import Mega, MegaError
from .sensors import Sensors, C1Reader
from .server import Handler, Server, WEB, watchdog


class RawSensors(Sensors):
    def start(self):
        front = self.profile["front_deg"]
        if type(front) not in (int, float) or not math.isfinite(front):
            raise ValueError("Missing C1 front angle")
        self.reader = C1Reader(self.profile["lidar"], keep_returns=True)
        self.reader.first_sweep_timeout = 3.0
        self.reader.port.exclusive = True
        self.reader.start()
        threading.Thread(target=self.camera_loop, daemon=True).start()


class MotionCancelled(MegaError):
    """A Stop arrived before a motion frame was sent."""


class ManualMega(Mega):
    """Do not send a new motion frame when a Stop is already queued."""
    cancelled = staticmethod(lambda: False)

    def link_current(self):
        """No serial traffic. A recycled tty name is not the original device."""
        try:
            fd = self.port.fileno()
            held = os.fstat(fd)
            current = os.stat(self.port.port)
            poller = select.poll()
            poller.register(fd, 0)  # Always reports HUP, ERR and NVAL.
            return (held.st_nlink > 0 and os.path.samestat(held, current)
                    and held.st_rdev == current.st_rdev and not poller.poll(0))
        except (OSError, ValueError, TypeError, AttributeError):
            return False

    def _request(self, command, *args, **kwargs):
        if command in ("A", "D") and not self.link_current():
            raise MegaError("Mega USB device changed")
        if command in ("A", "D") and self.cancelled():
            raise MotionCancelled("Stop pending")
        return super()._request(command, *args, **kwargs)


def launch_development():
    try:
        subprocess.run(["sudo", "-n", "/usr/local/sbin/argus-network", "development"],
                       stdin=subprocess.DEVNULL, check=True, timeout=2)
    except subprocess.CalledProcessError as error:
        raise OSError("Network switch rejected") from error
    except subprocess.TimeoutExpired as error:
        raise TimeoutError("Switch unknown, restart controller") from error


class ManualControl:
    def __init__(self, motor, allow_development=False, launch=launch_development,
                 clock=time.monotonic):
        self.motor, self.clock, self.launch = motor, clock, launch
        self.allow_development = allow_development
        self.lock = threading.RLock()
        self.stop_gate = threading.Lock()
        self.stop_pending = 0
        self.last_stop = float("-inf")
        self.epoch = secrets.randbits(32)
        self.session = None
        self.seq = self.left = self.right = 0
        self.deadline = 0.
        self.fault = None
        self.locked = False
        self.reason = "Ready for manual control"
        self.motor.cancelled = self._cancelled
        self.link_lost = False

    def _cancelled(self):
        with self.stop_gate:
            return bool(self.stop_pending)

    def _stop(self, reason):
        self.epoch = (self.epoch + 1) & 0xffffffff
        self.session = None
        self.left = self.right = 0
        self.reason = reason
        try:
            self.motor.stop()
            if self.motor.confirmed_stop is None:
                raise OSError("Stop not confirmed")
        except Exception:
            if not self.link_lost:
                self.fault = "Stop unconfirmed. Check Mega connection."
            raise

    def _expired(self):
        return self.session is not None and self.clock() >= self.deadline

    def check(self):
        with self.lock:
            if (not self.link_lost and isinstance(self.motor, ManualMega)
                    and not self.motor.link_current()):
                # Never follow the new port or resume an existing session.
                self.link_lost = True
                self.fault = "Mega USB lost. Isolate drive power and restart controller."
                if self.session is not None:
                    try:
                        self._stop(self.fault)  # Original descriptor only.
                    except Exception:
                        self.fault = "Mega USB lost. Stop unconfirmed. Isolate drive power and restart controller."
                else:
                    self.epoch = (self.epoch + 1) & 0xffffffff
                self.motor.confirmed_stop = None
            if self._expired():
                self._stop("Lease expired")

    def _state(self):
        stopped = (not self.link_lost and self.session is None and self.motor.confirmed_stop is not None
                   and not self._cancelled())
        available = not (self.fault or self.locked or self._cancelled())
        mode = "disconnected" if self.link_lost else ("manual" if self.session else "stopped")
        return dict(mode=mode, epoch=self.epoch, usb_lost=self.link_lost,
                    reason=self.fault or self.reason, left=self.left, right=self.right,
                    lease_ms=350, max_manual_percent=100, max_auto_percent=0,
                    available=["manual"] if available else [], simulation=False,
                    drive_enabled=bool(available), follow_pending=False,
                    stop_confirmed=bool(stopped), development_enabled=bool(
                        self.allow_development and not self.fault and not self.locked),
                    guard="unavailable", guard_latched=True,
                    navigation={"state": "MANUAL", "reason": "Obstacle guard unavailable"})

    def state(self):
        with self.lock:
            self.check()
            return self._state()

    def _operator_stop(self):
        # Announce Stop before waiting for the bounded outstanding serial operation.
        with self.stop_gate:
            self.stop_pending += 1
            self.last_stop = self.clock()
        try:
            with self.lock:
                self._stop("Operator Stop")
        finally:
            with self.stop_gate:
                self.stop_pending -= 1
        return self.state()

    def _verify_stopped(self):
        if self.motor.confirmed_stop is None:
            raise OSError("Stop not confirmed")
        if self.motor.stopped_identity() != self.motor.confirmed_stop:
            raise OSError("Mega identity changed")

    def _fail(self, reason):
        self.fault = reason
        self._stop(reason)

    def request(self, path, data, received=None):
        if path == "/stop":
            return self._operator_stop()
        if received is None:
            received = self.clock()
        with self.lock:
            self.check()
            now = self.clock()
            if (self.fault or self.locked or self._cancelled()
                    or not 0 <= now - received < .10 or received <= self.last_stop):
                raise PermissionError("Expired or disabled")
            if path == "/network/development":
                if not self.allow_development or self.session is not None:
                    raise PermissionError("Stop first")
                try:
                    self._verify_stopped()
                except Exception:
                    self._fail("Mega identity unconfirmed")
                    raise
                if self._cancelled():
                    raise PermissionError("Stop pending")
                # Revoke authority before handing the interface to systemd.
                self.locked = True
                self.epoch = (self.epoch + 1) & 0xffffffff
                self.reason = "Switching to development network"
                try:
                    self.launch()
                except TimeoutError:
                    self.fault = "Network switch uncertain. Restart controller."
                    raise
                except OSError:
                    self.locked = False
                    self.reason = "Development switch rejected. Stopped."
                    raise
                return self._state()
            if path == "/manual/arm":
                if (type(data.get("epoch")) is not int or data["epoch"] != self.epoch
                        or self.session is not None):
                    raise PermissionError("Session changed")
                try:
                    self._verify_stopped()
                    if self._cancelled():
                        raise PermissionError("Stop pending")
                    boot = self.motor.confirmed_stop[0]
                    if self.motor.arm()[0] != boot:
                        raise OSError("Mega boot changed")
                except MotionCancelled:
                    self._stop("Arm interrupted")
                    raise PermissionError("Arm interrupted")
                except PermissionError:
                    raise
                except Exception:
                    self._fail("Arm unconfirmed")
                    raise
                if self._cancelled() or self.clock() >= now + .35:
                    self._stop("Arm interrupted")
                    raise PermissionError("Arm interrupted")
                self.epoch = (self.epoch + 1) & 0xffffffff
                self.session = secrets.token_hex(8)
                self.seq = 0
                self.deadline = now + .35
                self.reason = "Armed"
                return dict(self._state(), session=self.session)
            if path != "/drive" or not self.session or data.get("session") != self.session:
                raise PermissionError("No current manual session")
            seq, left, right = (data.get(k) for k in ("seq", "l", "r"))
            if (type(seq) is not int or seq != self.seq + 1
                    or any(type(v) is not int or not -100 <= v <= 100 for v in (left, right))):
                self._stop("Invalid drive input")
                raise ValueError("Invalid drive input")
            try:
                self.motor.drive(left, right)
            except MotionCancelled:
                self._stop("Drive interrupted")
                raise PermissionError("Drive interrupted")
            except Exception:
                self._fail("Drive acknowledgement failed")
                raise
            if self._cancelled() or self._expired():
                self._stop("Drive interrupted")
                raise PermissionError("Drive interrupted")
            self.left, self.right, self.seq = left, right, seq
            self.deadline = now + .35
            self.reason = "Driving" if left or right else "Holding"
            return self._state()


DIRECT_CLIENTS = {"10.42.0.1"} | {f"10.42.0.{i}" for i in range(20, 91)}


class ManualHandler(Handler):
    # Reuse TLS for successive frame and telemetry GETs. Finish each command
    # connection separately, including requests rejected before reading a body.
    protocol_version = "HTTP/1.1"
    # Flush headers and JPEG together, without waiting for a delayed TCP ACK.
    wbufsize = 65536
    disable_nagle_algorithm = True

    def end_headers(self):
        if (self.command != "GET" or self.close_connection
                or "Transfer-Encoding" in self.headers or "Content-Length" in self.headers):
            self.send_header("Connection", "close")
        super().end_headers()

    # The WPA-protected hotspot is the trust boundary. Header checks prevent
    # cross-origin browser requests, not native clients on the same network.
    def authorized(self):
        host = "10.42.0.1:8833"
        addr = self.client_address[0]
        origin = self.headers.get("Origin")
        return (addr in DIRECT_CLIENTS and self.headers.get("Host") == host
                and self.headers.get("X-Argus-Direct") == "1"
                and (origin == "https://" + host or
                     (self.command == "GET" and origin is None)))

    def do_GET(self):
        if self.path == "/":
            page = (WEB / "index.html").read_bytes()
            return self.reply(200, page.replace(b'<html lang="en">', b'<html lang="en" data-direct="1">'), "text/html")
        if self.path == "/state":
            if not self.authorized():
                return self.reply(401, {"error": "Connect to Argus-Direct"})
            try:
                return self.reply(200, self.server.control.state())
            except (RuntimeError, OSError, ValueError):
                return self.reply(503, {"error": "Source unavailable"})
        return super().do_GET()

    def do_POST(self):
        if self.path in ("/manual/arm", "/drive", "/stop"):
            return super().do_POST()
        received = time.monotonic()
        if not self.authorized():
            return self.reply(401, {"error": "Not authorized"})
        if self.path != "/network/development":
            return self.reply(404, {"error": "Unknown control"})
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 1024 or json.loads(self.rfile.read(length)) != {}:
                raise ValueError()
            result = self.server.control.request(self.path, {}, received)
        except PermissionError:
            return self.reply(409, {"error": "Stop first or development disabled"})
        except (ValueError, TypeError):
            return self.reply(400, {"error": "Invalid command"})
        except (RuntimeError, OSError):
            return self.reply(503, {"error": "Development switch unconfirmed"})
        return self.reply(200, result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path)
    parser.add_argument("--cert", required=True)
    parser.add_argument("--key", required=True)
    parser.add_argument("--token-file", help=argparse.SUPPRESS)  # Older systemd units
    parser.add_argument("--mega", required=True)
    parser.add_argument("--allow-development", action="store_true")
    args = parser.parse_args()
    done = threading.Event()
    server = motor = sensors = None
    control = None
    try:
        server = Server(("10.42.0.1", 8833), ManualHandler)
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(args.cert, args.key)
        server.socket = ctx.wrap_socket(server.socket, server_side=True,
                                        do_handshake_on_connect=False)
        server.local = False
        motor = ManualMega(args.mega)
        time.sleep(3)  # Allow the Mega to reset on USB open.
        motor.stop()
        if motor.stopped_identity() != motor.confirmed_stop:
            raise OSError("Mega identity changed")
        control = ManualControl(motor, args.allow_development)
        sensors = RawSensors(json.loads(args.profile.read_text()))
        sensors.start()
        server.control, server.sensors = control, sensors
        threading.Thread(target=watchdog, args=(control, done), daemon=True).start()
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        done.set()
        if server:
            server.server_close()
        try:
            if control:
                with control.lock:
                    control.locked = True
                    motor.close()
            elif motor:
                motor.close()
        finally:
            if sensors:
                sensors.close()


if __name__ == "__main__":
    main()
