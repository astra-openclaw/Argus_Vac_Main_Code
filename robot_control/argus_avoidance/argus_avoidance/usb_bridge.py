"""Keep one serial owner for local automatic requests and optional phone frames."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import subprocess
import signal
import sys
import threading
import time
import urllib.parse

from .follow import ControlError
from .line_preview import SnapshotReader
from .serial_control import SerialAutoClient
from .manual_guard import GuardPublisher
from .lidar_hub import LidarHub, ESP_PORT, map_frame
from .roam import (CLOSE_WALL_MAX_PERCENT, CLOSE_WALL_MAX_SECONDS, fast_window,
                   WALL_FOLLOW_MAX_PERCENT, WALL_FOLLOW_SLOW_PERCENT)


# A drive request may wait this long for the shared serial port. One health
# poll round trip measured up to 75 ms, so the old 80 ms left almost no room.
# 150 ms queue + ~50 ms reply stays inside the runner's 250 ms timeout and the
# ESP32's 350 ms lease.
DRIVE_QUEUE_LIMIT_S = .150
# While drive commands are flowing, the health/map poll waits so it cannot
# block the next drive. The phone map pauses during a run; Stop still works
# because the phone talks to the ESP32 directly.
DRIVE_PRIORITY_S = .5
# Consecutive missed health polls before the bridge gives up and exits.
HEALTH_FAILURE_LIMIT = 3


def poll_state(controller, hub, gpio_map):
    sweep = hub.latest if hub and gpio_map else None
    if sweep and 0 <= time.monotonic() - sweep.started < .30:
        bins = map_frame(sweep, hub.front_deg)[8:]
        try:
            return controller.request("/map", {"bins": bins.hex()})
        except ControlError as error:
            if error.status != 400:
                raise
            # A rejected display frame is not a lost link; poll state only.
    return controller.request("/state")


def poll_health(poll, failures):
    """Run one health poll. Returns (state or None, consecutive failures).

    A single late reply used to raise out of the bridge loop, terminate the
    running navigation process and restart the bridge. Now only
    HEALTH_FAILURE_LIMIT misses in a row do that. Motion stays safe meanwhile:
    the ESP32 lease stops the wheels if drive commands stop arriving.
    """
    try:
        return poll(), 0
    except ControlError as error:
        failures += 1
        if failures >= HEALTH_FAILURE_LIMIT:
            raise
        print(f"ESP32 health poll missed ({failures}/{HEALTH_FAILURE_LIMIT}): {error}",
              flush=True)
        return None, failures


def drive_active(server, now):
    return now - getattr(server, "last_drive", float("-inf")) < DRIVE_PRIORITY_S


class BridgeHandler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def reply(self, status, value):
        body = b"" if status == 204 else json.dumps(value).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def forward(self, values=None):
        allowed = ("/state",) if values is None else ("/auto/arm", "/auto/drive", "/auto/stop")
        if self.path not in allowed:
            self.reply(404, {"error": "Unknown bridge request"})
            return
        queued_at = time.monotonic()
        if self.path == "/auto/drive":
            self.server.last_drive = queued_at
        try:
            with self.server.usb_lock:
                if self.path == "/auto/drive" and time.monotonic() - queued_at > DRIVE_QUEUE_LIMIT_S:
                    raise ControlError("Drive request expired waiting for serial port")
                result = self.server.controller.request(self.path, values)
            self.reply(result.get("status", 200), result)
        except (ControlError, OSError) as error:
            self.reply(getattr(error, "status", 503), {"error": str(error)})
        except (KeyError, ValueError):
            self.reply(400, {"error": "Missing or invalid control fields"})

    def do_GET(self):
        if self.path == "/lidar/sweep":
            hub = getattr(self.server, "lidar_hub", None)
            if hub is None or hub.error:
                self.reply(503, {"error": hub.error if hub is not None else "C1 unavailable"})
                return
            sweep = hub.latest
            now = time.monotonic()
            if sweep is not None and not (sweep.started < sweep.finished <= now
                                          and 0 <= now - sweep.started <= .30):
                self.reply(503, {"error": "C1 stale or invalid sweep",
                                 "sequence": sweep.sequence})
                return
            self.reply(200, {"sweep": None if sweep is None else {
                "sequence": sweep.sequence, "started": sweep.started,
                "finished": sweep.finished, "nodes": sweep.nodes,
                "ranges": [value if math.isfinite(value) else None
                           for value in sweep.ranges]}})
            return
        self.forward()

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 1024:
                raise ValueError("Invalid request size")
            fields = urllib.parse.parse_qs(self.rfile.read(length).decode("ascii"), strict_parsing=True)
            if any(len(value) != 1 for value in fields.values()):
                raise ValueError("Duplicate fields")
            values = {name: value[0] for name, value in fields.items()}
        except (ValueError, UnicodeError):
            self.reply(400, {"error": "Expected one set of URL-encoded control fields"})
            return
        self.forward(values)


def claim_phone_start(controller, state, follower, launch=subprocess.Popen, roam_args=None):
    """Claim one request; a changed epoch means Stop or takeover won."""
    if not state.get("follow_pending"):
        return follower
    kind = state.get("follow_kind", "tape")
    if kind not in ("tape", "roam") or (kind == "roam" and roam_args is None):
        return follower
    epoch, token = state.get("epoch"), state.get("follow_token")
    try:
        controller.request("/follow/claim", {"epoch": epoch, "token": token})
    except ControlError as error:
        if error.status != 409:
            raise
        return follower
    if follower is not None and follower.poll() is None:
        return follower
    if kind == "roam":
        modes = {"--indoor": "argus_avoidance.indoor_run",
                 "--corner-demo": "argus_avoidance.corner_run"}
        selected = modes.get(roam_args[0]) if roam_args else None
        module = selected or "argus_avoidance.roam"
        command = [sys.executable, "-u", "-m", module, "--drive"]
        command += roam_args[1:] if selected else roam_args
    else:
        command = [sys.executable, "-m", "argus_avoidance.follow", "--drive", "--seconds", "30"]
    return launch(command + ["--expected-epoch", str(epoch)])


def _validate_phone_trial(profile, follow_wall, close_radius, stop_ahead):
    """Reject a phone profile before it can launch a driving process."""
    seconds = profile.get("seconds", 20)
    trial_limit = CLOSE_WALL_MAX_SECONDS if close_radius is not None else 20
    if (profile.get("continuous") is True or isinstance(seconds, bool)
            or not isinstance(seconds, (int, float)) or not 0 < seconds <= trial_limit):
        raise ValueError(f"Phone trial requires a duration from 1 to {trial_limit} seconds")

    cruise, slow, turn = (profile.get(key, 12) for key in ("cruise", "slow", "turn"))
    cruise_limit = WALL_FOLLOW_MAX_PERCENT if follow_wall else 12
    if (any(type(value) is not int for value in (cruise, slow, turn))
            or not 1 <= slow <= cruise <= cruise_limit or not 1 <= turn <= 12):
        raise ValueError(f"Phone trial requires cruise at or below {cruise_limit}% and turn at or below 12%")
    slow_limit = CLOSE_WALL_MAX_PERCENT if close_radius is not None else WALL_FOLLOW_SLOW_PERCENT
    if follow_wall and slow > slow_limit:
        raise ValueError(f"Phone wall trial slow speed must be at or below {slow_limit}%")
    fast_limit = fast_window(stop_ahead)
    if (follow_wall and close_radius is None and cruise > WALL_FOLLOW_SLOW_PERCENT
            and seconds > fast_limit):
        raise ValueError(f"Phone wall trial above 15% requires a duration of at most {fast_limit} seconds")


def load_roam_args(path, lidar_bridge=False):
    """Load commissioned roam or an explicitly capped, low-power phone trial."""
    if path is None:
        return None
    profile = json.loads(Path(path).read_text())
    if not isinstance(profile, dict):
        return None
    if "corner_demo" in profile and profile["corner_demo"] is not False:
        from .corner_run import settings
        if not lidar_bridge:
            return None
        try:
            settings(profile, drive=True)
        except ValueError:
            return None
        return ["--corner-demo", "--profile", str(Path(path).resolve())]
    if profile.get("indoor") is True:
        if (not lidar_bridge or profile.get("geometry_verified") is not True
                or profile.get("trial_enabled") is not True
                or profile.get("commissioned") is not False
                or profile.get("continuous", False) is not False):
            return None
        fields = ("radius", "front_deg", "sensor_x", "sensor_y", "seconds")
        if any(type(profile.get(k)) not in (float, int) or not math.isfinite(profile[k])
               for k in fields):
            return None
        limit = 8
        if profile.get("indoor_pivot_verified") is True:
            # Allow a measured slow turn plus a short forward segment.
            limit = 20
        if profile.get("indoor_trial_verified") is True:
            limit = 90
        if (not .21 <= profile["radius"] <= .45 or not 0 < profile["seconds"] <= limit
                or math.hypot(profile["sensor_x"], profile["sensor_y"]) > profile["radius"]):
            return None
        result = ["--indoor"]
        for key in fields:
            result.extend(["--" + key.replace("_", "-"), str(profile[key])])
        return result
    commissioned = profile.get("commissioned") is True
    trial = profile.get("trial_enabled") is True and not commissioned
    if not commissioned and not trial:
        return None
    follow_wall = profile.get("follow_wall")
    stop_ahead = profile.get("stop_ahead") is True
    close_radius = profile.get("close_wall_radius_m")
    if follow_wall not in (None, "left", "right"):
        raise ValueError("follow_wall must be left or right")
    required = ("lidar", "front_deg", "sensor_x", "sensor_y", "radius")
    if any(key not in profile for key in required):
        raise ValueError("Roam profile requires lidar, front_deg, sensor_x, sensor_y, radius")
    if trial:
        _validate_phone_trial(profile, follow_wall, close_radius, stop_ahead)
        # Pass the validated defaults explicitly. The CLI defaults to 18/12/15.
        for key in ("cruise", "slow", "turn"):
            profile.setdefault(key, 12)
    result = ["--commissioned" if commissioned else "--trial"]
    for key in required + ("cruise", "slow", "turn"):
        if key in profile:
            value = "bridge" if key == "lidar" and lidar_bridge else profile[key]
            result.extend(["--" + key.replace("_", "-"), str(value)])
    if "wall_gap" in profile:
        result.extend(["--wall-gap", str(profile["wall_gap"])])
    if follow_wall is not None:
        result.extend(["--follow-wall", follow_wall])
    if profile.get("finish_at_wall_end") is True:
        if follow_wall is None:
            raise ValueError("Finishing at the wall end requires wall following")
        result.append("--finish-at-wall-end")
    if close_radius is not None:
        if (not trial or "--finish-at-wall-end" not in result or
                type(close_radius) not in (int, float) or not math.isfinite(close_radius)):
            raise ValueError("Close wall radius requires a finite radius and a bounded wall-end trial")
        result.extend(["--close-wall-radius", str(close_radius)])
    if stop_ahead:
        result.append("--stop-ahead")
    if profile.get("continuous") is True:
        result.append("--continuous")
    else:
        result.extend(["--seconds", str(profile.get("seconds", 20 if trial else 30))])
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", default="/dev/argus_esp32",
                        help="ESP32 USB port; COM ports also support a laptop bench relay")
    parser.add_argument("--no-phone-preview", action="store_true",
                        help="Keep USB available for control without relaying phone JPEGs")
    parser.add_argument("--manual-guard", action="store_true",
                        help="Publish local obstacle-preview health to assisted-manual firmware")
    parser.add_argument("--roam-config", help="Measured C1 roaming profile; missing/uncommissioned disables roaming")
    args = parser.parse_args(argv)
    profile = json.loads(Path(args.roam_config).read_text()) if args.roam_config else {}
    hub = None
    if profile.get("lidar"):
        try:
            hub = LidarHub(profile["lidar"], profile.get("map_port", ESP_PORT),
                           front_deg=float(profile.get("front_deg", 90))).start()
            hub.open_map_port()
            relay_status = "disabled" if hub.esp_port is None else "optional"
            if profile.get("gpio_map") is True:
                relay_status = "GPIO"
            print(f"C1 scanner ready; ESP32 map relay {relay_status}", flush=True)
        except (OSError, ValueError) as error:
            if hub is not None:
                hub.close()
            hub = None
            print(f"C1 map unavailable: {error}; drive bridge remains available", flush=True)
    roam_args = load_roam_args(args.roam_config, lidar_bridge=hub is not None)
    try:
        controller = SerialAutoClient(args.serial)
    except BaseException:
        if hub:
            hub.close()
        raise
    camera = SnapshotReader()
    server = ThreadingHTTPServer(("127.0.0.1", 8766), BridgeHandler)
    server.daemon_threads = True
    server.controller = controller
    server.usb_lock = threading.Lock()
    server.lidar_hub = hub
    ended = threading.Event()
    thread = None
    follower = None
    guard = GuardPublisher(controller, "http://127.0.0.1:8767/status") if args.manual_guard else None
    signal.signal(signal.SIGTERM, lambda *_: ended.set())
    try:
        for attempt in range(3):
            try:
                initial = controller.request("/state")
                break
            except ControlError:
                if attempt == 2:
                    raise
                time.sleep(0.5)
        print(f"ESP32 serial ready on {args.serial}, mode {initial['mode']}", flush=True)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        state = initial
        next_health = 0.0
        map_confirmed = False
        health_failures = 0
        gpio_map = profile.get("gpio_map") is True

        def health_and_claim():
            nonlocal follower
            polled = poll_state(controller, hub, gpio_map)
            follower = claim_phone_start(controller, polled, follower, roam_args=roam_args)
            return polled

        while not ended.wait(0.1 if guard or hub else 0.5):
            # A USB reconnect invalidates the old descriptor even if this
            # process is still running. Probe without renewing any drive lease.
            if time.monotonic() >= next_health and drive_active(server, time.monotonic()):
                # Drive commands own the serial port during a run.
                next_health = time.monotonic() + 0.5
            elif time.monotonic() >= next_health:
                with server.usb_lock:
                    polled, health_failures = poll_health(health_and_claim, health_failures)
                    if polled is not None:
                        state = polled
                    if gpio_map and not map_confirmed and getattr(controller, "map_accepted", False):
                        print("ESP32 accepted GPIO LiDAR display frame", flush=True)
                        map_confirmed = True
                    next_health = time.monotonic() + 0.5
            # A drive request must not queue behind both the map and the
            # camera publisher. Assisted manual still needs fresh reports.
            elif guard and (state.get("mode") != "auto" or state.get("assist")):
                with server.usb_lock:
                    guard.tick(state)
            if hub:
                hub.relay_once()
            if args.no_phone_preview:
                continue
            try:
                frame = camera.read(timeout=0.20)
            except (OSError, ValueError, RuntimeError):
                continue
            with server.usb_lock:
                controller.relay_camera(frame)
    except KeyboardInterrupt:
        pass
    finally:
        if follower is not None and follower.poll() is None:
            follower.terminate()
            try:
                follower.wait(timeout=1)
            except subprocess.TimeoutExpired:
                follower.kill()
        if thread is not None:
            server.shutdown()
            thread.join(timeout=1)
        server.server_close()
        controller.close()
        if hub:
            hub.close()


if __name__ == "__main__":
    try:
        main()
    except (ControlError, OSError) as error:
        print(f"Serial bridge stopped: {error}. Check the Pi-to-ESP32 connection.", flush=True)
        raise SystemExit(1)
