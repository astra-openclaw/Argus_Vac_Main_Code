"""Motor-off web preview using the existing local C1 and camera services."""

import argparse
import http.client
import ipaddress
import math
from pathlib import Path
import ssl
import threading
import time

from ..c1 import Revolution
from ..c1_bridge import BridgeC1Reader
from .control import Control, SimMotor
from .sensors import Sensors, fresh
from .server import Handler, Server


class CachedBridge:
    """Poll the bridge once regardless of how many viewers are connected."""

    def __init__(self, done):
        self.source = BridgeC1Reader()
        self.done = done
        self.sweep = None

    @property
    def latest(self):
        sweep = self.sweep
        return sweep if fresh(sweep, time.monotonic()) else None

    @property
    def detail(self):
        sweep = self.latest
        # The bridge exports 5-degree bins, not the original C1 returns.
        return Revolution(sweep, ()) if sweep is not None else None

    def poll(self):
        while not self.done.is_set():
            try:
                sweep = self.source.latest
                self.sweep = sweep if fresh(sweep, time.monotonic()) else None
            except (OSError, http.client.HTTPException):
                self.sweep = None
            self.done.wait(.05)

    def close(self):
        self.source.close()


class PreviewSensors(Sensors):
    """Reuse the camera and display cache without opening serial devices."""

    def start(self):
        front = self.profile["front_deg"]
        if type(front) not in (int, float) or not math.isfinite(front):
            raise ValueError("Missing C1 front angle")
        self.reader = CachedBridge(self.done)
        self.report = {"state": "PREVIEW", "reason": "Motor-off bridge preview"}
        self.threads = []
        for run in (self.camera_loop, self.reader.poll):
            thread = threading.Thread(target=run, daemon=True)
            thread.start()
            self.threads.append(thread)

    def close(self):
        super().close()
        for thread in getattr(self, "threads", ()):
            thread.join(timeout=.5)


class PreviewHandler(Handler):
    def do_GET(self):
        if self.path != "/points":
            return super().do_GET()
        if not self.authorized():
            return self.reply(401, {"error": "Pair this device"})
        sensors = self.server.sensors
        sweep = sensors.reader.latest
        now = time.monotonic()
        if not fresh(sweep, now):
            return self.reply(503, {"error": "Source unavailable"})
        points = [(index * 5 + 2.5, value, None)
                  for index, value in enumerate(sweep.ranges)
                  if math.isfinite(value)]
        return self.reply(200, dict(sequence=sweep.sequence,
                                    front=sensors.profile["front_deg"],
                                    age_ms=round((now - sweep.started) * 1000),
                                    source="sectors", points=points))

    def do_POST(self):
        self.reply(404, {"error": "Preview is read-only"})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="10.42.0.1")
    parser.add_argument("--cert", required=True)
    parser.add_argument("--key", required=True)
    parser.add_argument("--token-file", required=True, type=Path)
    parser.add_argument("--front-deg", required=True, type=float)
    args = parser.parse_args()

    host = ipaddress.IPv4Address(args.bind)
    if host.is_unspecified or not (host.is_private or host.is_loopback):
        parser.error("Use a specific private address")
    if not math.isfinite(args.front_deg):
        parser.error("Use a finite C1 front angle")
    token = args.token_file.read_text(encoding="ascii").strip()
    if len(token) < 32 or not all(c.isalnum() or c in "-_" for c in token):
        parser.error("Use a random URL-safe pairing key")
    sensors = PreviewSensors({"front_deg": args.front_deg})
    server = None
    try:
        server = Server((str(host), 8833), PreviewHandler)
        server.local, server.token = False, token
        server.control = Control(SimMotor(), lambda mode: False)
        server.sensors = sensors

        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(args.cert, args.key)
        server.socket = ctx.wrap_socket(server.socket, server_side=True,
                                        do_handshake_on_connect=False)
        sensors.start()
        print(f"https://{host}:8833/  Motor-off preview ready", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if server:
            server.server_close()
        sensors.close()


if __name__ == "__main__":
    main()
