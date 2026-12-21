"""Pi control surface. Default simulation, independent motor-off preview."""
import argparse
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
from pathlib import Path
import secrets
import ssl
import threading
import time
from urllib.parse import parse_qs

from .control import Control, SimMotor
from .sensors import Sensors, points_packet, sweep_packet

WEB = Path(__file__).parent / "web"
ASSETS = {"/": ("index.html", "text/html"), "/control.css": ("control.css", "text/css"),
          "/control.js": ("control.js", "text/javascript")}
LOCAL = {"/auto/arm", "/auto/drive", "/auto/stop"}
PHONE = {"/manual/arm", "/assist/arm", "/drive", "/follow/start", "/roam/start",
         "/follow/heartbeat", "/stop"}


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def get_request(self):
        client, addr = super().get_request()
        client.settimeout(2)
        return client, addr


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def reply(self, status, data, mime="application/json", **extra):
        if isinstance(data, dict):
            data = json.dumps(data, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'")
        for k, v in extra.items():
            self.send_header(k, str(v))
        self.end_headers()
        self.wfile.write(data)

    def authorized(self):
        if self.server.local:
            return not self.headers.get("Origin") and self.headers.get("Host") == "127.0.0.1:8766"
        token = self.headers.get("Authorization", "")
        return hmac.compare_digest(token.encode(), ("Bearer "+self.server.token).encode())

    def do_GET(self):
        if not self.server.local and self.path in ASSETS:
            filename, mime = ASSETS[self.path]
            return self.reply(200, (WEB/filename).read_bytes(), mime)
        if not self.authorized():
            return self.reply(401, {"error": "Pair this device"})
        sensors = self.server.sensors
        try:
            if self.path == "/state":
                data = self.server.control.state()
                data.update(simulation=sensors is None, drive_enabled=False, follow_pending=False,
                            guard="unavailable", guard_latched=True,
                            navigation=sensors.report if sensors else {"state": "SIMULATION"})
                if self.server.local and hasattr(self.server.control.motor, "stopped_identity"):
                    boot, epoch = self.server.control.motor.stopped_identity()
                    if self.server.control.motor.confirmed_stop != (boot, epoch):
                        raise OSError("Mega identity changed")
                    data.update(boot_id=boot, epoch=epoch)
                return self.reply(200, data)
            if sensors and self.path == "/lidar/sweep" and self.server.local:
                return self.reply(200, sweep_packet(sensors.reader.latest, time.monotonic()))
            if sensors and self.path == "/points" and not self.server.local:
                return self.reply(200, points_packet(sensors.reader.detail,
                                  sensors.profile["front_deg"], time.monotonic()))
            if sensors and self.path in ("/camera/480", "/camera/720", "/camera/1080") and not self.server.local:
                grab, jpeg = sensors.jpeg(int(self.path.rsplit("/", 1)[1]))
                return self.reply(200, jpeg, "image/jpeg", **{"X-Grab": grab})
        except (RuntimeError, OSError, ValueError):
            return self.reply(503, {"error": "Source unavailable"})
        self.reply(404, {"error": "Unavailable"})

    def do_POST(self):
        received = time.monotonic()
        if not self.authorized():
            return self.reply(401, {"error": "Not authorized"})
        if self.path not in (LOCAL if self.server.local else PHONE):
            return self.reply(404, {"error": "Unknown control"})
        try:
            if self.path == "/stop":
                return self.reply(200, self.server.control.request("/stop", {}))
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 1024:
                raise ValueError()
            raw = self.rfile.read(length).decode("ascii")
            if self.server.local:
                fields = parse_qs(raw, strict_parsing=True)
                if any(len(v) != 1 for v in fields.values()):
                    raise ValueError()
                data = {k: v[0] if k == "session" else int(v[0]) for k,v in fields.items()}
            else:
                data = json.loads(raw)
                if not isinstance(data, dict):
                    raise ValueError()
            result = self.server.control.request(self.path, data, received)
        except PermissionError:
            return self.reply(409, {"error": "Stopped or session changed"})
        except (ValueError, TypeError, KeyError):
            return self.reply(400, {"error": "Invalid command"})
        except (RuntimeError, OSError):
            return self.reply(503, {"error": "Check motor link"})
        self.reply(200, result)


def watchdog(control, done):
    while not done.wait(.02):
        try:
            control.check()
        except Exception:
            # A failed Stop is latched in the controller. Never re-arm here.
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--cert")
    parser.add_argument("--key")
    parser.add_argument("--profile", type=Path, help="Motor-off C1 and camera preview")
    parser.add_argument("--mega-check", help="Verify new firmware with Stop only")
    args = parser.parse_args()
    host = ipaddress.IPv4Address(args.bind)
    if not host.is_loopback and (not host.is_private or host.is_unspecified or
                                 not args.cert or not args.key):
        parser.error("Use a specific private address with a trusted TLS certificate and key")
    if bool(args.cert) != bool(args.key):
        parser.error("Provide both certificate and key")
    if args.mega_check and not args.profile:
        parser.error("Mega check requires motor-off profile")
    token = secrets.token_urlsafe(24)
    done = threading.Event()
    servers = []
    sensors = motor = None
    try:
        # Acquire the bridge address before opening either serial device.
        for addr, local in [(("127.0.0.1", 8766), True), ((str(host), 8833), False)]:
            server = Server(addr, Handler)
            servers.append(server)
            server.local, server.token = local, token
        if args.cert:
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.load_cert_chain(args.cert, args.key)
            server.socket = ctx.wrap_socket(server.socket, server_side=True, do_handshake_on_connect=False)
        if args.profile:
            sensors = Sensors(json.loads(args.profile.read_text()))
            sensors.start()
        if args.mega_check:
            from .mega import Mega
            motor = Mega(args.mega_check)
            motor.stop()
            if motor.stopped_identity() != motor.confirmed_stop:
                raise OSError("Mega identity changed")
        else:
            motor = SimMotor()
        # No route can unlock physical motion in the commissioning build.
        control = Control(motor, lambda mode: sensors is None and mode in ("manual", "assist", "auto"))
        for server in servers:
            server.control, server.sensors = control, sensors
        threading.Thread(target=watchdog, args=(control, done), daemon=True).start()
        threading.Thread(target=servers[0].serve_forever, daemon=True).start()
        protocol = "https" if args.cert else "http"
        print(f"{protocol}://{host}:8833/  Pairing key (keep private) {token}", flush=True)
        servers[1].serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        done.set()
        for server in servers:
            server.server_close()
        if sensors:
            sensors.close()
        if motor:
            motor.close()


if __name__ == "__main__":
    main()
