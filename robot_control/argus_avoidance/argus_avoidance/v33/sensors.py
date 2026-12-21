"""A single C1 owner and a single latest-frame slot. Viewers never read serial."""
from dataclasses import asdict
import http.client
import math
import threading
import time
import urllib.request

from ..c1 import C1Reader
from ..line_preview import check_snapshot_headers, raw_clock


def fresh(sweep, now):
    return (sweep is not None and sweep.started < sweep.finished <= now
            and now - sweep.started <= .30)


def sweep_packet(sweep, now):
    if not fresh(sweep, now):
        raise OSError("No fresh C1 revolution")
    data = asdict(sweep)
    data["ranges"] = [v if math.isfinite(v) else None for v in sweep.ranges]
    return {"sweep": data}


def points_packet(detail, front, now):
    if detail is None or not fresh(detail.sweep, now):
        raise OSError("No fresh C1 returns")
    return dict(sequence=detail.sweep.sequence, front=front,
                age_ms=round((now-detail.sweep.started)*1000), points=detail.returns)


class Sensors:
    def __init__(self, profile, measurement_source=None):
        self.measurement_source = measurement_source
        self.profile = profile
        self.frame = self.reader = None
        self.resize_lock = threading.Lock()
        self.scaled = {}
        self.report = {"state": "IDLE"}
        self.done = threading.Event()

    def start(self):
        from .navigation import Navigation
        pose = [self.profile[k] for k in ("front_deg", "sensor_x", "sensor_y")]
        if not all(type(v) in (int, float) and math.isfinite(v) for v in pose):
            raise ValueError("Missing C1 pose")
        self.nav = Navigation(pose)
        self.reader = C1Reader(self.profile["lidar"], keep_returns=True)
        self.reader.first_sweep_timeout = 3.0  # spin-up only, never extend the running deadline
        self.reader.port.exclusive = True
        self.reader.start()
        for run in (self.camera_loop, self.shadow_loop):
            threading.Thread(target=run, daemon=True).start()

    def shadow_loop(self):
        last = 0
        while not self.done.wait(.015):
            sweep = self.reader.latest
            if self.reader.error:
                self.report = dict(state="FAULT_STOP", reason="C1 unavailable")
                return
            if sweep is None or sweep.sequence == last:
                if last and (sweep is None or time.monotonic() - sweep.finished > .30):
                    self.report = dict(state="FAULT_STOP", reason="C1 stale")
                    return
                continue
            last = sweep.sequence
            try:
                measured = self.measurement_source(sweep) if self.measurement_source else None
                result = self.nav.tick(time.monotonic(), sweep, measurement=measured)
                self.report = {k: result.get(k) for k in ("state", "reason", "covered_cells")}
                if result["state"] in ("FAULT_STOP", "CANCELLED"):
                    return
            except Exception:
                self.report = dict(state="FAULT_STOP", reason="Navigation check failed")
                return

    def camera_loop(self):
        last = None
        while not self.done.is_set():
            start = time.monotonic()
            try:
                with urllib.request.urlopen("http://127.0.0.1:8080/snapshot", timeout=.20) as reply:
                    data = reply.read(4194305)
                    if len(data) > 4194304 or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
                        raise ValueError("Invalid JPEG")
                    last = check_snapshot_headers(reply.headers, raw_clock(), last)
                    self.frame = (last, data)
            except (http.client.HTTPException, OSError, ValueError):
                self.done.wait(.02)
            self.done.wait(max(0., 1/60 - (time.monotonic()-start)))

    def jpeg(self, height=1080):
        slot = self.frame
        if not slot or not 0 <= raw_clock() - slot[0] <= .25:
            raise OSError("Camera stale")
        if height == 1080:
            return slot
        # The camera owner keeps its calibrated geometry. Only the display shrinks.
        import cv2
        import numpy as np
        if not self.resize_lock.acquire(blocking=False):
            raise OSError("Video busy")
        try:
            cache = self.scaled.get(height)
            if cache and cache[0] == slot[0]:
                return cache
            image = cv2.imdecode(np.frombuffer(slot[1], np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise OSError("Invalid JPEG")
            h, w = image.shape[:2]
            if h > height:
                image = cv2.resize(image, (round(w*height/h), height), interpolation=cv2.INTER_AREA)
                ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if not ok:
                    raise OSError("Video encode failed")
                slot = (slot[0], jpeg.tobytes())
            if raw_clock()-slot[0] > .25:
                raise OSError("Frame expired")
            self.scaled[height] = slot
            return slot
        finally:
            self.resize_lock.release()

    def close(self):
        self.done.set()
        if self.reader:
            self.reader.close()
