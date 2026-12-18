"""Offline planar clearance, not a motion or sensor safety guarantee.

Assumes a static scene and prevalidated raw C1 sweep with the sensor inside
the body. Cannot detect missed returns, scan distortion, slip or moving objects.
"""

from dataclasses import dataclass, fields
import math

from .core import Scan


@dataclass(frozen=True)
class Envelope:
    """Metres from axle (+x forward, +y left); horizon includes delay and braking."""

    front: float
    rear: float
    half_width: float
    margin: float
    horizon: float

    def __post_init__(self):
        for field in fields(self):
            v = getattr(self, field.name)
            if type(v) not in (int, float) or not math.isfinite(v) or v <= 0:
                raise ValueError(f"{field.name} must be positive and finite")


def clearance(scan: Scan, envelope: Envelope, *, left_deg=90., right_deg=90.) -> dict[str, float]:
    """Lower bounds in metres after margin. Only strictly positive admits a route."""
    for degrees in (left_deg, right_deg):
        if type(degrees) not in (int, float) or not 0 < degrees <= 180:
            raise ValueError("Expected a turn magnitude in (0, 180] degrees")
    e = envelope
    half = abs(scan.angle_increment) / 2
    ch, sh = math.cos(half), math.sin(half)
    bins = [(scan.sensor_yaw + scan.angle_min + i * scan.angle_increment, depth)
            for i, depth in enumerate(scan.ranges)]

    def box(yaw, travel):
        # In box axes the exact translational sweep extends only the front.
        c, s = math.cos(yaw), math.sin(yaw)
        sx = c * scan.sensor_x + s * scan.sensor_y
        sy = c * scan.sensor_y - s * scan.sensor_x
        front = e.front + travel

        def support(x, y):
            # Furthest box projection on unit (x,y), relative to the sensor.
            return (max(front * x, -e.rear * x) + e.half_width * abs(y)
                    - sx * x - sy * y)

        best = math.inf
        for angle, depth in bins:
            x, y = math.cos(angle - yaw), math.sin(angle - yaw)
            # The entire infinite sector lies beyond its near chord and
            # between its two edge rays. Each inward normal gives a lower
            # bound on separation; any separating axis suffices.
            gap = max(depth * ch - support(x, y),
                      -support(sh * x - ch * y, sh * y + ch * x),
                      -support(sh * x + ch * y, sh * y - ch * x))
            # A box axis bounds the sector only if BOTH rays project
            # positively; otherwise the far end can extend back past us.
            dx = abs(x) * ch - abs(y) * sh
            dy = abs(y) * ch - abs(x) * sh
            if dx > 1e-12:
                gap = max(gap, depth * dx - (front - sx if x > 0 else e.rear + sx))
            if dy > 1e-12:
                gap = max(gap, depth * dy - e.half_width + (sy if y > 0 else -sy))
            best = min(best, gap)
        return best - e.margin - 1e-12  # round contact toward blocked

    def turn(sign, degrees):
        # Midpoint poses: even the furthest corner moves by at most the
        # arc length of half a step. Include the exact exit heading.
        steps = math.ceil(degrees)
        angle = math.radians(degrees)
        step = angle / steps
        radius = math.hypot(max(e.front, e.rear), e.half_width)
        pivot = min(box(sign * (i + 0.5) * step, 0) for i in range(steps))
        return min(pivot - radius * step / 2, box(sign * angle, e.horizon))

    return {"forward": box(0, e.horizon), "left": turn(1, left_deg),
            "right": turn(-1, right_deg)}
