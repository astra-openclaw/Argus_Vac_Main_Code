"""Static, synthetic rooms and an offline C1 range model. All lengths in metres."""

from dataclasses import dataclass
import math

import numpy as np

from .c1 import Sweep


@dataclass(frozen=True)
class Room:
    """Walls at 0 and width/height; boxes are solid, posts are circular."""

    name: str
    width: float
    height: float
    boxes: tuple[tuple[float, float, float, float], ...]  # xmin, ymin, xmax, ymax
    posts: tuple[tuple[float, float, float], ...]  # cx, cy, radius
    start: tuple[float, float, float]  # axle x, y, CCW yaw in radians


ROOMS = {
    'lounge': Room(
        'lounge', 4.4, 4.0,
        ((.45, 3.15, 2.70, 4.0),    # sofa
         (1.05, 1.70, 2.25, 2.30),  # low storage table
         (.85, 0., 2.60, .38),      # media unit
         (3.40, 2.75, 4.25, 3.60)),  # armchair
        ((4.05, .48, .16),),        # planter
        (.58, 1.02, 0.)),
    'doorway': Room(
        'doorway', 4.4, 3.8,
        ((2.12, 0., 2.24, 1.40),    # partition with a 1 m opening
         (2.12, 2.40, 2.24, 3.8),
         (0., 2.95, 1.30, 3.8),     # loveseat
         (3.00, 0., 4.4, .50)),     # chest
        ((3.94, 3.30, .15),),
        (.70, 1.90, 0.)),
    'dining': Room(
        'dining', 4.2, 4.0,
        ((0., 1.10, .42, 2.95),     # sideboard
         (3.20, 3.50, 4.2, 4.0)),   # cabinet
        # Tabletop above scan plane; four legs and two tucked-in chairs.
        ((1.45, 1.60, .035), (2.85, 1.60, .035),
         (1.45, 2.40, .035), (2.85, 2.40, .035),
         (1.96, 1.26, .022), (2.34, 1.26, .022),
         (1.96, 1.64, .022), (2.34, 1.64, .022),
         (1.96, 2.36, .022), (2.34, 2.36, .022),
         (1.96, 2.74, .022), (2.34, 2.74, .022)),
        (3.55, .60, math.pi / 2)),
}

# Sample at the centre of each degree of raw clockwise C1 azimuth.
_BEARINGS = np.radians(7.5 - (np.arange(360) + .5))


def _slab(lo, hi, origin, direction):
    """Signed ray distances entering and exiting each interval on one axis."""
    parallel = abs(direction) < 1e-15
    divisor = np.where(parallel, 1., direction)
    a = (lo - origin) / divisor
    b = (hi - origin) / divisor
    # A parallel ray stays inside the slab forever or misses it entirely.
    outside = (origin < lo) | (origin > hi)
    near = np.where(parallel, -np.inf, np.minimum(a, b))
    far = np.where(parallel, np.where(outside, -np.inf, np.inf), np.maximum(a, b))
    return near, far


class Sensor:
    """Instantaneous geometry at one free axle pose, with per-ray Gaussian noise."""

    def __init__(self, room: Room, seed: int, noise_m: float):
        if not math.isfinite(noise_m) or noise_m < 0:
            raise ValueError('Expected nonnegative finite noise in metres')
        self.rng = np.random.default_rng(seed)
        self.noise_m = noise_m
        # Broadcast primitives down rows and rays across columns. Row 0 is
        # the enclosing room: its exit, not its entry, is the wall return.
        bounds = ((0., 0., room.width, room.height),) + room.boxes
        self.boxes = np.asarray(bounds, dtype=float).T[:, :, None]
        self.posts = np.asarray(room.posts, dtype=float).reshape(-1, 3).T[:, :, None]

    def rays(self, pose, bearings=_BEARINGS):
        """Synthetic samples in robot-relative radians before minimum reduction."""
        x, y, yaw = pose
        x += .08 * math.cos(yaw)
        y += .08 * math.sin(yaw)
        angles = yaw + bearings
        dx, dy = np.cos(angles), np.sin(angles)

        xmin, ymin, xmax, ymax = self.boxes
        x0, x1 = _slab(xmin, xmax, x, dx)
        y0, y1 = _slab(ymin, ymax, y, dy)
        enter = np.maximum(x0, y0)
        leave = np.minimum(x1, y1)
        hits = np.where((enter >= 0) & (enter <= leave), enter, np.inf)
        hits[0] = leave[0]
        ranges = hits.min(axis=0)

        cx, cy, radius = self.posts
        if cx.size:
            # Project each centre onto the ray and subtract half the chord.
            along = (cx - x) * dx + (cy - y) * dy
            cross = (cx - x) * dy - (cy - y) * dx
            chord_sq = radius**2 - cross**2
            near = along - np.sqrt(np.maximum(chord_sq, 0.))
            posts = np.where((chord_sq >= 0) & (near >= 0), near, np.inf)
            ranges = np.minimum(ranges, posts.min(axis=0))

        if self.noise_m:
            ranges += self.rng.normal(0., self.noise_m, angles.size)
        # Like C1Reader, ignore invalid nodes and leave empty bins unknown.
        ranges[(ranges < .05) | (ranges > 12.)] = np.inf
        return ranges

    def sweep(self, pose, tick: int, now: float) -> Sweep:
        ranges = self.rays(pose)
        bins = ranges.reshape(72, 5).min(axis=1)
        bins[np.isinf(bins)] = np.nan
        return Sweep(tick, now - .10, now, tuple(bins.tolist()), 360)
