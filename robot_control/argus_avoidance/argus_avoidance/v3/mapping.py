"""Short-range LiDAR mapping for simulation. Coordinates are relative to start."""
import math
from dataclasses import dataclass

import cv2
import numpy as np

CELL = .05
SIZE = 401
MID = SIZE // 2


@dataclass(frozen=True)
class Footprint:
    """Ideal cleaning swath only. The independent clearance envelope never shrinks."""
    width_cm: int = 16

    def __post_init__(self):
        if self.width_cm not in (16, 38, 44):
            raise ValueError('Use a 16, 38 or 44 cm reference strip')

    @property
    def pitch(self):
        return max(2, int(.85 * self.width_cm / (CELL * 100)))


def pixel(x, y):
    return round(x / CELL) + MID, round(y / CELL) + MID


def inside(x, y):
    return 0 <= x < SIZE and 0 <= y < SIZE


def endpoints(scan):
    angles = scan.sensor_yaw + scan.angle_min + np.arange(72) * scan.angle_increment
    return np.array([scan.sensor_x + scan.ranges * np.cos(angles),
                     scan.sensor_y + scan.ranges * np.sin(angles)])


def axis(points):
    """Estimate one of two orthogonal wall directions from nearby beam pairs."""
    dx, dy = np.roll(points, -1, axis=1) - points
    length = np.hypot(dx, dy)
    valid = (length > .04) & (length < .4)
    if valid.sum() < 8:
        return 0.
    a = np.arctan2(dy[valid], dx[valid]) * 4
    return math.atan2(np.sin(a).sum(), np.cos(a).sum()) / 4


class LocalMap:
    def __init__(self, footprint):
        self.footprint = footprint
        self.x = self.y = self.yaw = 0.
        self.confidence = 0.
        self.evidence = np.zeros((SIZE, SIZE), dtype=np.int16)
        self.covered = np.zeros_like(self.evidence, dtype=np.uint8)
        self.last_sequence = -1
        self.last_finish = -math.inf
        self.lost = 0
        self.distance = None

    def advance(self, metres, radians):
        mid = self.yaw + radians / 2
        self.x += metres * math.cos(mid)
        self.y += metres * math.sin(mid)
        self.yaw += radians
        if metres and self.confidence >= .45:
            offset = self.footprint.width_cm / 200
            dx, dy = -offset * math.sin(mid), offset * math.cos(mid)
            cv2.line(self.covered, pixel(self.x-dx, self.y-dy),
                     pixel(self.x+dx, self.y+dy), 1)

    def match(self, points):
        """Correlative alignment with a bounded search and odometry prior."""
        shifts = np.array([(x, y, a) for x in (0, -1, 1) for y in (0, -1, 1)
                           for a in (0, -1, 1, -2, 2)])
        angles = self.yaw + np.radians(shifts[:, 2])
        c, s = np.cos(angles)[:, None], np.sin(angles)[:, None]
        x, y = points
        u = np.rint((self.x + x*c - y*s)/CELL).astype(int) + MID + shifts[:, 0, None]
        v = np.rint((self.y + x*s + y*c)/CELL).astype(int) + MID + shifts[:, 1, None]
        residual = self.distance[v.clip(0, SIZE-1), u.clip(0, SIZE-1)]
        prior = .055 * np.abs(shifts[:, :2]).sum(axis=1) + .025 * abs(shifts[:, 2])
        cost = np.minimum(residual, 4.).mean(axis=1) + prior
        i = int(cost.argmin())
        self.confidence = float((residual[i] <= 2.).mean())
        if self.confidence >= .45:
            self.x += shifts[i, 0] * CELL
            self.y += shifts[i, 1] * CELL
            self.yaw = float(angles[i])

    def register(self, scan, points):
        if self.distance is None:
            self.yaw = -axis(points)
            self.confidence = 1.  # Establish a local frame, not absolute position.
        else:
            self.match(points)

    def observe(self, now, sweep, pose):
        if sweep is None or sweep.sequence <= self.last_sequence:
            return False
        self.last_sequence = sweep.sequence
        if not (self.last_finish <= sweep.started < sweep.finished <= now
                and now - sweep.started <= .30 and sweep.nodes >= 100
                and len(sweep.ranges) == 72
                and all(.05 <= v <= 12 for v in sweep.ranges)):
            return False
        self.last_finish = sweep.finished
        scan = sweep.scan(*pose)
        points = endpoints(scan)
        self.register(scan, points)
        if self.confidence < .45:
            self.lost += 1
            return False
        self.lost = 0
        u, v = pixel(self.x, self.y)
        if not inside(u, v):
            self.lost = 3
            return False
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        origin = pixel(self.x+c*scan.sensor_x-s*scan.sensor_y,
                       self.y+s*scan.sensor_x+c*scan.sensor_y)
        rays = np.zeros_like(self.covered)
        hits = []
        for x, y in points.T:
            end = pixel(self.x+c*x-s*y, self.y+s*x+c*y)
            cv2.line(rays, origin, end, 1)
            if inside(*end):
                hits.append(end)
        self.evidence -= rays
        for x, y in hits:
            self.evidence[y, x] += 5
        np.clip(self.evidence, -12, 24, out=self.evidence)
        self.distance = cv2.distanceTransform((self.evidence < 2).astype(np.uint8),
                                               cv2.DIST_L2, 5)
        return True
