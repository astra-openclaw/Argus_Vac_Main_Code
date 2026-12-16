"""Local, single-room LiDAR mapping. x points forward, y left. SI units."""
from collections import deque
import math
from pathlib import Path

import cv2
import numpy as np


class Lost(ValueError):
    """Do not drive with uncertain position or clearance."""


class ForwardBlocked(Lost):
    """The current heading has insufficient braking distance."""


def rotate(points, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]])


def points_from(scan):
    r = np.asarray(scan.ranges)
    if (len(r) != 72 or not np.isfinite(r).all() or
            np.any((r < 0.05) | (r > 12))):
        raise Lost("Need all 72 valid C1 bins")
    angle = scan.angle_min + np.arange(len(r))*scan.angle_increment + scan.sensor_yaw
    return np.column_stack((r*np.cos(angle)+scan.sensor_x, r*np.sin(angle)+scan.sensor_y))


def register(points, reference, guess):
    """Robust point-to-line ICP against adjacent returns of the keyframe."""
    edges = np.roll(reference, -1, axis=0) - reference
    lengths = np.linalg.norm(edges, axis=1)
    valid = (lengths > .015) & (lengths < .4)
    if valid.sum() < 20:
        raise Lost("Too few stable segments")
    normals = edges[valid, ::-1] * [1, -1] / lengths[valid, None]
    mid = reference[valid] + edges[valid]/2
    pose = guess.copy()
    for _ in range(8):
        q = rotate(points, pose[2])
        delta = q[:, None, :] + pose[:2] - mid
        d2 = (delta**2).sum(axis=2)
        ids = d2.argmin(axis=1)
        n = normals[ids]
        err = (n * delta[np.arange(len(q)), ids]).sum(axis=1)
        keep = (d2.min(axis=1) < .23**2) & (abs(err) < .10)
        if keep.sum() < 32:
            raise Lost("Insufficient scan overlap")
        a = np.column_stack((n, q[:, 0]*n[:, 1] - q[:, 1]*n[:, 0]))[keep]
        residual = err[keep]
        w = np.minimum(1., .025/np.maximum(abs(residual), 1e-6))
        h = (a.T*w) @ a
        if np.linalg.eigvalsh(h)[0] < 1.0:
            raise Lost("Ambiguous scan geometry")
        step = np.linalg.solve(h, -a.T @ (w*residual))
        pose += step
        if np.linalg.norm(step) < .0005:
            break
    if (not np.isfinite(pose).all() or np.median(abs(residual)) > .032
            or np.linalg.norm(step) > .025 or np.linalg.norm(pose[:2]-guess[:2]) > .065
            or abs(pose[2]-guess[2]) > .13):
        raise Lost("Unreliable scan match")
    return pose


CELL = .04
SIZE = 301
CENTER = SIZE // 2


def cells(xy):
    return np.rint(np.asarray(xy) * [1/CELL, -1/CELL] + CENTER).astype(np.int32)


def xy(cell):
    return (np.asarray(cell) - CENTER) * [CELL, -CELL]


class Room:
    half_width = 5
    def __init__(self, radius):
        if not .21 <= radius <= .45:
            raise ValueError("Need a conservative measured radius in metres")
        self.radius = radius
        self.pose = np.zeros(3)
        self.anchor = self.reference = None
        self.grid = np.zeros((SIZE, SIZE), np.int16)
        self.visited = np.zeros_like(self.grid, np.uint8)
        self.path = []
        self.goal = None
        self.frames = 0
        self.last = None
        self.trace = []
        self.turning = False

    def observe(self, scan):
        if self.last is not None and not 0 < scan.received_at-self.last <= .35:
            raise Lost("Sweep timestamps out of sequence or delayed")
        pts = points_from(scan)
        if self.reference is not None:
            self.pose = register(pts, self.reference, self.pose)
        world = rotate(pts, self.pose[2]) + self.pose[:2]
        if (self.anchor is None or np.linalg.norm(self.pose[:2]-self.anchor[:2]) > .20
                or abs(self.pose[2]-self.anchor[2]) > .30):
            self.reference, self.anchor = world, self.pose.copy()
        self.last = scan.received_at
        self.frames += 1
        self.points = pts
        origin = cells(self.pose[:2])
        if np.any((origin < 20) | (origin >= SIZE-20)):
            raise Lost("Local map boundary reached")
        self.trace.append(tuple(origin))
        # Fill only observed wedges. Do not join through occlusion edges.
        sensor = self.pose[:2] + rotate(np.array([scan.sensor_x, scan.sensor_y]), self.pose[2])
        start = cells(sensor)
        hits = cells(world)
        seen = np.zeros_like(self.visited)
        for i, point in enumerate(hits):
            if np.linalg.norm(world[i]-world[i-1]) < .42:
                cv2.fillConvexPoly(seen, np.array([start, point, hits[i-1]]), 1)
            else:
                cv2.line(seen, start, point, 1)
        self.grid -= seen
        inside = hits[((hits >= 0) & (hits < SIZE)).all(axis=1)]
        self.grid[inside[:, 1], inside[:, 0]] += 5
        np.clip(self.grid, -5, 12, out=self.grid)
        cv2.circle(self.visited, origin, self.half_width, 1, -1)

    def plan(self):
        """Find reachable unvisited floor, favoring progress along current heading."""
        free = (self.grid < 0).astype(np.uint8)
        distance = cv2.distanceTransform(free, cv2.DIST_L2, 5)*CELL
        clear = distance > self.radius + .09
        # Unknown space still blocks the entire inflated route. Reserve the
        # additional turning distance for actual obstacle returns.
        obstacle_distance = cv2.distanceTransform(
            (self.grid <= 0).astype(np.uint8), cv2.DIST_L2, 5)*CELL
        start = tuple(cells(self.pose[:2]))
        if not clear[start[1], start[0]]:
            raise Lost("Insufficient mapped starting clearance")
        queue = deque([start])
        parent = {start: None}
        depth = {start: 0}
        best, target = math.inf, None
        heading = np.array([math.cos(self.pose[2]), math.sin(self.pose[2])])
        while queue:
            here = queue.popleft()
            x, y = here
            d = depth[here]
            if d > best + 4:
                break
            # Leave room to turn before reaching the independent front guard.
            if not self.visited[y, x] and obstacle_distance[y, x] > self.radius + .40:
                diff = xy(here)-self.pose[:2]
                align = diff @ heading / max(.001, np.linalg.norm(diff))
                cost = d + 11*(1-align) - min(4, distance[y, x]*6)
                if cost < best:
                    best, target = cost, here
            for nxt in ((x+1,y), (x-1,y), (x,y+1), (x,y-1)):
                u, v = nxt
                if (0 <= u < SIZE and 0 <= v < SIZE and clear[v, u] and nxt not in parent):
                    parent[nxt] = here
                    depth[nxt] = d+1
                    queue.append(nxt)
        self.path = []
        while target is not None:
            self.path.append(target)
            target = parent[target]
        self.path.reverse()
        self.goal = None
        # Shortcut the route only across cells with full footprint clearance.
        for end in self.path[1:12]:
            line = np.rint(np.linspace(start, end, 26)).astype(int)
            if not clear[line[:, 1], line[:, 0]].all():
                break
            self.goal = xy(end)

    def command(self):
        # Independent checks on actual returns always precede motion.
        inflated = self.radius + .06
        if np.min(np.linalg.norm(self.points, axis=1)) <= inflated:
            raise Lost("Return inside rotation buffer")
        if self.frames < 3:
            return 0, 0, "Checking scans"
        if self.goal is None or np.linalg.norm(self.goal-self.pose[:2]) < .075 or (
                not self.turning and self.frames % 8 == 0):
            self.plan()
        if self.goal is None:
            return 0, 0, "No reachable new floor"
        dx, dy = rotate(self.goal-self.pose[:2], -self.pose[2])
        err = math.atan2(dy, dx)
        self.turning = abs(err) > (.18 if self.turning else .50)
        if self.turning:
            sign = 1 if err > 0 else -1
            return -10*sign, 10*sign, "Aligning"
        # Include braking room along straight and turning paths, on every sweep.
        x, y = self.points.T
        if np.any((abs(x) <= inflated) & (abs(y) <= inflated+.05)):
            raise Lost("Side clearance too small")
        if np.any((x >= 0) & (x <= inflated+.25) & (abs(y) <= inflated+.05)):
            raise ForwardBlocked("Forward corridor obstructed")
        base = 12 if abs(err) < .2 else 10
        correction = min(4, round(9*abs(err)))
        return (base-correction if err > 0 else base,
                base-correction if err < 0 else base, "Exploring")

    def save(self, folder):
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        image = np.full(self.grid.shape, 205, np.uint8)
        image[self.grid < 0] = 254
        image[self.grid > 0] = 0
        if not cv2.imwrite(str(folder/'map.pgm'), image):
            raise OSError("Map write failed")
        (folder/'map.yaml').write_text(
            f"image: map.pgm\nresolution: {CELL}\norigin: [{-SIZE*CELL/2}, {-SIZE*CELL/2}, 0.0]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
        picture = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        if self.trace:
            cv2.polylines(picture, [np.array(self.trace)], False, (180,105,0), 2)
            cv2.circle(picture, self.trace[-1], 3, (30,70,210), -1)
        if self.path:
            cv2.polylines(picture, [np.array(self.path)], False, (60,150,20), 1)
        if not cv2.imwrite(str(folder/'route.png'), picture):
            raise OSError("Route write failed")
