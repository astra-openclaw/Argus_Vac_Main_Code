"""Independent static geometry checks; no sensor, controller or simulation."""

from itertools import combinations
import math
import unittest

import numpy as np

from argus_avoidance.heldout_v2 import CASES
from argus_avoidance.rooms_v2 import Room


FAMILIES = ('galley', 'office', 'alcove')
# Enclose the whole axle-relative body at *any* orientation.
RADIUS = math.hypot(max(.22, .18), .19)
STEP = .02


def _box_distance(x, y, box):
    left, bottom, right, top = box
    dx = np.maximum(0., np.maximum(left - x, x - right))
    dy = np.maximum(0., np.maximum(bottom - y, y - top))
    return np.hypot(dx, dy)


def _clearance(room, x, y):
    gap = np.minimum(np.minimum(x, room.width - x), np.minimum(y, room.height - y))
    for box in room.boxes:
        gap = np.minimum(gap, _box_distance(x, y, box))
    for cx, cy, radius in room.posts:
        gap = np.minimum(gap, np.hypot(x - cx, y - cy) - radius)
    return gap - RADIUS


class HeldoutLayouts(unittest.TestCase):
    def test_pairs(self):
        self.assertEqual(set(CASES), {f'{k}-{s}' for k in FAMILIES for s in 'ab'})
        for key, room in CASES.items():
            self.assertIsInstance(room, Room)
            self.assertEqual(room.name, key)
        for family in FAMILIES:
            a, b = CASES[family + '-a'], CASES[family + '-b']
            self.assertEqual((a.width, a.height, a.boxes, a.posts),
                             (b.width, b.height, b.boxes, b.posts))
            self.assertGreater(math.dist(a.start[:2], b.start[:2]), 1.)
            self.assertGreater(abs(math.remainder(a.start[2] - b.start[2], math.tau)), .5)

    def test_solids(self):
        for family in FAMILIES:
            room = CASES[family + '-a']
            with self.subTest(layout=family):
                w, h = room.width, room.height
                self.assertTrue(3.5 <= w <= 5.2 and 3.5 <= h <= 5.2)
                self.assertTrue(room.boxes and room.posts)
                for x, y, u, v in room.boxes:
                    self.assertTrue(0 <= x < u <= w and 0 <= y < v <= h)
                # Flush joints are valid; overlapping interiors aren't.
                for (x, y, u, v), (a, b, c, d) in combinations(room.boxes, 2):
                    self.assertTrue(u <= a or c <= x or v <= b or d <= y)
                for x, y, r in room.posts:
                    self.assertTrue(0 < r <= min(x, y, w - x, h - y))
                    for box in room.boxes:
                        self.assertGreaterEqual(_box_distance(x, y, box), r)
                for (x, y, r), (a, b, s) in combinations(room.posts, 2):
                    self.assertGreaterEqual(math.hypot(x - a, y - b), r + s)

    def test_forward_sweep(self):
        for key, room in CASES.items():
            with self.subTest(case=key):
                x, y, yaw = room.start
                travel = np.linspace(0., .60, 31)
                gaps = _clearance(room, x + travel * math.cos(yaw),
                                  y + travel * math.sin(yaw))
                # Distance to solids changes by at most the distance travelled.
                # Half a step of slack covers the intervals between samples.
                self.assertGreater(gaps.min(), STEP / 2)

    def test_connected_floor(self):
        for family in FAMILIES:
            with self.subTest(layout=family):
                room = CASES[family + '-a']
                x = np.arange(0., room.width, STEP)
                y = np.arange(0., room.height, STEP)[:, None]
                # Four-neighbour edges have at least one clear endpoint
                # within half a step at every point along the edge.
                free = _clearance(room, x, y) > STEP / 2
                starts = []
                for suffix in ('-a', '-b'):
                    sx, sy, _ = CASES[family + suffix].start
                    cell = round(sy / STEP), round(sx / STEP)
                    self.assertTrue(free[cell])
                    starts.append(cell)
                stack = [starts[0]]
                free[starts[0]] = False
                while stack:
                    i, j = stack.pop()
                    # The room walls keep the outermost grid cells blocked.
                    for cell in ((i-1, j), (i+1, j), (i, j-1), (i, j+1)):
                        if free[cell]:
                            free[cell] = False
                            stack.append(cell)
                self.assertFalse(free.any(), 'disconnected traversable cells')
