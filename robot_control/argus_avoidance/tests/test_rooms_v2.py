"""Geometry and replay checks for synthetic rooms, without hardware."""

import math
import unittest

from argus_avoidance.c1 import Sweep
from argus_avoidance.clearance_v2 import Envelope, clearance
from argus_avoidance.rooms_v2 import ROOMS, Room, Sensor


class RoomTests(unittest.TestCase):
    def test_available_starts(self):
        self.assertEqual(set(ROOMS), {'lounge', 'doorway', 'dining'})
        envelope = Envelope(.22, .18, .19, .04, .32)
        for name, room in ROOMS.items():
            with self.subTest(name=name):
                self.assertEqual(room.name, name)
                sweep = Sensor(room, 1, 0).sweep(room.start, 1, 1.)
                self.assertTrue(all(type(d) is float and .05 <= d <= 12.
                                    for d in sweep.ranges))
                scan = sweep.scan(7.5, .08, 0.)
                self.assertGreater(clearance(scan, envelope)['forward'], 0.)

    def test_partition_and_opening(self):
        room = ROOMS['doorway']
        sensor = Sensor(room, 1, 0)
        lower, upper = room.boxes[:2]
        self.assertGreaterEqual(upper[1] - lower[3], .85)
        x, y, yaw = room.start
        self.assertAlmostEqual(sensor.sweep(room.start, 1, 1.).ranges[1],
                               room.width - x - .08)
        for side in (y - .65, y + .65):
            hit = sensor.sweep((x, side, yaw), 2, 2.).ranges[1]
            self.assertAlmostEqual(hit, lower[0] - x - .08)


class SensorTests(unittest.TestCase):
    def test_clockwise_bins_and_rotating_mount(self):
        room = Room('empty', 5., 4., (), (), (1., 1.5, 0.))
        sensor = Sensor(room, 7, 0.)
        sweep = sensor.sweep(room.start, 42, 8.)
        self.assertIsInstance(sweep, Sweep)
        self.assertEqual((sweep.sequence, sweep.started, sweep.finished, sweep.nodes),
                         (42, 7.9, 8., 360))
        self.assertEqual(len(sweep.ranges), 72)
        north = sensor.sweep((1., 1.5, math.pi / 2), 43, 9.)
        for i, east_distance, north_distance in (
                (1, 3.92, 2.42), (19, 1.5, 4.), (37, 1.08, 1.58), (55, 2.5, 1.)):
            self.assertAlmostEqual(sweep.ranges[i], east_distance)
            self.assertAlmostEqual(north.ranges[i], north_distance)

    def test_boxes_and_post_occlusion(self):
        room = Room('solids', 4., 4.,
                    ((2., 1., 2.5, 3.), (.2, 1., .4, 3.)),
                    ((3., 2., .1), (.7, 2., .05)), (1., 2., 0.))
        ranges = Sensor(room, 0, 0.).sweep(room.start, 0, 0.).ranges
        self.assertAlmostEqual(ranges[1], .92)   # box hides far post
        self.assertAlmostEqual(ranges[37], .33)  # post hides rear box
        self.assertAlmostEqual(ranges[55], 2.)   # parallel ray misses boxes

    def test_edge_ray_sees_thin_leg_that_bin_centre_misses(self):
        # Relative to the sensor at (1, 2), only the +2 degree ray hits.
        a = math.radians(2)
        leg = (1 + 2 * math.cos(a), 2 + 2 * math.sin(a), .022)
        room = Room('leg', 4., 4., (), (leg,), (.92, 2., 0.))
        ranges = Sensor(room, 0, 0.).sweep(room.start, 0, 0.).ranges
        self.assertAlmostEqual(ranges[1], 2. - .022)
        for i in (0, 2):
            self.assertAlmostEqual(ranges[i], 3. / math.cos(math.radians(3)))

    def test_seeded_noise(self):
        room = ROOMS['dining']

        def replay(seed):
            sensor = Sensor(room, seed, .005)
            return [sensor.sweep(room.start, i, float(i)).ranges for i in (1, 2)]

        first = replay(15)
        self.assertEqual(first, replay(15))
        self.assertNotEqual(first, replay(16))
        self.assertNotEqual(first[0], first[1])
