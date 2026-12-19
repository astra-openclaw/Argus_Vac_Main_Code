"""All geometry and timing are synthetic, not commissioned settings."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from argus_avoidance.c1 import Sweep
from argus_avoidance.clearance_v2 import Envelope
from argus_avoidance.lidar_v2 import LidarNavigator
from argus_avoidance.mission_v2 import Supervisor


def sample(i, *blocked):
    return Sweep(i, i-.125, i, tuple(.44 if k in blocked else 3.
                                     for k in range(72)), 400)


def make(**pose):
    return LidarNavigator(Supervisor(60, 4, 20, 3, 3),
                          Envelope(.20, .15, .16, .03, .35),
                          **dict(dict(front_deg=0, x=.08, y=0), **pose))


class ObservationTests(unittest.TestCase):
    def test_detour(self):
        n = make()
        self.assertEqual(n.step(1, sample(1), start=True, stopped=True), 'ASSESS')
        self.assertEqual(n.step(2, sample(2), stopped=True), 'EXPLORE')
        self.assertEqual(n.step(3, sample(3, 0, 18)), 'HOLD')
        self.assertEqual(n.observation.routes, ('left',))
        self.assertIsNone(n.navigator.direction)
        self.assertEqual(n.step(4, sample(4, 0, 18), stopped=True), 'ASSESS')
        self.assertEqual(n.step(5, sample(5, 0, 18), stopped=True), 'REORIENT')
        self.assertEqual(n.navigator.direction, 'left')
        self.assertEqual(n.step(6, sample(6), turn_done=True), 'HOLD')

    def test_blocked_is_not_unknown(self):
        n = make()
        n.step(1, sample(1), start=True, stopped=True)
        self.assertEqual(n.step(2, sample(2, 0, 18, 54), stopped=True), 'RECOVER')
        self.assertEqual(n.observation.reason, 'blocked')

    def test_invalid_input(self):
        s = sample(1)
        for bad in (None, replace(s, started=.5), replace(s, finished=1.01),
                    replace(s, started=math.nan), replace(s, nodes=99),
                    replace(s, ranges=s.ranges[:-1]), replace(s, sequence=True),
                    *(replace(s, ranges=(v,)+s.ranges[1:])
                      for v in (None, math.nan, math.inf, .049, 12.01, True))):
            n = make()
            self.assertEqual(n.step(1, bad, start=True, stopped=True), 'STOPPED')
            self.assertFalse(n.observation.routes)

    def test_replayed_or_overlapping_scans_cannot_release_hold(self):
        n = make()
        n.step(1, sample(1), start=True, stopped=True)
        self.assertEqual(n.step(2, sample(2), stopped=True), 'EXPLORE')
        self.assertEqual(n.step(2.01, sample(2)), 'HOLD')
        self.assertEqual(n.step(2.02, replace(sample(2), sequence=3), stopped=True), 'HOLD')
        self.assertEqual(n.step(4, sample(4), stopped=True), 'ASSESS')

    def test_dropout_deadline(self):
        n = make()
        n.step(1, sample(1), start=True, stopped=True)
        self.assertEqual(n.step(2, stopped=True), 'HOLD')
        self.assertEqual(n.step(6, stopped=True), 'FAULT_STOP')

    def test_yaw_rotates_c1_bin(self):
        n = make(x=0, front_deg=90)
        n.step(1, sample(1, 0))
        self.assertNotIn('left', n.observation.routes)
        self.assertIn('forward', n.observation.routes)

    def test_invalid_mount(self):
        for profile in (dict(x=.21), dict(y=-.16), dict(front_deg=math.inf),
                        dict(max_age=.33)):
            with self.assertRaises(ValueError):
                make(**profile)

    @patch('argus_avoidance.lidar_v2.clearance')
    def test_strict_limit_and_wider_exit(self, scores):
        n = make()
        scores.return_value = dict(forward=0., left=.1, right=.2)
        n.step(1, sample(1))
        self.assertEqual(n.observation.routes, ('right', 'left'))
        scores.return_value['forward'] = math.nan
        n.step(2, sample(2))
        self.assertEqual(n.observation.reason, 'geometry')

    def test_diagonal_exit_when_square_exit_is_blocked(self):
        n = make(x=0)
        n.step(1, sample(1, 0, 18, 54))
        self.assertFalse(n.observation.routes)
        n.step(2, sample(2, 0, 18, 54), left_deg=45)
        self.assertEqual(n.observation.routes, ('left',))
        n.step(3, sample(3), left_deg=math.nan)
        self.assertEqual(n.observation.reason, 'geometry')
        self.assertFalse(n.observation.routes)
