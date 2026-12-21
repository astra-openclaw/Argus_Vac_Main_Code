"""Offline V3.3 navigation supervision regressions."""
from dataclasses import replace
import unittest
from unittest.mock import patch

import numpy as np

from argus_avoidance.c1 import Sweep
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.relative import Match
from argus_avoidance.v3.shadow import Measurement
from argus_avoidance.v33.navigation import Navigation


ZERO = Match('matched', (0., 0., 0.))
STEP = Match('matched', (.03, 0., 0.))
STOP = Measurement(0., 0., True)
MOVE = Measurement(.03, 0., False)
FAIL = Match('ambiguous_geometry')


def sweep(i):
    now = 10.+i*.2
    return now, Sweep(i+1, now-.10, now-.01, (1.,)*72, 150)


class NavigationTests(unittest.TestCase):
    def test_real_align_rejects_rotationally_symmetric_scan(self):
        nav = Navigation((0., 0., 0.))
        result = nav.tick(*sweep(0), measurement=STOP)
        self.assertEqual(result['state'], 'HOLD')
        self.assertFalse(result['accepted'])
        self.assertEqual(result['covered_cells'], 0)

    def test_real_align_asymmetric_room(self):
        room = ROOMS['lounge']
        sensor = Sensor(room, 37, 0.)
        nav = Navigation((7.5, .08, 0.))
        first = nav.tick(10., sensor.sweep(room.start, 1, 10.), measurement=STOP)
        self.assertTrue(first['accepted'])
        second = nav.tick(10.2, sensor.sweep(room.start, 2, 10.2), measurement=STOP)
        self.assertTrue(second['accepted'])
        self.assertEqual(second['covered_cells'], 0)

    @patch('argus_avoidance.v33.navigation.align')
    def test_verified_coverage_and_stationary_reacquisition(self, align):
        align.side_effect = [ZERO, STEP, FAIL, STEP, STEP, STEP, STEP, ZERO]
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        self.assertTrue(nav.tick(*sweep(1), measurement=MOVE)['accepted'])
        before = nav.grid.covered.copy()
        self.assertGreater(before.sum(), 0)
        result = nav.tick(*sweep(2), measurement=MOVE)
        self.assertEqual(result['state'], 'HOLD')
        self.assertEqual(result['route'], ())
        # Remaining at the last verified pose: key fit is still .03 and
        # previous scan fit is zero.
        align.side_effect = [STEP, ZERO, STEP, ZERO, ZERO]
        self.assertEqual(nav.tick(*sweep(3), measurement=STOP)['state'], 'HOLD')
        self.assertEqual(nav.tick(*sweep(4), measurement=STOP)['reason'], 'reacquired')
        np.testing.assert_array_equal(nav.grid.covered, before)

    @patch('argus_avoidance.v33.navigation.align')
    def test_motion_disagreement_and_unmeasured_motion_do_not_count(self, align):
        align.side_effect = [ZERO, STEP, STEP, ZERO]
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        self.assertTrue(nav.tick(*sweep(1))['accepted'])
        self.assertEqual(nav.grid.covered.sum(), 0)
        result = nav.tick(*sweep(2), measurement=MOVE)
        self.assertEqual(result['reason'], 'motion_disagreement')
        self.assertEqual(result['covered_cells'], 0)

    @patch('argus_avoidance.v33.navigation.align', return_value=FAIL)
    def test_hold_is_bounded(self, align):
        nav = Navigation((0., 0., 0.))
        for i in range(5):
            result = nav.tick(*sweep(i), measurement=STOP)
        self.assertEqual(result['state'], 'FAULT_STOP')
        self.assertEqual(result['route'], ())
        self.assertFalse(result['drive_enabled'])

    @patch('argus_avoidance.v33.navigation.align', return_value=ZERO)
    def test_invalid_raw_scan_latches_and_cancel_never_integrates(self, align):
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        before = nav.grid.evidence.copy()
        now, scan = sweep(1)
        result = nav.tick(now, replace(scan, ranges=(float('nan'),)*72))
        self.assertEqual(result['state'], 'FAULT_STOP')
        self.assertEqual(result['route'], ())
        self.assertEqual(nav.tick(*sweep(2))['state'], 'FAULT_STOP')
        np.testing.assert_array_equal(before, nav.grid.evidence)
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        before = nav.grid.evidence.copy()
        result = nav.tick(*sweep(1), measurement=MOVE, cancel=True)
        self.assertEqual(result['state'], 'CANCELLED')
        self.assertEqual(result['route'], ())
        self.assertIsNone(result['proposal'])
        self.assertEqual(nav.tick(*sweep(2), measurement=MOVE)['state'], 'CANCELLED')
        np.testing.assert_array_equal(before, nav.grid.evidence)


if __name__ == '__main__':
    unittest.main()
