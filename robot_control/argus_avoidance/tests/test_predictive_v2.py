"""Controller integration: a pivot veto cannot grant permission."""
import unittest
from unittest.mock import patch

from argus_avoidance.closed_loop_v2 import BODY, PIVOT_TRAVEL, ROOMS, run
from argus_avoidance.lidar_v2 import LidarNavigator
from argus_avoidance.mission_v2 import Supervisor
from tests.test_lidar_v2 import sample


class PredictiveTests(unittest.TestCase):
    def test_no_new_routes_and_missing_evidence(self):
        n = LidarNavigator(Supervisor(30, 2, 10, 4, 1), BODY, front_deg=0,
                           x=.08, y=0, pivot_travel=PIVOT_TRAVEL)
        n.step(1, sample(1), stopped=True, start=True)
        self.assertEqual(n.step(2, sample(2), stopped=True), 'EXPLORE')
        with patch('argus_avoidance.lidar_v2.pivot_gap', return_value=0.):
            self.assertEqual(n.step(3, sample(3,18), preferred='forward'), 'HOLD')
            self.assertEqual(n.observation.routes, ('left',))
            self.assertIsNone(n.navigator.direction)
        self.assertEqual(n.step(3.5, stopped=True), 'HOLD')
        self.assertIsNone(n.reserve)
        self.assertEqual(n.step(6, stopped=True), 'FAULT_STOP')

    def test_lookahead_does_not_block_open_doorway(self):
        t = run(ROOMS['doorway'], seconds=13, policy='predictive')
        self.assertGreater(t['trace'][-1]['pose'][0], 2.5)
        self.assertTrue(all(p['pivot_gap'] > 0 for p in t['trace']
                            if p['direction'] == 'forward'))
