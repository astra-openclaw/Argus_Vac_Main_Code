"""Deterministic V2.1 memory, choice and stop regressions. No hardware."""
import math
import unittest

from argus_avoidance.closed_loop_v2 import BODY, run
from argus_avoidance.coverage_v21 import CoverageTrail
from argus_avoidance.heldout_v2 import CASES
from argus_avoidance.lidar_v2 import LidarNavigator
from argus_avoidance.mission_v2 import Supervisor
from argus_avoidance.oscillation_v2 import HeadingHistory
from argus_avoidance.rooms_v2 import Room, Sensor


class CoverageTests(unittest.TestCase):
    def setUp(self):
        self.trail = CoverageTrail()
        room = Room('square', 6., 6., (), (), (3., 3., 0.))
        self.scan = Sensor(room, 41, 0.).sweep(room.start, 1, 1.)
        self.pose = (7.5, .08, 0.)

    def test_visits_survive_expiry_but_not_new_mission(self):
        self.trail.advance(1., 1., 0.)
        self.trail.advance(120., 0., 0.)
        self.assertFalse(self.trail.points)
        self.assertLess(self.trail.grid.gain(0., 0., 0., 1.), .1)
        self.assertAlmostEqual(CoverageTrail().grid.gain(0., 0., 0., 1.), 1.)

    def test_stationary_turn_does_not_claim_new_floor(self):
        self.trail.advance(1., .1, 0.)
        before = self.trail.grid.visited.copy()
        self.trail.advance(2., 0., math.pi/2)
        self.assertEqual(before, self.trail.grid.visited)
        self.assertAlmostEqual(self.trail.yaw, math.pi/2)

    def test_forward_preference_changes_only_after_overlap(self):
        args = (120., self.scan, self.pose, BODY, (90.,))
        self.assertEqual(self.trail.suggest(*args)[0], 'forward')
        for step in range(101):
            self.trail.grid.mark(step*.025, 0., 0.)
        self.assertIn(self.trail.suggest(*args)[0], ('left', 'right'))
        history = HeadingHistory()
        history.depart(0., 0., math.pi/2)
        self.assertIsNone(self.trail.suggest(*args, history=history)[0])
        history.moved(.13, 0.)
        self.assertIn(self.trail.suggest(*args, history=history)[0], ('left', 'right'))

    def test_preferences_cannot_override_missing_scan_or_cancel(self):
        nav = LidarNavigator(Supervisor(30, 1., 18., 4, 1.6), BODY,
                             front_deg=7.5, x=.08, y=0.)
        self.assertEqual(nav.step(1., self.scan, start=True, stopped=True), 'ASSESS')
        self.assertEqual(nav.step(1.2, None, stopped=True, preferred='left'), 'HOLD')
        self.assertIsNone(nav.navigator.direction)
        self.assertEqual(nav.step(1.4, None, stopped=True, cancel=True), 'CANCELLED')
        self.assertEqual(nav.step(1.6, None, stopped=True, preferred='left'), 'CANCELLED')
        self.assertIsNone(nav.navigator.direction)

    def test_dropout_under_lag_drains_queue(self):
        trial = run(CASES['galley-a'], seconds=8, seed=73, policy='coverage',
                    stress='combined', delay_aware=True, dropout=range(6, 41))
        self.assertEqual(trial['result']['outcome'], 'FAULT_STOP')
        self.assertFalse(any(trial['trace'][-1]['queued']))
        self.assertIsNone(trial['trace'][-1]['direction'])

    def test_timer_does_not_discard_queued_motion(self):
        trial = run(CASES['galley-a'], seconds=.4, policy='coverage',
                    stress='lag', delay_aware=True)
        self.assertTrue(any(trial['trace'][2]['queued']))
        self.assertEqual(trial['trace'][2]['state'], 'STOPPING')
        self.assertEqual(trial['result']['outcome'], 'TIMEOUT')
        self.assertFalse(any(trial['trace'][-1]['queued']))
