"""V3.1 contracts. All scans and actions here are synthetic."""
import math
import unittest
from unittest.mock import patch

import numpy as np

from argus_avoidance.closed_loop_v2 import BODY, run
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.compare import validate
from argus_avoidance.v3.experiments import NEW_ROOMS
from argus_avoidance.v3.mapping import CELL, MID, Footprint
from argus_avoidance.v3.metrics import localization, measurements
from argus_avoidance.v3.pilot import Pilot
from argus_avoidance.v3.registration import WallMap, correction
from argus_avoidance.v3.tracking import Tracker, patches

POSE = 7.5, .08, 0.


class RegistrationTests(unittest.TestCase):
    def setUp(self):
        self.grid = WallMap(Footprint())
        self.room = NEW_ROOMS['pocket']
        self.sensor = Sensor(self.room, 97, .005)
        self.assertTrue(self.observe(0))

    def observe(self, i):
        return self.grid.observe(i, self.sensor.sweep(self.room.start, i, i), POSE)

    def test_pocket_known_pose_error(self):
        initial = self.grid.yaw
        self.grid.x, self.grid.y = .05, -.04
        self.grid.yaw += math.radians(2.)
        self.assertTrue(self.observe(1))
        self.assertLess(math.hypot(self.grid.x, self.grid.y), .02)
        self.assertLess(abs(self.grid.yaw-initial), math.radians(1.))

    def test_parallel_aliases_and_no_match(self):
        self.assertIsNone(correction([.95, 1.05], [(1., 20)], 0.))
        self.assertIsNone(correction([1.], [(2., 30)], 0.))
        self.assertAlmostEqual(correction([1.], [(.95, 10)], 0.), .05)

    def test_occluded_bank_freezes_both_axes_and_map(self):
        g = self.grid
        before = g.x, g.y, g.yaw
        image = g.evidence.copy()
        with patch('argus_avoidance.v3.registration.walls',
                   return_value=(g.yaw+.01, [[(g.anchors[0][0]-.03, 12)], []])):
            self.assertFalse(self.observe(1))
        self.assertTrue(g.ambiguous)
        self.assertEqual(g.confidence, 0.)
        self.assertEqual(before, (g.x, g.y, g.yaw))
        np.testing.assert_array_equal(image, g.evidence)
        g.advance(.02, 0.)
        self.assertFalse(g.covered.any())
        self.assertTrue(self.observe(2))


class WaypointTests(unittest.TestCase):
    def test_connected_patch_must_be_reachable(self):
        free = np.ones((12, 22), bool)
        free[:, 10] = False
        fresh = np.zeros_like(free)
        fresh[:, 11:] = True
        fresh[2, 2] = True
        self.assertEqual(patches(free, fresh, (1, 1)), ())
        fresh[5:9, 4:8] = True
        path = patches(free, fresh, (1, 1))
        self.assertEqual(path[-1], (4, 5))

    def test_progress_and_arrival_require_axle_position(self):
        pilot = Tracker(16)
        pilot.commit('lane', tuple((MID+i, MID) for i in range(15)), 0.)
        with patch.object(pilot.grid, 'observe', return_value=True):
            pilot.grid.x = 5*CELL
            pilot.observe(1., None, None)
            self.assertEqual(pilot.path.cells[0], (MID+5, MID))
            self.assertEqual(pilot.arrivals, 0)
            pilot.grid.x = 13*CELL
            pilot.observe(3., None, None)
            self.assertEqual(pilot.arrivals, 1)
            self.assertTrue(pilot.brake(.15))
            self.assertFalse(pilot.diagnostics()['route'])

    def test_hold_does_not_renew_stalled_target(self):
        pilot = Tracker(16)
        cells = tuple((MID+i, MID) for i in range(15))
        pilot.commit('lane', cells, 0.)
        with patch.object(pilot.grid, 'observe', side_effect=[False, True]):
            pilot.observe(5., None, None)
            self.assertFalse(pilot.diagnostics()['route'])
            pilot.observe(10., None, None)
        self.assertEqual(pilot.abandoned, 1)
        self.assertEqual(pilot.cooldown[cells[-1]], 55.)
        self.assertEqual(pilot.arrivals, 0)

    def test_forward_at_a_bend_requires_fresh_assessment(self):
        def forward(pilot, *args):
            if not pilot.cooldown:
                pilot.commit('lane', tuple((MID, MID+i) for i in range(15)), 0.)
            return 'forward', 90., 90.
        with patch.object(Pilot, 'suggest', forward):
            data = run(ROOMS['doorway'], policy='v31', seconds=2, delay_aware=True)
        trace = data['trace']
        self.assertEqual([q['state'] for q in trace[:3]], ['ASSESS', 'HOLD', 'ASSESS'])
        self.assertFalse(trace[1]['route'])
        self.assertTrue(all(q['direction'] is None for q in trace[:3]))
        self.assertEqual(trace[3]['direction'], 'forward')

    def test_persistent_veto_does_not_reset_progress_deadline(self):
        def stuck(pilot, *args):
            pilot.reassess = True
            return None, 1., 1.
        with patch.object(Tracker, 'suggest', stuck):
            data = run(ROOMS['doorway'], policy='v31', seconds=25)
        self.assertEqual(data['result']['outcome'], 'INCOMPLETE')
        self.assertEqual(data['result']['elapsed'], 18.)
        self.assertFalse(any(q['direction'] for q in data['trace']))


class TrialTests(unittest.TestCase):
    def test_comparison_rejects_a_different_initial_sweep_or_planner_strip(self):
        a = run(ROOMS['doorway'], seconds=1, policy='v3', delay_aware=True)
        b = run(ROOMS['doorway'], seconds=1, policy='v31', delay_aware=True)
        validate(b, a)
        b['result']['planner_width_cm'] = 44
        with self.assertRaises(ValueError):
            validate(b, a)
        b['result']['planner_width_cm'] = 16
        b['trace'][0]['ranges'][0] += .001
        with self.assertRaises(ValueError):
            validate(b, a)

    def test_start_cancel_and_initial_loss(self):
        for cancel, expected in [(0., 'CANCELLED'), (None, 'FAULT_STOP')]:
            t = run(ROOMS['doorway'], seconds=2, policy='v31', dropout=(0,), cancel_at=cancel)
            self.assertEqual(t['result']['outcome'], expected)
            self.assertEqual(len(t['trace']), 1)
            self.assertIsNone(t['trace'][0]['direction'])

    def test_cancel_drains_delayed_queue(self):
        t = run(ROOMS['doorway'], seconds=8, policy='v31', stress='lag',
                delay_aware=True, cancel_at=1.4, dropout=(7,))
        self.assertEqual(t['result']['outcome'], 'CANCELLED')
        self.assertTrue(any(q['direction'] for q in t['trace'][:7]))
        self.assertFalse(any(q['direction'] for q in t['trace'][7:]))
        self.assertFalse(any(t['trace'][-1]['queued']))

    def test_pocket_spot_check(self):
        t = run(NEW_ROOMS['pocket'], seconds=20, seed=97, policy='v31', delay_aware=True)
        self.assertEqual(t['result']['outcome'], 'TIMEOUT')
        errors = localization(t)
        self.assertLess(errors['max_position_m'], .05)
        self.assertLess(errors['max_yaw_deg'], 2.)
        self.assertEqual([row['width_cm'] for row in measurements(t)], [16, 38, 44])
        self.assertEqual(t['envelope']['half_width'], BODY.half_width)
        self.assertTrue(all(q['direction'] in (None, 'forward', 'left', 'right')
                            for q in t['trace']))
