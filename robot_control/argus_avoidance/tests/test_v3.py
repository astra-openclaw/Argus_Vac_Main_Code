"""V3 simulation and guidance contracts. No device access."""
import math
import unittest
from dataclasses import replace
from unittest.mock import patch

import numpy as np

from argus_avoidance.closed_loop_v2 import BODY, run
from argus_avoidance.heldout_v2 import CASES
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.mapping import Footprint, LocalMap, MID
from argus_avoidance.v3.planner import lanes, plan, shortest_path
from argus_avoidance.v3.pilot import Pilot
from argus_avoidance.pivot_v2 import pivot_gap
from argus_avoidance.clearance_v2 import clearance


class MapTests(unittest.TestCase):
    def setUp(self):
        self.grid = LocalMap(Footprint())
        room = ROOMS['lounge']
        self.sensor = Sensor(room, 1, 0.)
        self.start = room.start
        self.pose = 7.5, .08, 0.

    def test_observed_is_not_covered(self):
        sweep = self.sensor.sweep(self.start, 0, 0.)
        self.assertTrue(self.grid.observe(0., sweep, self.pose))
        self.assertLess(self.grid.evidence.min(), 0)
        self.assertGreater(self.grid.evidence.max(), 0)
        self.assertEqual(self.grid.covered.sum(), 0)
        self.grid.advance(0., math.pi/2)
        self.assertEqual(self.grid.covered.sum(), 0)
        self.grid.advance(.03, 0.)
        self.assertGreater(self.grid.covered.sum(), 0)

    def test_duplicate_old_and_invalid_observations_do_not_update_grid(self):
        s = self.sensor.sweep(self.start, 1, 1.)
        self.assertTrue(self.grid.observe(1., s, self.pose))
        before = self.grid.evidence.copy()
        for bad in (None, s, replace(s, sequence=2),
                    replace(s, sequence=3, ranges=(float('nan'),)*72,
                            started=1.1, finished=1.2)):
            self.assertFalse(self.grid.observe(1.2, bad, self.pose))
        np.testing.assert_array_equal(before, self.grid.evidence)

    def test_scan_registration_can_correct_odom(self):
        for i in range(3):
            self.grid.observe(i, self.sensor.sweep(self.start, i, i), self.pose)
        self.grid.x += .05
        self.grid.observe(3., self.sensor.sweep(self.start, 3, 3.), self.pose)
        self.assertAlmostEqual(self.grid.x, 0.)
        self.assertGreater(self.grid.confidence, .9)

    def test_rejected_pose_cannot_paint_travel(self):
        self.grid.confidence = .2
        self.grid.advance(.03, 0.)
        self.assertFalse(self.grid.covered.any())

    def test_brush_size_is_separate_from_chassis(self):
        self.assertEqual([Footprint(w).pitch for w in (16, 38, 44)], [2, 6, 7])
        self.assertEqual(BODY.half_width, .19)
        with self.assertRaises(ValueError):
            Footprint(100)


class RouteTests(unittest.TestCase):
    def test_alternating_lanes_split_around_island(self):
        free = np.ones((5, 25), bool)
        free[:, 10:14] = False
        segments = list(lanes(free, 2))
        self.assertEqual(len(segments), 6)
        for (x, y), (u, v) in segments:
            self.assertEqual(y, v)
            self.assertTrue(free[y, min(x,u):max(x,u)+1].all())
            self.assertEqual(x < u, y % 4 == 0)

    def test_unknown_partition_and_door(self):
        free = np.ones((6, 10), bool)
        free[:, 4] = False
        goals = np.zeros_like(free)
        goals[1, 8] = True
        self.assertFalse(shortest_path(free, (1, 1), goals))
        free[4, 4] = True
        path = shortest_path(free, (1, 1), goals)
        self.assertIn((4, 4), path)
        self.assertTrue(all(math.dist(a, b) == 1 for a, b in zip(path, path[1:])))

    def test_return_to_unvisited_sliver(self):
        grid = LocalMap(Footprint())
        grid.evidence[MID, MID:MID+14] = -1
        grid.distance = np.full_like(grid.evidence, 30)
        grid.covered[:] = 1
        grid.covered[MID, MID+12] = 0
        route = plan(grid, .34)
        self.assertEqual(route.mode, 'return')
        self.assertEqual(route.cells[-1], (MID+12, MID))

    def test_low_gain_prioritizes_a_patch_over_lanes(self):
        pilot = Pilot(16)
        grid = pilot.grid
        grid.evidence[MID-30:MID+30, MID-30:MID+30] = -1
        grid.distance = np.full_like(grid.evidence, 9)
        self.assertNotEqual(plan(grid, .34).mode, 'return')
        with patch.object(grid, 'observe', return_value=True):
            pilot.observe(0., None, None)
            pilot.observe(59., None, None)
            self.assertFalse(pilot.revisit)
            pilot.observe(60., None, None)
            self.assertTrue(pilot.revisit)
            route = plan(grid, .34, revisit=pilot.revisit)
            self.assertEqual(route.mode, 'return')
            self.assertGreaterEqual(math.dist(route.cells[0], route.cells[-1]), 8)
            grid.covered[MID-5:MID+5, MID-5:MID+5] = 1
            pilot.observe(61., None, None)
            self.assertFalse(pilot.revisit)

    def test_forward_suggestions_require_pivot_reserve(self):
        for room in CASES.values():
            pilot = Pilot(16)
            sweep = Sensor(room, 1, 0.).sweep(room.start, 1, 1.)
            pose = 7.5, .08, 0.
            pilot.observe(1., sweep, pose)
            from argus_avoidance.loops_v22 import AttemptHistory
            side, left, right = pilot.suggest(1., sweep, pose, BODY, (), .20, AttemptHistory())
            scan = sweep.scan(*pose)
            if side:
                self.assertGreater(clearance(scan, BODY, left_deg=left, right_deg=right)[side], 0)
            if side == 'forward':
                self.assertGreater(pivot_gap(scan, BODY, .20), 0)


class V3Tests(unittest.TestCase):
    def test_drift_alignment_uses_only_the_initial_pose(self):
        from argus_avoidance.v3.metrics import localization
        data = dict(result=dict(room='test', seed=1, stress='nominal', elapsed=1), trace=[
            dict(pose=[4., 2., math.pi/2], estimate=[0., 0., 0.], confidence=1.),
            dict(pose=[4., 3., math.pi/2], estimate=[1.2, 0., math.tau], confidence=.9)])
        row = localization(data)
        self.assertAlmostEqual(row['final_position_m'], .2)
        self.assertAlmostEqual(row['p95_yaw_deg'], 0.)
        self.assertAlmostEqual(row['fit_at_worst_position'], .9)

    def test_width_replay_is_nested_and_checks_the_record(self):
        from argus_avoidance.v3.metrics import measurements
        data = run(CASES['alcove-a'], seconds=3, stress='combined',
                   policy='v3', delay_aware=True)
        rows = list(measurements(data))
        self.assertEqual([r['width_cm'] for r in rows], [16, 38, 44])
        self.assertAlmostEqual(rows[0]['reference_pct'], data['result']['coverage_pct'])
        for name in ('reference_pct', 'floor_pct', 'edge_pct', 'wall_pct'):
            values = [r[name] for r in rows]
            self.assertEqual(values, sorted(values))
        data['trace'][2]['pose'][0] += .01
        with self.assertRaises(ValueError):
            list(measurements(data))

    def test_dropout_brakes_and_times_out(self):
        t = run(CASES['office-a'], seconds=8, policy='v3', delay_aware=True,
                stress='combined', dropout=range(7, 41))
        self.assertEqual(t['trace'][7]['state'], 'HOLD')
        self.assertEqual(t['trace'][7]['confidence'], 0.)
        self.assertEqual(t['result']['outcome'], 'FAULT_STOP')
        self.assertFalse(any(t['trace'][-1]['queued']))

    def test_registration_loss_during_turn_and_cancel(self):
        real = LocalMap.match
        def lose(grid, points):
            real(grid, points)
            if 2 <= grid.last_sequence < 6:
                grid.confidence = 0.
        with patch.object(LocalMap, 'match', lose), patch.object(
                Pilot, 'suggest', return_value=('left', 90., 90.)):
            t = run(ROOMS['lounge'], seconds=5, policy='v3', stress='lag', cancel_at=.6)
        self.assertEqual(t['trace'][1]['direction'], 'left')
        self.assertEqual(t['trace'][2]['state'], 'HOLD')
        self.assertTrue(all(q['direction'] is None for q in t['trace'][2:]))
        self.assertEqual(t['result']['outcome'], 'CANCELLED')
        self.assertFalse(any(t['trace'][-1]['queued']))

    def test_steady_confidence_loss_times_out(self):
        def lose(grid, points):
            grid.confidence = 0.
        with patch.object(LocalMap, 'match', lose):
            t = run(ROOMS['lounge'], seconds=4, policy='v3')
        self.assertEqual(t['result']['outcome'], 'FAULT_STOP')

    def test_actual_turn_uses_full_remaining_angle(self):
        calls = []
        def record(scan, body, **kw):
            calls.append(kw)
            return clearance(scan, body, **kw)
        with patch('argus_avoidance.lidar_v2.clearance', side_effect=record), patch.object(
                Pilot, 'suggest', return_value=('left', 90., 90.)):
            t = run(ROOMS['lounge'], seconds=1, policy='v3', stress='lag')
        self.assertEqual(t['trace'][1]['direction'], 'left')
        self.assertEqual(calls[1]['left_deg'], 90.)
        self.assertEqual(calls[2]['left_deg'], 90.)

    def test_v22_defaults_remain_independent(self):
        with patch('argus_avoidance.closed_loop_v2.Pilot', side_effect=AssertionError):
            result = run(ROOMS['doorway'], seconds=1, policy='loops')
        self.assertNotIn('estimate', result['trace'][0])
        self.assertNotIn('minutes', result['result'])
