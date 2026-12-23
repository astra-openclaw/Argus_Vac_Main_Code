"""Contract checks independent of the held-out room scores."""
from math import pi
from unittest.mock import patch
import unittest

import numpy as np

from argus_avoidance.closed_loop_v2 import BODY
from argus_avoidance.loops_v22 import AttemptHistory
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.corner_metrics import confined, corner_stats, turn_episodes
from argus_avoidance.v3.escape import EscapePilot, exit_reserve
from argus_avoidance.v3.mapping import MID
from argus_avoidance.v3.pilot import Pilot
from argus_avoidance.v3.planner import plan
from argus_avoidance.pivot_v2 import pivot_gap


class EscapeTests(unittest.TestCase):
    def setUp(self):
        self.pilot = EscapePilot(16)
        self.room = ROOMS['doorway']
        self.sweep = Sensor(self.room, 2, 0.).sweep(self.room.start, 0, 0.)
        self.pose = (7.5, .08, 0.)
        self.scan = self.sweep.scan(*self.pose)

    def test_exit_projection_rotates_sensor_origin_and_rays(self):
        self.assertEqual(exit_reserve(self.scan, 0., BODY, .18),
                         pivot_gap(self.scan, BODY, .18))
        with patch('argus_avoidance.v3.escape.pivot_gap', return_value=.12) as check:
            exit_reserve(self.scan, pi/2, BODY, .18)
            aligned = check.call_args.args[0]
            self.assertAlmostEqual(aligned.sensor_x, 0.)
            self.assertAlmostEqual(aligned.sensor_y, -.08)
            self.assertAlmostEqual(aligned.sensor_yaw, self.scan.sensor_yaw-pi/2)
            self.assertEqual(aligned.ranges, self.scan.ranges)

    def test_braking_allowance_never_required_to_leave_rest(self):
        with patch('argus_avoidance.v3.escape.pivot_gap', side_effect=[.01, -.01]):
            self.assertTrue(self.pilot.approach(self.scan, BODY, .18, .16))
            self.assertFalse(self.pilot.approach(self.scan, BODY, .18, 0.))

    def test_turn_only_fails_after_reassessment_cannot_continue(self):
        pilot = self.pilot
        pilot.fresh = True
        pilot.started(0., pi/2)
        with patch.object(Pilot, 'suggest', return_value=('forward', 90, 90)):
            pilot.suggest(2., self.sweep, self.pose, BODY, (), .18, AttemptHistory())
        self.assertFalse(pilot.failures)
        with patch.object(Pilot, 'suggest', return_value=('left', 90, 90)):
            pilot.suggest(3., self.sweep, self.pose, BODY, (), .18, AttemptHistory())
        self.assertEqual(len(pilot.failures), 1)
        pilot.started(3., pi)
        with patch.object(Pilot, 'suggest', return_value=('right', 60, 60)):
            pilot.suggest(5., self.sweep, self.pose, BODY, (), .18, AttemptHistory())
        self.assertEqual(set(pilot.extra_probes()), set(range(-180, 181, 15)))
        with patch.object(pilot.grid, 'observe', return_value=True):
            pilot.grid.x = .09
            pilot.observe(6., None, None)
            self.assertTrue(pilot.diagnostics()['escape'])
            pilot.grid.x = .12
            pilot.observe(7., None, None)
            self.assertFalse(pilot.diagnostics()['escape'])

    def test_fresh_alternative_beats_repeated_exit_and_reserve_veto(self):
        pilot = self.pilot
        pilot.failures.extend([(pi/2, pi/2), (pi, pi)])
        with patch('argus_avoidance.v3.escape.exit_reserve', return_value=.1), \
                patch('argus_avoidance.v3.pilot.clearance', return_value={'left': .1, 'right': .1}):
            result = pilot.choose([(100., 90), (0., -45)], self.scan, BODY, .18, None)
            self.assertEqual(result, ('right', 45, 45))
        with patch('argus_avoidance.v3.escape.exit_reserve', return_value=0.):
            self.assertIsNone(pilot.choose([(3., 90)], self.scan, BODY, .18, None)[0])

    def test_cooled_goals_are_traversable(self):
        g = self.pilot.grid
        g.distance = np.zeros_like(g.covered, dtype=float)
        g.distance[MID, MID:MID+25] = 12.
        g.evidence[MID, MID:MID+25] = -1
        mask = np.ones_like(g.covered, dtype=bool)
        mask[MID, MID+20] = False
        route = plan(g, .33, revisit=True, excluded=mask)
        self.assertEqual(route.cells[-1], (MID+20, MID))
        self.assertIn((MID+8, MID), route.cells)

    def test_repeated_goal_free_turns_exclude_sites(self):
        pilot = self.pilot
        pilot.fresh = True
        for t, x in [(0., 0.), (7., .35), (14., 0.)]:
            pilot.grid.x = x
            pilot.started(t, pi)
        pilot.grid.x = .35
        with patch.object(Pilot, 'suggest', return_value=('left', 180., 180.)):
            pilot.suggest(21., self.sweep, self.pose, BODY, (), .18, AttemptHistory())
        self.assertTrue(pilot.cooling)
        self.assertTrue(pilot.loop.excluded(21., pilot.grid.covered.shape)[MID, MID])


class ScoringTests(unittest.TestCase):
    @staticmethod
    def trace(xs):
        return [dict(t=float(i), pose=(x, 0., 0.),
                     state='REORIENT' if i in (0, 1, 3, 6) else 'HOLD')
                for i, x in enumerate(xs)]

    def test_one_turn_edge_per_attempt_and_terminal_inclusion(self):
        trace = self.trace([0.]*9)
        self.assertEqual(list(turn_episodes(trace)), [(0., 8., 3, False)])
        self.assertEqual(corner_stats(trace)['long_spins'], 1)
        trace[-1]['pose'] = (.12, 0., 0.)
        self.assertEqual(list(turn_episodes(trace)), [(0., 8., 3, True)])

    def test_shuttle_can_remain_confined_without_spinning(self):
        trace = self.trace([0., .35]*8+[.8, 1.6])
        self.assertEqual(confined(trace), (0., 15.))
        self.assertEqual(corner_stats(trace)['long_spins'], 0)
