"""Offline loop recovery regressions. No devices or motor outputs."""
import math
import unittest
from dataclasses import replace
from unittest.mock import patch

from argus_avoidance.closed_loop_v2 import BODY, run
from argus_avoidance.heldout_v2 import CASES
from argus_avoidance.lidar_v2 import LidarNavigator
from argus_avoidance.loops_v22 import AttemptHistory, LoopTrail, approach_reserve
from argus_avoidance.mission_v2 import Supervisor
from argus_avoidance.rooms_v2 import Room, Sensor


class LoopTests(unittest.TestCase):
    def test_counts_reentries_not_samples(self):
        def traverse(steps):
            trail = LoopTrail()
            for sign in (1, -1):
                for i in range(steps):
                    trail.advance(i/steps + (sign < 0), sign/steps, 0.)
                    trail.advance(i/steps + (sign < 0), 0., 0.)
            return trail.grid
        for steps in (64, 128):
            grid = traverse(steps)
            self.assertEqual(grid.entries[(6, 0)], 2)
            self.assertEqual(grid.entries[(19, 0)], 1)
            self.assertGreater(grid.repeats(0., 0., 0.), grid.repeats(0., 0., math.pi/2))

    def test_pivot_and_new_run(self):
        trail = LoopTrail()
        trail.advance(1., .25, 0.)
        before = trail.grid.entries.copy()
        trail.advance(2., 0., math.pi)
        self.assertEqual(before, trail.grid.entries)
        self.assertFalse(LoopTrail().grid.entries)

    def test_target_wraparound_and_anchor_reset(self):
        history = AttemptHistory()
        history.selected(0., 0., 0., math.radians(179))
        heading = math.radians(-179)
        first = history.penalty(0., 0., heading)
        self.assertGreater(first, 0.)
        history.selected(.05, 0., 0., math.radians(179))
        self.assertGreater(history.penalty(.11, 0., heading), first)
        self.assertEqual(history.penalty(.12, 0., heading), 0.)
        self.assertFalse(history.targets)

    def test_repeated_target_is_deprioritized_but_never_vetoed(self):
        room = Room('open', 6., 6., (), (), (3., 3., 0.))
        sweep = Sensor(room, 1, 0.).sweep(room.start, 1, 1.)
        args = (1., sweep, (7.5, .08, 0.), BODY, (90.,))
        trail, history = LoopTrail(), AttemptHistory()
        for _ in range(10):
            history.selected(0., 0., 0., math.pi/2)
        self.assertEqual(len(history.targets), 8)
        bounds = dict(forward=-1., left=.2, right=.2)
        def exits(scan, envelope, *, left_deg, right_deg):
            if left_deg == right_deg == 90.:
                return bounds
            return dict(forward=-1., left=-1., right=-1.)

        with patch('argus_avoidance.coverage_v21.clearance', side_effect=exits):
            self.assertEqual(trail.suggest(*args, history=history)[0], 'right')
            bounds['right'] = -1.
            self.assertEqual(trail.suggest(*args, history=history)[0], 'left')

    def test_reserve_never_relaxes_the_original_limit(self):
        for base in (.115, .163, .31, BODY.horizon):
            self.assertGreaterEqual(approach_reserve(base, BODY.horizon), base)
            self.assertLessEqual(approach_reserve(base, BODY.horizon), BODY.horizon)

    def test_block_then_cancel_clears_direction(self):
        room = Room('open', 6., 6., (), (), (3., 3., 0.))
        sensor = Sensor(room, 1, 0.)
        def sweep(i):
            return sensor.sweep(room.start, i, float(i))
        nav = LidarNavigator(Supervisor(30., 2., 18., 4, 1.6), BODY,
                             front_deg=7.5, x=.08, y=0.)
        nav.step(1., sweep(1), start=True, stopped=True)
        self.assertEqual(nav.step(2., sweep(2), stopped=True, preferred='left'), 'REORIENT')
        blocked = replace(sweep(3), ranges=(.2,)*72)
        self.assertEqual(nav.step(3., blocked, preferred='left'), 'HOLD')
        self.assertIsNone(nav.navigator.direction)
        self.assertEqual(nav.step(4., sweep(4), stopped=True, cancel=True), 'CANCELLED')
        self.assertEqual(nav.step(5., sweep(5), stopped=True, preferred='left'), 'CANCELLED')
        self.assertIsNone(nav.navigator.direction)

    def test_pivots_do_not_extend_progress_deadline(self):
        mission = Supervisor(300., 1., 18., 4, 1.6)
        mission.step(0., start=True, stopped=True)
        for t in range(1, 18):
            self.assertEqual(mission.step(t, progress=False), 'ACTIVE')
        self.assertEqual(mission.step(18., stopped=True), 'INCOMPLETE')

    def test_lagged_dropout_and_timeout_drain_requests(self):
        for duration, dropout, expected in [(.4, (), 'TIMEOUT'),
                                            (8., range(6, 41), 'FAULT_STOP')]:
            trial = run(CASES['galley-a'], seconds=duration, seed=73, policy='loops',
                        stress='combined', delay_aware=True, dropout=dropout)
            self.assertEqual(trial['result']['outcome'], expected)
            self.assertFalse(any(trial['trace'][-1]['queued']))
            self.assertIsNone(trial['trace'][-1]['direction'])
