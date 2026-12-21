"""Offline registration and planning ablations retain navigation safety gates."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from argus_avoidance.closed_loop_v2 import BODY, RankingTracker, RegisteredPilot, run
from argus_avoidance.rooms_v2 import ROOMS
from argus_avoidance.v3.compare import tables, validate
from argus_avoidance.v3.mapping import CELL, MID
from argus_avoidance.v3.pilot import Pilot
from argus_avoidance.v3.registration import WallMap
from argus_avoidance.v3.replay import MINT, Track
from argus_avoidance.v3.tracking import Tracker


class AblationTests(unittest.TestCase):
    def test_only_selected_planning_behavior_changes(self):
        registered = RegisteredPilot(16)
        rank = RankingTracker(16)
        self.assertIsInstance(registered.grid, WallMap)
        self.assertIsInstance(rank.grid, WallMap)
        self.assertIs(RegisteredPilot.guidance, Pilot.guidance)
        self.assertIs(RegisteredPilot.suggest, Pilot.suggest)
        self.assertIs(RankingTracker.guidance, Tracker.guidance)
        self.assertIs(RankingTracker.suggest, Tracker.suggest)
        self.assertIs(RankingTracker.brake, Tracker.brake)
        self.assertIs(RankingTracker.preference, Pilot.preference)
        self.assertEqual(rank.preference(0, 1., 0., 1., True), 0.)
        self.assertGreater(Tracker(16).preference(0, 1., 0., 1., True), 0.)

    def test_initial_loss_and_cancel(self):
        for policy in ('v34', 'v34rank'):
            for cancel, expected in ((None, 'FAULT_STOP'), (0., 'CANCELLED')):
                with self.subTest(policy=policy, cancel=cancel):
                    data = run(ROOMS['doorway'], seconds=2, policy=policy,
                               dropout=(0,), cancel_at=cancel)
                    self.assertEqual(data['result']['outcome'], expected)
                    self.assertEqual(data['result']['duration_s'], 2)
                    self.assertEqual(len(data['trace']), 1)
                    self.assertIsNone(data['trace'][0]['direction'])
                    self.assertFalse(data['trace'][0]['registration_fresh'])

    def test_initial_registration_rejection(self):
        with patch('argus_avoidance.v3.registration.walls', return_value=None):
            for policy in ('v34', 'v34rank'):
                data = run(ROOMS['doorway'], seconds=2, policy=policy)
                self.assertEqual(data['result']['outcome'], 'FAULT_STOP')
                self.assertTrue(data['trace'][0]['ambiguous'])
                self.assertTrue(data['trace'][0]['registration_issue'])
                self.assertIsNone(data['trace'][0]['direction'])

    def test_dropout_holds_and_delayed_stop_drains(self):
        for policy in ('v34', 'v34rank'):
            with self.subTest(policy=policy):
                data = run(ROOMS['doorway'], seconds=8, policy=policy,
                           delay_aware=True, stress='lag', dropout=(7,), cancel_at=1.4)
                trace = data['trace']
                self.assertTrue(any(q['direction'] for q in trace[:7]))
                self.assertFalse(trace[7]['registration_fresh'])
                self.assertFalse(any(q['direction'] for q in trace[7:]))
                self.assertFalse(any(trace[-1]['queued']))
                self.assertEqual(data['result']['outcome'], 'CANCELLED')
                self.assertEqual(data['envelope']['margin'], BODY.margin)

    def test_tracker_forward_veto_survives_ranking_ablation(self):
        def forward(pilot, *args):
            if not pilot.cooldown:
                pilot.commit('lane', tuple((MID, MID+i) for i in range(15)), 0.)
            return 'forward', 90., 90.
        with patch.object(Pilot, 'suggest', forward):
            data = run(ROOMS['doorway'], seconds=2, policy='v34rank', delay_aware=True)
        trace = data['trace']
        self.assertEqual([q['state'] for q in trace[:3]], ['ASSESS', 'HOLD', 'ASSESS'])
        self.assertTrue(trace[1]['pause'])
        self.assertEqual(trace[1]['discard_reasons'], {'forward_veto': 1})
        self.assertFalse(any(q['direction'] for q in trace[:3]))


class DiscardDiagnosticsTests(unittest.TestCase):
    def test_counts_only_abandoned_routes_and_snapshots_reasons(self):
        pilot = RankingTracker(16)
        cells = tuple((MID+i, MID) for i in range(15))
        pilot.discard(0., 'no_clear_exit')
        self.assertEqual(pilot.abandoned, 0)
        pilot.commit('lane', cells, 0.)
        with patch.object(pilot.grid, 'observe', return_value=True):
            pilot.observe(10., None, None)
            self.assertEqual(pilot.discard_reasons, {'stalled': 1})
            first = pilot.diagnostics()
            pilot.commit('lane', cells, 10.)
            pilot.grid.y = 7*CELL
            pilot.observe(11., None, None)
        self.assertEqual(pilot.abandoned, 2)
        self.assertEqual(pilot.discard_reasons, {'stalled': 1, 'deviation': 1})
        self.assertEqual(first['discard_reasons'], {'stalled': 1})


class MatchedTrialTests(unittest.TestCase):
    def test_pairing_uses_budget_instead_of_terminal_time(self):
        ref = run(ROOMS['doorway'], seconds=3, policy='v31', delay_aware=True)
        trial = run(ROOMS['doorway'], seconds=3, policy='v34', delay_aware=True,
                    dropout=range(1, 16))
        self.assertEqual(trial['result']['outcome'], 'FAULT_STOP')
        self.assertLess(trial['result']['elapsed'], ref['result']['elapsed'])
        validate(trial, ref)
        trial['result']['duration_s'] = 2
        with self.assertRaises(ValueError):
            validate(trial, ref)

    def test_wide_demo_must_match_and_cannot_enter_standard_score(self):
        ref = run(ROOMS['doorway'], seconds=1, policy='v31', width_cm=38, delay_aware=True)
        trial = run(ROOMS['doorway'], seconds=1, policy='v34', width_cm=38, delay_aware=True)
        validate(trial, ref, benchmark=False)
        with self.assertRaises(ValueError):
            validate(trial, ref)
        trial['result']['planner_width_cm'] = 16
        with self.assertRaises(ValueError):
            validate(trial, ref, benchmark=False)

    def test_video_shades_only_scored_cells(self):
        track = Track.__new__(Track)
        track.color, track.peak = MINT, None
        track.trace = [dict(t=0., pose=(0., 0., 0.), state='ASSESS')]
        track.first = np.array([[0., 0.], [np.inf, np.inf]])
        track.areas = dict(reference=np.array([[True, False], [True, True]]),
                           floor=np.ones((2, 2), dtype=bool))
        frame = np.zeros((900, 1600, 3), dtype=np.uint8)
        track.frame(frame, 0, 'V3.4', 0.)
        # Both bottom cells were hit. Only the left cell is in the reference.
        np.testing.assert_array_equal(frame[547, 112], (np.array(MINT)*.68).astype('uint8'))
        np.testing.assert_array_equal(frame[547, 337], frame[322, 337])

    def test_contact_preserves_last_recorded_route_counters(self):
        data = run(ROOMS['doorway'], seconds=1, policy='v34rank', delay_aware=True)
        data['trace'][-1].update(abandoned=1, discard_reasons={'stalled': 1})
        data['trace'].append(dict(state='CONTACT', clearance=0.))
        data['result'].update(outcome='CONTACT', min_clearance_m=0.)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'failure.json'
            path.write_text(json.dumps(data), encoding='utf8')
            result = tables({'v34rank': [path]}, 1)
        row, = result['trials']
        self.assertEqual((row['contacts'], row['abandoned'], row['stalled']), (1, 1, 1))
        self.assertEqual(result['widths'], [])


if __name__ == '__main__':
    unittest.main()
