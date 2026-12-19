"""Offline contracts for recent travel and verified LiDAR route preferences."""
import math
import unittest

from argus_avoidance.recent_v2 import Trail
from tests.test_lidar_v2 import make, sample


class TrailTests(unittest.TestCase):
    def test_no_directional_bias_at_rest_or_after_turning_in_place(self):
        trail = Trail()
        for now in range(4):
            if now:
                trail.advance(now, 0., math.pi / 4)
            reference = trail.penalty(now, 0.)
            self.assertGreaterEqual(reference, 0.)
            for angle in (math.pi / 2, math.pi, -math.pi / 2):
                self.assertAlmostEqual(trail.penalty(now, angle), reference)

    def test_straight_travel_penalizes_return_then_expires_without_motion(self):
        trail = Trail()
        for now in range(1, 11):
            trail.advance(now, .1, 0.)
        forward = trail.penalty(10, 0.)
        self.assertGreaterEqual(forward, 0.)
        self.assertGreater(trail.penalty(10, math.pi), forward)
        self.assertEqual(trail.penalty(101, math.pi), 0.)
        self.assertEqual(trail.penalty(101, 0.), 0.)

    def test_relative_bearings_follow_accumulated_yaw(self):
        trail = Trail()
        for now in range(1, 11):
            trail.advance(now, .1, 0.)
        for now in (11, 12):
            trail.advance(now, 0., math.pi / 4)
        # Facing north after travelling east: the return path is on the left.
        self.assertGreater(trail.penalty(12, math.pi / 2),
                           trail.penalty(12, -math.pi / 2))

    def test_translation_uses_midpoint_not_start_or_end_heading(self):
        trail = Trail()
        # Alternate headings 0 and 120 degrees. Every displacement is at
        # 60 degrees, and the final heading is zero, so return is at -120.
        turn = 2 * math.pi / 3
        for now in range(1, 11):
            trail.advance(now, .1, turn if now % 2 else -turn)
        back = trail.penalty(10, -turn)
        for other in (math.pi, -math.pi / 3):
            self.assertGreater(back, trail.penalty(10, other))


class PreferredRouteTests(unittest.TestCase):
    def armed(self):
        nav = make()
        self.assertEqual(nav.step(1, sample(1), start=True, stopped=True), 'ASSESS')
        return nav

    def test_clear_scan_allows_preference_or_default(self):
        for preferred in (None, 'left', 'right'):
            with self.subTest(preferred=preferred):
                nav = self.armed()
                state = nav.step(2, sample(2), stopped=True, preferred=preferred)
                self.assertEqual(state, 'REORIENT' if preferred else 'EXPLORE')
                self.assertIn(preferred or 'forward', nav.observation.routes)
                self.assertEqual(nav.navigator.direction, preferred or 'forward')

    def test_blocked_preference_cannot_create_clearance(self):
        for preferred in ('forward', 'right'):
            with self.subTest(preferred=preferred):
                nav = self.armed()
                state = nav.step(2, sample(2, 0, 18), stopped=True,
                                 preferred=preferred)
                self.assertEqual(nav.observation.routes, ('left',))
                self.assertEqual(state, 'REORIENT')
                self.assertEqual(nav.navigator.direction, 'left')

    def test_no_verified_exit_still_requires_recovery(self):
        nav = self.armed()
        state = nav.step(2, sample(2, 0, 18, 54), stopped=True, preferred='left')
        self.assertFalse(nav.observation.routes)
        self.assertEqual(state, 'RECOVER')
        self.assertIsNone(nav.navigator.direction)

    def test_replayed_scan_with_preference_withdraws_motion(self):
        nav = self.armed()
        scan = sample(2)
        self.assertEqual(nav.step(2, scan, stopped=True), 'EXPLORE')
        self.assertEqual(nav.step(2.01, scan, preferred='forward'), 'HOLD')
        self.assertIsNone(nav.navigator.direction)
        self.assertEqual(nav.step(2.02, scan, stopped=True, preferred='left'), 'HOLD')
        self.assertIsNone(nav.navigator.direction)

    def test_fault_beats_verified_preference(self):
        nav = self.armed()
        state = nav.step(2, sample(2), stopped=True, preferred='right', fault=True)
        self.assertEqual(state, 'FAULT_STOP')
        self.assertIsNone(nav.navigator.direction)


class AdaptiveExitTests(unittest.TestCase):
    def test_diagonal_when_quarter_turns_blocked(self):
        nav = make(x=0)
        sweep = sample(1, 0, 18, 54)
        direction, left, right = Trail().suggest(1, sweep, nav.pose, nav.envelope, (90,45))
        self.assertIn(direction, ('left', 'right'))
        self.assertEqual((left, right), (45,45))

    def test_no_exit_is_not_permission_to_turn(self):
        nav = make()
        sweep = sample(1, *range(72))
        direction, _, _ = Trail().suggest(1, sweep, nav.pose, nav.envelope, (90,45))
        self.assertIsNone(direction)
