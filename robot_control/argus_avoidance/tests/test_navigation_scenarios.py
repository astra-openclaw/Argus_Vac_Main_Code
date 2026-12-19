"""Offline scenarios: route observations are synthetic, not clearance proofs."""
import unittest

from argus_avoidance.mission_v2 import Supervisor
from argus_avoidance.navigation_v2 import Navigator


class NavigationScenarios(unittest.TestCase):
    def test_detour_and_timer(self):
        # Arbitrary clock units for logic testing, not a robot profile.
        nav = Navigator(Supervisor(10, 4, 20, 3, 3))
        f, l = ('forward',), ('left',)
        trace = [
            (f, dict(start=True, stopped=True), 'ASSESS', None),
            (f, dict(stopped=True), 'EXPLORE', 'forward'),
            (l, {}, 'HOLD', None),
            (l, dict(stopped=True), 'ASSESS', None),
            (l, dict(stopped=True), 'REORIENT', 'left'),
            (l, dict(turn_done=True), 'HOLD', None),
            (f, {}, 'HOLD', None),
            (f, dict(stopped=True), 'ASSESS', None),
            (f, dict(stopped=True), 'EXPLORE', 'forward'),
            (f, dict(progress=True), 'EXPLORE', 'forward'),
            (f, {}, 'STOPPING', None),
            (f, dict(stopped=True), 'TIMEOUT', None),
        ]
        for tick, (routes, flags, expected, direction) in enumerate(trace):
            with self.subTest(tick=tick):
                state = nav.step(tick, scan_id=tick, routes=routes, **flags)
                self.assertEqual((state, nav.direction), (expected, direction))

    def test_no_route_cannot_buy_time_with_spurious_progress(self):
        nav = Navigator(Supervisor(30, 5, 6, 20, 2))
        for tick in range(7):
            state = nav.step(tick, scan_id=tick, stopped=True,
                             start=tick == 0, progress=True)
            self.assertIsNone(nav.direction)
        self.assertEqual(state, 'INCOMPLETE')

    def test_held_start_cannot_restart_after_fault_reset(self):
        nav = Navigator(Supervisor(30, 5, 6, 20, 2))
        def tick(t, **flags):
            return nav.step(t, scan_id=t, stopped=True, **flags)
        self.assertEqual(tick(0, start=True), 'ASSESS')
        self.assertEqual(tick(1, start=True, fault=True), 'FAULT_STOP')
        self.assertEqual(tick(2, start=True, reset=True), 'STOPPED')
        self.assertEqual(tick(3, start=True), 'STOPPED')
        self.assertEqual(tick(4), 'STOPPED')
        self.assertEqual(tick(5, start=True), 'ASSESS')

    def test_standstill_contradicts_claimed_progress(self):
        nav = Navigator(Supervisor(30, 5, 6, 20, 2))
        for t in range(7):
            state = nav.step(t, scan_id=t, stopped=True, start=t == 0,
                             progress=True, routes=('forward',))
        self.assertEqual(state, 'INCOMPLETE')
        self.assertIsNone(nav.direction)
