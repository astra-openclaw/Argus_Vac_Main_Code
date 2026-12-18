"""Offline contract tests for navigation decisions and mission arbitration."""

import unittest
from unittest.mock import patch

from argus_avoidance.mission_v2 import Supervisor
from argus_avoidance.navigation_v2 import Navigator


FORWARD = ('forward',)
ALL = ('forward', 'left', 'right')


class NavigationTests(unittest.TestCase):
    def make_nav(self, **overrides):
        limits = dict(duration=100, sensor_timeout=10, progress_timeout=50,
                      retry_limit=3, stop_timeout=10)
        limits.update(overrides)
        self.supervisor = Supervisor(**limits)
        self.nav = Navigator(self.supervisor)
        self.assertIsNone(self.nav.direction)

    def tick(self, now, expected, direction=None, **inputs):
        self.assertEqual(self.nav.step(now, **inputs), expected)
        self.assertEqual(self.nav.direction, direction)

    def start(self, **limits):
        self.make_nav(**limits)
        self.tick(0, 'ASSESS', scan_id=0, start=True, stopped=True)

    def test_only_fresh_stopped_explicit_start_arms(self):
        for inputs in ({}, dict(scan_id=None), dict(scan_id=-1),
                       dict(scan_id=True), dict(scan_id=1.0), dict(scan_id='1'),
                       dict(scan_id=0, routes=None), dict(scan_id=0, routes='left'),
                       dict(scan_id=0, routes=['forward']),
                       dict(scan_id=0, routes=('forward', 'back')),
                       dict(scan_id=0, routes=([],))):
            with self.subTest(inputs=inputs):
                self.make_nav()
                self.tick(0, 'STOPPED', start=True, stopped=True, **inputs)
                self.assertEqual(self.supervisor.state, 'STOPPED')
        self.make_nav()
        self.tick(0, 'STOPPED', start=True, scan_id=0, routes=ALL)
        self.tick(1, 'STOPPED', stopped=True, scan_id=1, routes=ALL)
        self.tick(2, 'ASSESS', stopped=True, start=True, scan_id=2, routes=ALL)

    def test_assess_requires_fresh_scan_and_stop(self):
        self.start()
        self.tick(1, 'HOLD', stopped=True, scan_id=0, routes=ALL)
        self.tick(2, 'ASSESS', stopped=True, scan_id=1, routes=ALL)
        self.tick(3, 'HOLD', scan_id=2, routes=ALL)
        self.tick(4, 'HOLD', scan_id=3, routes=ALL)
        self.tick(5, 'ASSESS', stopped=True, scan_id=4, routes=ALL)
        self.tick(6, 'EXPLORE', 'forward', stopped=True, scan_id=5, routes=ALL)

    def test_order_selects_route_but_does_not_redirect_motion(self):
        for routes, state in ((ALL, 'EXPLORE'),
                              (('left', 'right', 'forward'), 'REORIENT'),
                              (('right', 'forward', 'left'), 'REORIENT')):
            with self.subTest(routes=routes):
                self.start()
                self.tick(1, state, routes[0], stopped=True, scan_id=1, routes=routes)
                self.tick(2, state, routes[0], scan_id=2, routes=routes[::-1])
                self.tick(3, 'HOLD', scan_id=3, routes=routes[1:])
                self.tick(4, 'HOLD', scan_id=4, routes=routes)
                self.tick(5, 'ASSESS', stopped=True, scan_id=5, routes=routes)
                alternative = routes[1]
                next_state = 'EXPLORE' if alternative == 'forward' else 'REORIENT'
                self.tick(6, next_state, alternative, stopped=True, scan_id=6,
                          routes=routes)

    def test_failed_direction_is_a_preference_not_a_ban(self):
        self.start()
        self.tick(1, 'EXPLORE', 'forward', scan_id=1, stopped=True, routes=ALL)
        self.tick(2, 'HOLD', scan_id=2)
        self.tick(3, 'ASSESS', scan_id=3, stopped=True)
        self.tick(4, 'EXPLORE', 'forward', scan_id=4, stopped=True, routes=FORWARD)

    def test_successful_turn_stops_then_clears_failure_preference(self):
        self.start()
        self.tick(1, 'EXPLORE', 'forward', scan_id=1, stopped=True, routes=ALL)
        self.tick(2, 'HOLD', scan_id=2, routes=('left',))
        self.tick(3, 'ASSESS', stopped=True, scan_id=3, routes=ALL)
        self.tick(4, 'REORIENT', 'left', stopped=True, scan_id=4, routes=ALL)
        self.tick(5, 'HOLD', turn_done=True, scan_id=5, routes=ALL)
        self.tick(6, 'HOLD', scan_id=6, routes=ALL)
        self.tick(7, 'ASSESS', stopped=True, scan_id=7, routes=ALL)
        self.tick(8, 'EXPLORE', 'forward', stopped=True, scan_id=8, routes=ALL)

    def test_stale_or_malformed_observation_withdraws_direction_immediately(self):
        for route in ('forward', 'right'):
            for bad in ({}, dict(scan_id=8), dict(scan_id=7), dict(scan_id=9.0),
                        dict(scan_id=9, routes=ALL + ('unknown',))):
                with self.subTest(route=route, bad=bad):
                    self.start()
                    state = 'EXPLORE' if route == 'forward' else 'REORIENT'
                    self.tick(1, state, route, stopped=True, scan_id=8, routes=(route,))
                    self.tick(2, 'HOLD', **dict({'routes': ALL}, **bad))
                    self.tick(3, 'HOLD', stopped=True, scan_id=8, routes=ALL)
                    self.tick(4, 'ASSESS', stopped=True, scan_id=10, routes=ALL)

    def test_recovery_charges_once_per_entry_and_waiting_is_not_progress(self):
        self.start(retry_limit=2)
        self.tick(1, 'RECOVER', stopped=True, scan_id=1, progress=True)
        self.tick(2, 'HOLD', stopped=True, scan_id=2, progress=True, routes=ALL)
        self.tick(3, 'ASSESS', stopped=True, scan_id=3, progress=True, routes=ALL)
        self.tick(4, 'INCOMPLETE', stopped=True, scan_id=4, progress=True)

    def test_verified_translation_restores_retry_budget(self):
        self.start(retry_limit=2)
        self.tick(1, 'RECOVER', stopped=True, scan_id=1)
        self.tick(2, 'HOLD', stopped=True, scan_id=2)
        self.tick(3, 'ASSESS', stopped=True, scan_id=3)
        self.tick(4, 'EXPLORE', 'forward', stopped=True, scan_id=4, routes=ALL)
        self.tick(5, 'EXPLORE', 'forward', scan_id=5, progress=True, routes=ALL)
        self.tick(6, 'HOLD', scan_id=6)
        self.tick(7, 'ASSESS', stopped=True, scan_id=7)
        self.tick(8, 'RECOVER', stopped=True, scan_id=8)

    def test_turn_and_waiting_do_not_extend_translation_deadline(self):
        self.start(progress_timeout=4)
        self.tick(1, 'REORIENT', 'right', stopped=True, scan_id=1, routes=('right',))
        self.tick(2, 'HOLD', scan_id=2, turn_done=True, progress=True, routes=ALL)
        self.tick(3, 'ASSESS', stopped=True, scan_id=3, progress=True, routes=ALL)
        self.tick(4, 'INCOMPLETE', stopped=True, scan_id=4, routes=ALL)

    def test_sensor_deadline_beats_fresh_recovery_and_fault_reset_needs_fresh(self):
        self.start(sensor_timeout=2)
        self.tick(1, 'EXPLORE', 'forward', stopped=True, scan_id=1, routes=ALL)
        self.tick(2, 'HOLD')
        self.tick(3, 'HOLD', stopped=True, scan_id=1, routes=ALL)
        self.tick(4, 'FAULT_STOP', stopped=True, scan_id=2, routes=ALL)
        self.tick(5, 'FAULT_STOP', stopped=True, reset=True)
        self.tick(6, 'STOPPED', stopped=True, reset=True, scan_id=3)
        self.tick(7, 'STOPPED', stopped=True, scan_id=4, routes=ALL)

    def test_loss_of_clearance_starts_supervised_stop_deadline(self):
        self.start(stop_timeout=2)
        self.tick(1, 'EXPLORE', 'forward', stopped=True, scan_id=1, routes=ALL)
        self.tick(2, 'HOLD', scan_id=2, routes=('left',))
        self.tick(3, 'HOLD', scan_id=3, routes=ALL)
        self.tick(4, 'FAULT_STOP', scan_id=4, stopped=True, routes=ALL)

    def test_supervisor_overrides_motion_and_reset_is_not_restart(self):
        for event, outcome in ((dict(cancel=True), 'CANCELLED'),
                               (dict(complete=True), 'COMPLETE'),
                               ({}, 'TIMEOUT')):
            with self.subTest(outcome=outcome):
                self.start(duration=2 if not event else 100)
                self.tick(1, 'REORIENT', 'left', stopped=True, scan_id=1,
                          routes=('left',))
                self.tick(2, 'STOPPING', scan_id=2, routes=ALL, turn_done=True, **event)
                self.tick(3, 'STOPPING', scan_id=3, routes=ALL)
                self.tick(4, outcome, stopped=True, scan_id=4, routes=ALL)
                self.tick(5, outcome, stopped=True, start=True, scan_id=5, routes=ALL)
                self.tick(6, 'STOPPED', stopped=True, reset=True, start=True, scan_id=6)
                self.tick(7, 'STOPPED', stopped=True, scan_id=7, routes=ALL)
                self.tick(8, 'ASSESS', stopped=True, start=True, scan_id=8, routes=ALL)

    def test_exactly_one_supervisor_call_per_tick_even_on_fault_and_stale_data(self):
        self.make_nav()
        with patch.object(self.supervisor, 'step', wraps=self.supervisor.step) as step:
            self.tick(0, 'ASSESS', start=True, stopped=True, scan_id=0)
            self.tick(1, 'EXPLORE', 'forward', stopped=True, scan_id=1, routes=ALL)
            self.tick(2, 'HOLD')
            self.tick(3, 'ASSESS', stopped=True, scan_id=2)
            self.tick(4, 'RECOVER', stopped=True, scan_id=3)
            self.tick(5, 'FAULT_STOP', fault=True, stopped=True, scan_id=4)
            self.tick(6, 'FAULT_STOP', start=True, stopped=True, scan_id=5)
            self.assertEqual([call.args[0] if call.args else call.kwargs['now']
                              for call in step.call_args_list], list(range(7)))
