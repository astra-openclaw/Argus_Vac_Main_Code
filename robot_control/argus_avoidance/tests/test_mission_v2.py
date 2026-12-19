"""Offline mission supervisor contract. ACTIVE is not permission to move."""

import math
import unittest

from argus_avoidance.mission_v2 import Supervisor


def supervisor(**overrides):
    limits = dict(duration=30, sensor_timeout=4, progress_timeout=10,
                  retry_limit=2, stop_timeout=3)
    limits.update(overrides)
    return Supervisor(**limits)


class TestSupervisor(unittest.TestCase):
    def started(self, **limits):
        mission = supervisor(**limits)
        self.assertEqual(mission.step(100, start=True, stopped=True), "ACTIVE")
        return mission

    def test_required_limits(self):
        with self.assertRaises(TypeError):
            Supervisor()
        for field in ("duration", "sensor_timeout", "progress_timeout", "stop_timeout"):
            for value in (0, -1, math.nan, math.inf, -math.inf, True):
                with self.subTest(field=field, value=value):
                    with self.assertRaises((TypeError, ValueError)):
                        supervisor(**{field: value})
        for value in (0, -1, 1.5, 2.0, True, math.inf, math.nan):
            with self.subTest(retry_limit=value):
                with self.assertRaises((TypeError, ValueError)):
                    supervisor(retry_limit=value)

    def test_only_explicit_fresh_stopped_start_sets_clock(self):
        m = supervisor(duration=2.5)
        self.assertEqual(m.step(0), "STOPPED")
        self.assertEqual(m.step(1, start=True), "STOPPED")
        self.assertEqual(m.step(2, start=True, stopped=True, fresh=False), "STOPPED")
        self.assertEqual(m.step(100, stopped=True), "STOPPED")
        self.assertEqual(m.step(101, start=True, stopped=True), "ACTIVE")
        self.assertEqual(m.step(103, progress=True), "ACTIVE")
        self.assertEqual(m.step(103.5, stopped=True), "TIMEOUT")

    def test_bad_clock_latches_fault(self):
        for now in (99, math.nan, math.inf, -math.inf):
            with self.subTest(now=now):
                m = self.started()
                self.assertEqual(m.step(now, cancel=True, stopped=True), "FAULT_STOP")
                self.assertEqual(m.step(101, stopped=True), "FAULT_STOP")

    def test_fault_requires_clear_fresh_stopped_reset_then_new_start(self):
        m = supervisor()
        self.assertEqual(m.step(0, fault=True), "FAULT_STOP")
        self.assertEqual(m.step(1, fault=True, stopped=True, reset=True), "FAULT_STOP")
        self.assertEqual(m.step(2, fresh=False, stopped=True, reset=True), "FAULT_STOP")
        self.assertEqual(m.step(3, reset=True), "FAULT_STOP")
        self.assertEqual(m.step(4, stopped=True, start=True), "FAULT_STOP")
        self.assertEqual(m.step(5, stopped=True, reset=True), "STOPPED")
        self.assertEqual(m.step(6, stopped=True), "STOPPED")
        self.assertEqual(m.step(7, stopped=True, start=True), "ACTIVE")

    def test_hold_needs_both_fresh_and_stopped(self):
        m = self.started()
        self.assertEqual(m.step(101, fresh=False), "HOLD")
        self.assertEqual(m.step(101.5, stopped=True, fresh=False), "HOLD")
        self.assertEqual(m.step(102), "HOLD")
        self.assertEqual(m.step(102.5, stopped=True), "ACTIVE")

    def test_sensor_deadline_wins_even_on_recovery(self):
        for fresh in (False, True):
            with self.subTest(fresh=fresh):
                m = self.started(duration=5, stop_timeout=8)
                self.assertEqual(m.step(101, fresh=False, stopped=True), "HOLD")
                self.assertEqual(m.step(104.5, fresh=False, stopped=True), "HOLD")
                self.assertEqual(m.step(105, fresh=fresh, stopped=True, cancel=True),
                                 "FAULT_STOP")
                self.assertEqual(m.step(106, stopped=True), "FAULT_STOP")

    def test_stale_scan_does_not_mask_cancel_or_mission_deadline(self):
        for cancel, result in ((True, "CANCELLED"), (False, "TIMEOUT")):
            with self.subTest(cancel=cancel):
                m = self.started(duration=3)
                self.assertEqual(m.step(101, fresh=False), "HOLD")
                self.assertEqual(m.step(103, fresh=False, cancel=cancel), "STOPPING")
                self.assertEqual(m.step(103.5, stopped=True), result)

    def test_simultaneous_causes_in_priority_order(self):
        # No progress is due in every case. Completion is externally validated.
        for duration, flags, outcome in (
            (10, dict(fault=True, cancel=True, complete=True), "FAULT_STOP"),
            (10, dict(cancel=True, complete=True), "CANCELLED"),
            (10, dict(complete=True), "TIMEOUT"),
            (30, dict(complete=True), "COMPLETE"),
            (30, {}, "INCOMPLETE"),
        ):
            with self.subTest(outcome=outcome):
                m = self.started(duration=duration)
                self.assertEqual(m.step(110, stopped=True, **flags), outcome)

    def test_normal_end_requires_confirmation_and_latches_until_stopped_reset(self):
        for elapsed, flags, outcome in (
            (1, dict(cancel=True), "CANCELLED"),
            (30, {}, "TIMEOUT"),
            (1, dict(complete=True), "COMPLETE"),
            (10, {}, "INCOMPLETE"),
        ):
            with self.subTest(outcome=outcome):
                m = self.started()
                t = 100 + elapsed
                self.assertEqual(m.step(t, **flags), "STOPPING")
                self.assertEqual(m.step(t + 1), "STOPPING")
                self.assertEqual(m.step(t + 2.5, stopped=True), outcome)
                self.assertEqual(m.step(t + 3, stopped=True, start=True), outcome)
                self.assertEqual(m.step(t + 4, reset=True), outcome)
                self.assertEqual(m.step(t + 5, stopped=True, reset=True), "STOPPED")
                self.assertEqual(m.step(t + 6, stopped=True), "STOPPED")
                self.assertEqual(m.step(t + 7, stopped=True, start=True), "ACTIVE")

    def test_stop_timeout_does_not_slide_and_wins_confirmation_tie(self):
        for elapsed, stopped in ((3, True), (3, False), (4, True)):
            with self.subTest(elapsed=elapsed, stopped=stopped):
                m = self.started()
                self.assertEqual(m.step(101, cancel=True), "STOPPING")
                self.assertEqual(m.step(103, cancel=True), "STOPPING")
                self.assertEqual(m.step(101 + elapsed, stopped=stopped), "FAULT_STOP")
                self.assertEqual(m.step(106, stopped=True), "FAULT_STOP")

    def test_fault_overrides_pending_and_confirmed_results(self):
        for stopped in (False, True):
            with self.subTest(stopped=stopped):
                m = self.started()
                self.assertEqual(m.step(101, complete=True, stopped=stopped),
                                 "COMPLETE" if stopped else "STOPPING")
                self.assertEqual(m.step(102, fault=True, stopped=True), "FAULT_STOP")

    def test_hold_reassessment_and_retry_do_not_buy_progress_time(self):
        m = self.started()
        self.assertEqual(m.step(107, retry=True), "ACTIVE")
        self.assertEqual(m.step(108, fresh=False), "HOLD")
        self.assertEqual(m.step(109, stopped=True), "ACTIVE")
        self.assertEqual(m.step(110, progress=True, stopped=True), "INCOMPLETE")

    def test_retries_survive_hold(self):
        m = self.started()
        self.assertEqual(m.step(101, retry=True), "ACTIVE")
        self.assertEqual(m.step(102, fresh=False), "HOLD")
        self.assertEqual(m.step(103, stopped=True), "ACTIVE")
        self.assertEqual(m.step(104, retry=True, stopped=True), "INCOMPLETE")

    def test_timely_translation_resets_both_progress_budgets(self):
        m = self.started()
        self.assertEqual(m.step(101, retry=True), "ACTIVE")
        self.assertEqual(m.step(109, progress=True), "ACTIVE")
        self.assertEqual(m.step(110, retry=True), "ACTIVE")
        self.assertEqual(m.step(118.5), "ACTIVE")
        self.assertEqual(m.step(119, stopped=True), "INCOMPLETE")


class FreshObstacleTests(unittest.TestCase):
    def test_blocked_is_not_sensor_loss(self):
        from argus_avoidance.mission_v2 import Supervisor
        mission = Supervisor(30, 2, 10, 3, 1)
        self.assertEqual(mission.step(0, start=True, stopped=True), 'ACTIVE')
        self.assertEqual(mission.step(1, blocked=True), 'HOLD')
        self.assertEqual(mission.step(1.5), 'HOLD')
        self.assertEqual(mission.step(1.6, blocked=True, stopped=True), 'HOLD')
        self.assertEqual(mission.step(4, blocked=True, stopped=True), 'HOLD')
        self.assertEqual(mission.step(5, stopped=True), 'ACTIVE')
