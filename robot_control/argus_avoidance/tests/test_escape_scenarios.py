"""V3.5 synthetic escape and supervisory regressions."""

from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from argus_avoidance.closed_loop_v2 import BODY, PIVOT_TRAVEL, run
from argus_avoidance.lidar_v2 import LidarNavigator, Observation
from argus_avoidance.loops_v22 import AttemptHistory
from argus_avoidance.mission_v2 import Supervisor
from argus_avoidance.rooms_v2 import Room, Sensor
from argus_avoidance.v3.escape import EscapePilot


OPEN = Room("escape-open", 3.2, 2.8, (), (), (1.0, 1.4, 0.0))
DEAD_END = Room("escape-dead-end", 0.9, 3.2, (), (),
                (0.45, 2.65, math.pi / 2))
BLOCKED = Room("escape-blocked", 0.62, 2.6, (), (),
               (0.31, 2.25, math.pi / 2))


def trial(room, **kwargs):
    return run(room, seed=17, policy="v35", delay_aware=True, **kwargs)


class EscapeScenarioTests(unittest.TestCase):
    def assert_stopped(self, trial_result, outcome):
        result = trial_result["result"]
        final = trial_result["trace"][-1]
        self.assertEqual(result["outcome"], outcome)
        self.assertIsNone(final["direction"])
        self.assertFalse(any(final["queued"]))
        self.assertGreater(result["min_clearance_m"], 0)

    def test_missing_registration_at_start_faults_without_motion(self):
        report = trial(OPEN, seconds=8, dropout=(0,))
        self.assert_stopped(report, "FAULT_STOP")
        self.assertEqual(report["result"]["distance_m"], 0)
        self.assertEqual(len(report["trace"]), 1)
        self.assertFalse(report["trace"][0]["registration_fresh"])

    def test_stale_scans_stop_and_fault_under_combined_stress(self):
        original = Sensor.sweep

        def stale_after_two_seconds(sensor, pose, tick, now):
            sweep = original(sensor, pose, tick, now)
            if now >= 2:
                return replace(sweep, started=now - 0.5, finished=now - 0.4)
            return sweep

        with patch.object(Sensor, "sweep", stale_after_two_seconds):
            report = trial(OPEN, seconds=12, stress="combined")
        self.assert_stopped(report, "FAULT_STOP")
        trace = report["trace"]
        self.assertTrue(any(row["direction"] == "forward" for row in trace
                            if row["t"] < 2))
        self.assertTrue(all(row["direction"] is None for row in trace
                            if row["t"] >= 2))
        self.assertLessEqual(report["result"]["elapsed"], 3.2)

    def test_cancel_while_turn_command_is_queued(self):
        baseline = trial(DEAD_END, seconds=12, stress="combined")
        queued_turn = next(row for row in baseline["trace"]
                           if row["state"] == "REORIENT"
                           and any(command in ("left", "right")
                                   for command in row["queued"]))
        at = queued_turn["t"]
        report = trial(DEAD_END, seconds=12, stress="combined", cancel_at=at)
        self.assert_stopped(report, "CANCELLED")
        trace = report["trace"]
        first_cancel = next(row for row in trace if row["t"] >= at)
        self.assertTrue(any(first_cancel["queued"]))
        self.assertTrue(all(row["direction"] is None for row in trace
                            if row["t"] >= at))
        self.assertLessEqual(report["result"]["elapsed"], at + 1.6)

    def test_selected_only_rejected_turn_has_no_default_fallback(self):
        nav = LidarNavigator(Supervisor(10, 1, 18, 4, 1.6), BODY, front_deg=7.5,
                             x=.08, y=0)
        sensor = Sensor(OPEN, 17, 0)
        sweep = sensor.sweep(OPEN.start, 0, 0)
        self.assertEqual(nav.step(0, sweep, start=True, stopped=True), "ASSESS")

        # The independent gate has rejected left although both forward and
        # right are available. The planner must reassess before another choice.
        def rejected(now, sweep, left_deg, right_deg):
            nav._sequence = sweep.sequence
            return Observation("available", ("forward", "right"), (1., -1., 1.))

        with patch.object(nav, "_read", rejected):
            state = nav.step(.2, sensor.sweep(OPEN.start, 1, .2), stopped=True,
                             preferred="left", selected_only=True)
        self.assertEqual(state, "RECOVER")
        self.assertIsNone(nav.navigator.direction)
        self.assertEqual(nav.observation.routes, ())

    def test_blocked_projection_tries_verified_alternative_before_fallback(self):
        pilot = EscapePilot(16)
        scan = Sensor(OPEN, 17, 0).sweep(OPEN.start, 0, 0).scan(7.5, .08, 0)

        def projected_gap(scan, angle, body, travel):
            return -0.1 if angle > 0 else 0.1

        with patch("argus_avoidance.v3.escape.exit_reserve", projected_gap):
            choice = pilot.choose([(10., 90), (5., -90)], scan, BODY,
                                  PIVOT_TRAVEL, AttemptHistory())
        self.assertEqual(choice[0], "right")
        self.assertGreater(pilot.extra_gap, 0)

    def test_projected_blockage_fallback_is_bounded(self):
        pilot = EscapePilot(16)
        scan = Sensor(OPEN, 17, 0).sweep(OPEN.start, 0, 0).scan(7.5, .08, 0)
        ranked = [(10., 90), (5., -90)]
        history = AttemptHistory()

        with patch("argus_avoidance.v3.escape.exit_reserve", return_value=-0.1):
            # One conservative projected blockage permits a safe scan-seeking
            # turn. Two failed departures exhaust that exception.
            self.assertIn(pilot.choose(ranked, scan, BODY, PIVOT_TRAVEL, history)[0],
                          ("left", "right"))
            pilot.failures.extend(((math.pi / 2, math.pi / 2),
                                   (-math.pi / 2, -math.pi / 2)))
            self.assertIsNone(
                pilot.choose(ranked, scan, BODY, PIVOT_TRAVEL, history)[0])
            self.assertIsNone(pilot.chosen)

    def test_blocked_narrow_end_keeps_clearance_and_deadline(self):
        report = trial(BLOCKED, seconds=20, stress="combined")
        self.assert_stopped(report, "INCOMPLETE")
        self.assertLessEqual(report["result"]["elapsed"], 19.6)
        self.assertFalse(any(row["direction"] in ("left", "right")
                             for row in report["trace"]))

    def test_narrow_dead_end_allows_legitimate_uturn_and_departure(self):
        for stress in ("nominal", "combined"):
            with self.subTest(stress=stress):
                report = trial(DEAD_END, seconds=20, stress=stress)
                self.assert_stopped(report, "TIMEOUT")
                trace = report["trace"]
                self.assertTrue(any(row["state"] == "REORIENT" for row in trace))
                self.assertLess(min(row["pose"][1] for row in trace), 1.85)
                self.assertEqual(trace[-1]["shuttle_count"], 0)


if __name__ == "__main__":
    unittest.main()
