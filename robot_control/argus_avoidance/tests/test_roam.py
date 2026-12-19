"""Serial decoding and failure-driven checks of the actual roaming runner."""

from contextlib import redirect_stderr
import io
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from argus_avoidance.c1 import C1Reader, Sweep
from argus_avoidance.core import AvoidanceController, Config, Decision
from argus_avoidance.follow import ControlError
from argus_avoidance.roam import main, navigation_config, run, wheels
from argus_avoidance.usb_bridge import claim_phone_start


class Clock:
    now = 0.0
    def __call__(self):
        return self.now
    def sleep(self, seconds):
        self.now += seconds


class Reader:
    error = None
    def __init__(self, clock, scene=None, freeze=None):
        self.clock, self.scene, self.freeze = clock, scene, freeze
    @property
    def latest(self):
        now = min(self.clock(), self.freeze) if self.freeze is not None else self.clock()
        tick = int(now / 0.1)
        ranges = [2.0] * 72
        if self.scene:
            self.scene(now, ranges)
        return Sweep(tick + 1, tick * 0.1, tick * 0.1, tuple(ranges), 500)


class Client:
    def __init__(self, reject_after=None):
        self.session = None
        self.commands = []
        self.arms = []
        self.stopped = self.closed = False
        self.reject_after = reject_after
    def request(self, path):
        return {"mode": "stopped", "epoch": 42}
    def arm(self, expected_epoch):
        self.arms.append(expected_epoch)
        self.session = "session"
    def drive(self, left, right):
        if self.reject_after is not None and len(self.commands) >= self.reject_after:
            raise ControlError("Phone Stop won", 409)
        self.commands.append((left, right))
    def stop(self):
        self.stopped = True
    def close(self):
        self.closed = True


class RoamTests(unittest.TestCase):
    def test_local_cancel_during_arm_suppresses_first_drive(self):
        clock, client = Clock(), Client()
        result = run(Reader(clock), AvoidanceController(), client, 2.,
                     clock=clock, sleep=clock.sleep, emit=lambda _: None,
                     ended=lambda: bool(client.arms))
        self.assertEqual(result, 0)
        self.assertEqual(client.arms, [42])
        self.assertEqual(client.commands, [])
        self.assertTrue(client.stopped and client.closed)

    def test_no_peak_cruise_with_lost_wall_heading(self):
        lost = Decision("FORWARD", "Forward corridor clear", front_clearance=1.3,
                        left_clearance=0.4, right_clearance=0.4)
        self.assertEqual(wheels(lost, 35, 18, fast_wall_trial=True), (15, 15))

    def test_blocking_scan_read_cannot_arm_after_deadline(self):
        clock, client = Clock(), Client()

        class DelayedReader(Reader):
            @property
            def latest(self):
                self.clock.sleep(0.2)
                return super().latest

        result = run(DelayedReader(clock), AvoidanceController(), client, 0.1,
                     clock=clock, sleep=clock.sleep, emit=lambda _: None)
        self.assertEqual(result, 1)
        self.assertEqual(client.arms, [])
        self.assertEqual(client.commands, [])
        self.assertTrue(client.stopped and client.closed)

    def test_rear_right_return_explains_side_pivot_despite_clear_front(self):
        controller = AvoidanceController(navigation_config(0.15, 0.25), follow_wall="right")
        ranges = [2.0] * 72
        ranges[29:31] = [0.314, 0.32475]
        for tick in range(4):
            now = tick / 10
            controller.observe(Sweep(tick + 1, now, now, tuple(ranges), 500).scan(7.5, 0.08))
            if tick == 0:
                controller.arm(now)
            decision = controller.step(now)
        self.assertEqual(decision.state, "TURN")
        self.assertGreater(decision.angular, 0)
        self.assertGreater(decision.front_clearance, 0.9)
        self.assertEqual(decision.right_clearance, 0)
        self.assertAlmostEqual(decision.nearest_x_m, -0.161, places=3)
        self.assertAlmostEqual(decision.nearest_y_m, -0.202, places=3)

    def execute(self, scene=None, freeze=None, client=None, duration=3):
        clock = Clock()
        reader = Reader(clock, scene, freeze)
        client = client or Client()
        output = []
        controller = AvoidanceController(Config(robot_radius_m=0.23, margin_m=0.06,
                                                scan_timeout_s=0.6))
        result = run(reader, controller, client, duration, clock=clock,
                     sleep=clock.sleep, emit=output.append)
        self.assertTrue(client.stopped and client.closed)
        return result, client, output

    def test_wall_stops_then_pivots_then_resumes(self):
        def scene(now, ranges):
            if 0.7 <= now < 1.8:
                ranges[0] = ranges[-1] = 0.5
        result, client, output = self.execute(scene)
        self.assertEqual(result, 0)
        commands = client.commands
        forward = commands.index((18, 18))
        turn = commands.index((-15, 15))
        self.assertIn((0, 0), commands[forward:turn])
        self.assertIn((18, 18), commands[turn+1:])
        self.assertIn("END Duration limit reached", output)
        self.assertEqual(client.arms, [42])

    def test_expired_scan_stops_and_never_rearms(self):
        result, client, output = self.execute(freeze=0.5)
        self.assertEqual(result, 1)
        self.assertIn("Scan expired", output[-1])
        self.assertEqual(len(client.arms), 1)

    def test_front_stop_distinguishes_fitted_wall_from_separate_obstacle(self):
        clock = Clock()
        reader = Reader(clock)
        controller = Mock(follow_wall="right")
        controller.health.return_value = (True, "Healthy")
        controller.step.side_effect = lambda now: Decision(
            "SLOW", "Following right wall", linear=0.025, front_clearance=0.23,
            front_obstacle_clearance=1.0 if now < 0.70 else 0.28)
        client = Client()
        output = []
        result = run(reader, controller, client, 2, clock=clock, sleep=clock.sleep,
                     emit=output.append, stop_ahead=True)
        self.assertEqual(result, 0)
        self.assertGreater(clock(), 0.85)
        self.assertEqual(output[-1], "END Front obstacle at 0.28 m clearance")
        self.assertEqual(json.loads(output[-2])["terminal_reason"], output[-1][4:])
        self.assertTrue(client.stopped)

    def test_unknown_return_cannot_be_treated_as_clear(self):
        def scene(now, ranges):
            if now > 0.8:
                ranges[14:16] = [math.nan, math.nan]
        result, client, output = self.execute(scene)
        self.assertEqual(result, 1)
        self.assertIn("unknown", output[-1].lower())
        self.assertEqual(len(client.arms), 1)

    def test_obstacle_inside_rotation_footprint_prevents_turn(self):
        def scene(now, ranges):
            if now > 0.8:
                ranges[20] = 0.2
        result, client, output = self.execute(scene)
        self.assertEqual(result, 1)
        self.assertIn("footprint", output[-1])
        self.assertFalse(any(l*r < 0 for l, r in client.commands))

    def test_phone_stop_cannot_be_automatically_rearmed(self):
        client = Client(reject_after=10)
        result, client, output = self.execute(client=client)
        self.assertEqual(result, 1)
        self.assertIn("Phone Stop", output[-1])
        self.assertEqual(len(client.arms), 1)

    def test_never_finding_exit_times_out(self):
        def scene(now, ranges):
            ranges[0] = ranges[-1] = 0.5
        result, client, output = self.execute(scene, duration=18)
        self.assertEqual(result, 1)
        self.assertIn("Turn timed out", output[-1])
        self.assertIn((-15, 15), client.commands)

    def test_raw_angle_pose_places_front_target_in_front(self):
        ranges = [2.0]*72
        ranges[18] = 0.5  # raw 90 degrees
        controller = AvoidanceController()
        controller.observe(Sweep(1, 1, 1.1, tuple(ranges), 500).scan(front_deg=92.5))
        self.assertTrue(controller.arm(1.2)[0])
        self.assertAlmostEqual(controller.step(1.2).front_clearance, 0.25)

    def test_grouped_control_scan_keeps_measured_nearest_and_unknown_pairs(self):
        ranges = [2.0] * 72
        ranges[2] = math.nan
        ranges[3] = 0.42
        ranges[4:6] = [math.nan, math.nan]
        grouped = Sweep(1, 1, 1.1, tuple(ranges), 500).scan(coalesce=True)
        self.assertEqual(len(grouped.ranges), 36)
        self.assertEqual(grouped.ranges[1], 0.42)
        self.assertTrue(math.isnan(grouped.ranges[2]))

    def test_uncommissioned_trial_rejects_long_or_fast_drive(self):
        for extras in (("--seconds", "21"), ("--seconds", "4", "--cruise", "13"),
                       ("--continuous",), ("--wall-gap", "0.19"),
                       ("--wall-gap", "0.41")):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as caught:
                main(["--lidar", "/dev/c1", "--front-deg", "90", "--trial", *extras])
            self.assertEqual(caught.exception.code, 2)

    def test_moving_steer_keeps_both_wheels_forward(self):
        right = Decision("SLOW", "steer", 0.025, -0.1)
        left = Decision("FORWARD", "steer", 0.05, 0.1)
        curve = Decision("SLOW", "curve", 0.025, -0.2)
        self.assertEqual(wheels(right, cruise=18, slow=12), (12, 10))
        self.assertEqual(wheels(left, cruise=18, slow=12), (15, 18))
        self.assertEqual(wheels(curve, cruise=18, slow=12), (12, 8))
        self.assertEqual(wheels(Decision("STOP", "wall")), (0, 0))

    def test_faster_wall_trial_slows_at_close_gap(self):
        close = Decision("SLOW", "Following right wall", wall_gap_estimate_m=0.12)
        distant = Decision("SLOW", "Following right wall", wall_gap_estimate_m=0.18)
        self.assertEqual(wheels(close, cruise=15, slow=15), (12, 12))
        self.assertEqual(wheels(distant, cruise=15, slow=15), (15, 15))

    def test_brief_wall_trial_caps_speed_near_wall_or_obstacle(self):
        clear = Decision("SLOW", "Following right wall", front_clearance=1.0,
                         left_clearance=0.3, right_clearance=0.2,
                         wall_gap_estimate_m=0.20, wall_heading_rad=0.02)
        near = Decision("SLOW", "Following right wall", front_clearance=1.0,
                        left_clearance=0.3, right_clearance=0.2,
                        wall_gap_estimate_m=0.12, wall_heading_rad=0.02)
        blocked = Decision("SLOW", "Obstacle approaching", front_clearance=0.45,
                           left_clearance=0.3, right_clearance=0.2)
        for decision, expected in ((clear, 35), (near, 12), (blocked, 12)):
            self.assertEqual(wheels(decision, cruise=35, slow=12, fast_wall_trial=True),
                             (expected, expected))

    def test_wall_gap_controls_side_approach_without_weakening_hard_stop(self):
        normal = navigation_config(0.15, 0.30)
        closer = navigation_config(0.15, 0.20)
        self.assertAlmostEqual(normal.side_steer_clearance_m, 0.24)
        self.assertAlmostEqual(closer.side_steer_clearance_m, 0.14)
        self.assertAlmostEqual(closer.stop_clearance_m, 0.20)
        self.assertEqual(closer.side_stop_clearance_m, normal.side_stop_clearance_m)
        self.assertEqual(closer.margin_m, normal.margin_m)

    def test_decoder_rejects_bad_sync_and_decodes_fixed_point(self):
        self.assertIsNone(C1Reader.node(bytes((0, 0, 0, 0, 0))))
        # quality 10, start bit true, angle 90 degrees, distance 1 metre
        angle = 90*64
        node = bytes(((10 << 2)|1, ((angle & 127)<<1)|1, angle>>7, 160, 15))
        self.assertEqual(C1Reader.node(node), (True, 90.0, 1.0, 10))

    def test_roaming_phone_request_is_not_fed_to_tape_follower(self):
        controller, launch = Mock(), Mock()
        state = {"follow_pending": True, "follow_kind": "roam", "epoch": 9, "follow_token": "abc"}
        claim_phone_start(controller, state, None, launch)
        controller.request.assert_not_called()
        args = ["--lidar", "/dev/c1", "--front-deg", "90", "--commissioned"]
        claim_phone_start(controller, state, None, launch, roam_args=args)
        command = launch.call_args.args[0]
        self.assertIn("argus_avoidance.roam", command)
        self.assertIn("9", command)

    def test_uncommissioned_profile_cannot_enable_phone_roaming(self):
        from argus_avoidance.usb_bridge import load_roam_args
        example = Path(__file__).resolve().parents[1] / "config" / "roam.example.json"
        self.assertIsNone(load_roam_args(example))

    def test_stop_during_initial_sensor_wait_keeps_original_epoch(self):
        clock = Clock()
        reader = Reader(clock)
        client = Client()
        def changed_epoch(expected_epoch):
            client.arms.append(expected_epoch)
            raise ControlError("Stop changed epoch", 409)
        client.arm = changed_epoch
        output = []
        result = run(reader, AvoidanceController(), client, 3, expected_epoch=77,
                     clock=clock, sleep=clock.sleep, emit=output.append)
        self.assertEqual(result, 1)
        self.assertEqual(client.arms, [77])
        self.assertEqual(client.commands, [])
        self.assertTrue(client.stopped and client.closed)


if __name__ == "__main__":
    unittest.main()
