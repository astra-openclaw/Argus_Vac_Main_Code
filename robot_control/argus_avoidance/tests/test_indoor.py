import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from argus_avoidance.c1 import Sweep
from argus_avoidance.indoor import Room, Lost, register
from argus_avoidance.indoor_run import run, save_diagnostics
from argus_avoidance.coverage_room import CoverageRoom
from argus_avoidance.simulate import Segment, World
from argus_avoidance.usb_bridge import load_roam_args, claim_phone_start


def room_world(a=1.1, b=1.4, c=1.3, d=.95):
    return World((Segment(a,b,-c,b), Segment(-c,b,-c,-d),
                  Segment(-c,-d,a,-d), Segment(a,-d,a,b)))


class Reader:
    def __init__(self):
        self.now = 0.
        self.sequence = 0
        self.freeze = False
        self.gaps = set()
        self.gap_bins = (53,)
        self.obstacle = False
        self.world = room_world()

    @property
    def latest(self):
        self.now += .1
        if not self.freeze:
            self.sequence += 1
        raw = self.world.scan(0, 0, 0, self.now, sensor_x=.08,
                              sensor_yaw=math.radians(185), samples=72)
        bins = [raw.ranges[-i % 72] for i in range(72)]
        if self.obstacle:
            bins[1] = .18
        if self.sequence in self.gaps:
            for index in self.gap_bins:
                bins[index] = math.nan
        return Sweep(self.sequence, self.now-.1, self.now, tuple(bins), 500)


class IndoorTests(unittest.TestCase):
    def test_perimeter_then_lanes_then_remaining_reachable_floor(self):
        from argus_avoidance.indoor import CENTER, xy
        import cv2
        room = CoverageRoom(.23)
        room.grid[CENTER-30:CENTER+31, CENTER-30:CENTER+31] = -1
        room.grid[:, CENTER+30] = 3
        room.grid[CENTER-4:CENTER+4, CENTER+6] = 3
        phases = []
        start = (CENTER-10, CENTER)
        room.pose[:2] = xy(start)
        cv2.circle(room.visited, start, room.half_width, 1, -1)
        for _ in range(900):
            room.plan()
            if room.goal is None:
                break
            phases.append(room.phase)
            _, connected, _ = room.masks()
            for x, y in room.path:
                self.assertTrue(connected[y, x])
            end = room.path[min(11, len(room.path)-1)]
            for p in room.path[:12]:
                cv2.circle(room.visited, p, room.half_width, 1, -1)
            room.pose[:2] = xy(end)
        self.assertEqual(phases[0], "Perimeter")
        self.assertIn("Lanes", phases)
        self.assertEqual(room.remaining, 0)
        self.assertTrue(((room.grid < 0) & (room.visited == 0)).any())
        _, _, eligible = room.masks()
        y, x = np.argwhere(eligible)[0]
        if (x, y) == end:
            y, x = np.argwhere(eligible)[-1]
        room.visited[y, x] = 0
        room.plan()
        self.assertEqual(room.phase, "Missed patches")

    def test_blocked_forward_stops_then_pivots_only_into_known_space(self):
        room = CoverageRoom(.23)
        room.frames = 5
        room.grid[110:191, 110:162] = -1
        room.goal = np.array([.2, 0.])
        room.points = np.array([[.44, 0.], [0., -.45], [0., .9]])
        self.assertEqual(room.command()[:2], (0, 0))
        self.assertEqual(room.command()[:2], (-10, 10))
        room.pose[2] = math.pi/2
        room.points = np.array([[0., -.44], [-.45, 0.], [.9, 0.]])
        self.assertEqual(room.command()[:2], (12, 12))
        room.grid[145, 150] = 5
        with self.assertRaises(Lost):
            room.command()

    def test_unreachable_floor_does_not_claim_coverage(self):
        room = CoverageRoom(.23)
        room.grid[140:161,140:161] = -1
        room.grid[139,:] = 5
        room.grid[161,:] = 5
        room.plan()
        self.assertEqual(room.phase, "No eligible floor")
        self.assertIsNone(room.goal)

    def test_partial_map_routes_only_through_known_buffered_floor(self):
        from argus_avoidance.indoor import CENTER
        room = Room(.23)
        room.grid[CENTER-10:CENTER+11, CENTER-12:CENTER+30] = -1
        room.visited[CENTER-5:CENTER+6, CENTER-5:CENTER+6] = 1
        room.plan()
        self.assertIsNotNone(room.goal)
        self.assertGreater(room.goal[0], 0)
        room.grid[:, CENTER+9] = 0
        room.plan()
        self.assertIsNone(room.goal)

    def test_closed_loop_room_maps_turns_and_respects_cap(self):
        room, world = Room(.23), room_world()
        x = y = yaw = 0.
        turned = False
        for tick in range(350):
            room.observe(world.scan(x,y,yaw,tick*.1,sensor_x=.08,samples=72))
            left, right, _ = room.command()
            self.assertLessEqual(max(abs(left), abs(right)), 12)
            turned |= left*right < 0
            delta = .004*(right-left)/.3254*.1
            x += math.cos(yaw+delta/2)*.004*(right+left)*.05
            y += math.sin(yaw+delta/2)*.004*(right+left)*.05
            yaw += delta
            self.assertGreater(world.clearance(x,y,.23,tick*.1), .2)
        self.assertTrue(turned)
        self.assertGreater(room.visited.sum(), 240)
        self.assertLess(np.linalg.norm(room.pose[:2]-[x,y]), .06)

    def test_bad_scan_rejected(self):
        room = Room(.23)
        with self.assertRaises(Lost):
            room.observe(World().scan(0,0,0,0,samples=72))
        scan = room_world().scan(0,0,0,.1,samples=72)
        room.observe(scan)
        with self.assertRaises(Lost):
            room.observe(scan)
        line = np.column_stack((np.arange(72)*.05, np.ones(72)))
        with self.assertRaises(Lost):
            register(line, line, np.zeros(3))

    def trial(self, reader, client=None, epoch=7, cancelled=lambda: False, seconds=1):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)/"run"
            result = run(reader, CoverageRoom(.23), seconds, (7.5,.08,0), out, client, epoch,
                         clock=lambda: reader.now, sleep=lambda _: None,
                         cancelled=cancelled, emit=lambda _: None)
            if out.exists() and (out/"end.txt").exists():
                self.assertTrue((out/"coverage.png").exists())
                self.assertGreater(json.loads((out/"coverage.json").read_text())["known_unvisited_m2"], 0)
                self.assertTrue((out/"map.yaml").exists() and (out/"map.pgm").exists())
                return result, (out/"end.txt").read_text().strip()
            return result, None

    def test_timeout_retains_unacknowledged_command_without_retry(self):
        reader, client = Reader(), Mock()
        client.drive.side_effect = TimeoutError("reply timeout")
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)/"run"
            result = run(reader, CoverageRoom(.23), 1, (7.5,.08,0), out, client, 7,
                         clock=lambda: reader.now, sleep=lambda _: None, emit=lambda _: None)
            self.assertEqual(result, 1)
            client.drive.assert_called_once()
            client.stop.assert_called_once()
            last = json.loads((out/"scans.jsonl").read_text().splitlines()[-1])
            self.assertEqual(last["requested"], list(client.drive.call_args.args))
            self.assertNotIn("ack_ms", last)
            self.assertEqual(len(last["ranges"]), 72)
            self.assertEqual(json.loads((out/"diagnostics.json").read_text())["reason"],
                             "reply timeout")

    def test_preview_saves_private_map(self):
        self.assertEqual(self.trial(Reader()), (0, "Time limit"))

    def test_stop_or_stale_scan_ends_session(self):
        for event in ("cancel", "freeze", "obstacle"):
            reader, client = Reader(), Mock()
            def interrupt():
                setattr(reader, event, True)
            client.drive.side_effect = lambda *_: interrupt()
            result, _ = self.trial(reader, client, cancelled=lambda: getattr(reader,"cancel",False))
            self.assertEqual(result, 1)
            client.arm.assert_called_once_with(expected_epoch=7)
            client.drive.assert_called_once()
            client.stop.assert_called_once()

    def test_no_epoch_or_initial_obstacle_never_arms(self):
        for epoch in (None, 7):
            reader, client = Reader(), Mock()
            reader.obstacle = True
            self.assertEqual(self.trial(reader, client, epoch)[0], 1)
            client.arm.assert_not_called()
            client.drive.assert_not_called()

    def test_missing_sector_stops_then_recovers_or_disarms(self):
        for count in (1, 3, 16):
            reader, client = Reader(), Mock()
            reader.gaps = set(range(5, 5+count))
            commands = {}
            client.drive.side_effect = lambda *pair: commands.update({reader.sequence: pair})
            result, reason = self.trial(reader, client, seconds=3 if count == 16 else 2)
            self.assertTrue(any(commands[4]))
            for seq in reader.gaps & commands.keys():
                self.assertEqual(commands[seq], (0, 0))
            if count == 16:
                self.assertEqual((result, reason), (1, "Incomplete scans persisted while stopped"))
                self.assertLessEqual(max(commands), 20)
            else:
                self.assertEqual((result, reason), (0, "Time limit"))
                self.assertTrue(any(commands[5+count]))
            client.stop.assert_called_once()

    def test_several_missing_bins_pause_like_one(self):
        # Field note: sectors 22 and 23 dropped together, which used to end
        # the run on the first sweep instead of pausing.
        for bins in ((22, 23), (20, 21, 22, 23, 24, 25)):
            reader, client = Reader(), Mock()
            reader.gaps, reader.gap_bins = set(range(5, 8)), bins
            commands = {}
            client.drive.side_effect = lambda *pair: commands.update({reader.sequence: pair})
            self.assertEqual(self.trial(reader, client, seconds=2), (0, "Time limit"))
            for seq in reader.gaps:
                self.assertEqual(commands[seq], (0, 0))
            self.assertTrue(any(commands[8]))

    def test_too_many_missing_bins_still_stop(self):
        reader, client = Reader(), Mock()
        reader.gaps, reader.gap_bins = {5}, tuple(range(20, 27))
        result, _ = self.trial(reader, client, seconds=2)
        self.assertEqual(result, 1)
        client.stop.assert_called_once()

    def test_one_lost_drive_reply_is_skipped_not_resent(self):
        from argus_avoidance.follow import ControlError
        reader, client = Reader(), Mock()
        calls = []
        def drive(*pair):
            calls.append((reader.sequence, pair))
            if len(calls) == 3:
                raise ControlError("ESP32 control connection failed")
        client.drive.side_effect = drive
        with patch.object(CoverageRoom, "command", return_value=(12, 12, "Perimeter")), \
                patch("argus_avoidance.indoor_run.math.hypot", return_value=1.):
            self.assertEqual(self.trial(reader, client, seconds=1), (0, "Time limit"))
        sequences = [seq for seq, _ in calls]
        self.assertEqual(len(sequences), len(set(sequences)))  # never re-sent
        client.stop.assert_called_once()

    def test_lost_drive_replies_that_matter_still_stop(self):
        from argus_avoidance.follow import ControlError
        cases = {
            "two in a row": (lambda n: n >= 3, (12, 12)),
            "rejected session": (lambda n: n == 3 and 409, (12, 12)),
        }
        for name, (fails, wheels) in cases.items():
            with self.subTest(name):
                reader, client = Reader(), Mock()
                count = [0]
                def drive(*_):
                    count[0] += 1
                    status = fails(count[0])
                    if status:
                        raise ControlError("lost", 409 if status == 409 else 503)
                client.drive.side_effect = drive
                with patch.object(CoverageRoom, "command", return_value=(*wheels, "Perimeter")):
                    result, _ = self.trial(reader, client, seconds=1)
                self.assertEqual(result, 1)
                client.stop.assert_called_once()

    def test_only_a_repeated_command_lost_in_transport_is_skipped(self):
        from argus_avoidance.indoor_run import send_wheels
        from argus_avoidance.follow import ControlError

        def attempt(wheels, status=503, last=(12, 12), sent_at=.1, fails_at=None):
            clock = iter([sent_at, sent_at if fails_at is None else fails_at])
            client = Mock()
            client.drive.side_effect = ControlError("lost", status)
            link = dict(confirmed_sent=0., failed=False, last=last)
            return send_wheels(client, {}, *wheels, lambda: next(clock), link)

        # Skipped: the ESP32 keeps running exactly the requested command.
        self.assertFalse(attempt((12, 12)))
        refused = {
            "slow-down after motion": dict(wheels=(0, 0)),
            "direction change": dict(wheels=(12, -12)),
            "speed change": dict(wheels=(4, 10)),
            "400 rejection": dict(wheels=(12, 12), status=400),
            "409 session ended": dict(wheels=(12, 12), status=409),
            # Codex case 1: sent inside the lease but the failure is only
            # known after it, so the lease may already have run out.
            "failure known after the lease": dict(wheels=(12, 12), sent_at=.2, fails_at=.5),
            "garbled reply": dict(wheels=(12, 12), status=502),
        }
        for name, case in refused.items():
            with self.subTest(name), self.assertRaises(ControlError):
                attempt(**case)

    def corner_gap_run(self, first, every, seconds=8, front=1.30, client=True):
        from argus_avoidance.corner import CornerRoom
        try:
            from test_corner import sweep, POSE
        except ImportError:
            from tests.test_corner import sweep, POSE

        class Gappy:
            i = 0

            @property
            def latest(self):
                gap = self.i >= first and (self.i - first) % every == 0
                s = sweep(self.i, front=front, change=(22, math.nan) if gap else None)
                self.i += 1
                return s

        reader, drive = Gappy(), (Mock() if client else None)
        commands = []
        if drive:
            drive.drive.side_effect = lambda *pair: commands.append(pair)
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)/"run"
            code = run(reader, CornerRoom(), seconds, POSE, out, drive, 23 if client else None,
                       clock=lambda: reader.i*.1+.0001, emit=lambda _: None)
            reason = (out/"end.txt").read_text().strip()
            trace = [json.loads(line) for line in (out/"trace.jsonl").read_text().splitlines()]
            scans = [json.loads(line) for line in (out/"scans.jsonl").read_text().splitlines()]
        return code, reason, commands, trace, scans, drive

    def test_intermittent_gaps_that_prevent_motion_are_reported(self):
        # Codex/6.3 case 3, corner runner: sector 22 missing every third sweep
        # used to give three moves, then zeros until a normal "Time limit".
        code, reason, commands, trace, scans, client = self.corner_gap_run(7, 3)
        self.assertEqual(code, 1)
        self.assertTrue(reason.startswith("No motion for"), reason)
        self.assertIn("armed", reason)
        client.stop.assert_called_once()
        # The sweep that triggered the stop is in the trace (6.3 follow-up T1).
        self.assertEqual(trace[-1]["sweep"], scans[-1]["sequence"])

    def test_sparse_gaps_before_a_turn_are_reported(self):
        # 6.3 follow-up S1: every fifth sweep at the approach used to give
        # two moves, then 43 zeros and a normal "Time limit".
        code, reason, commands, *_ = self.corner_gap_run(7, 5, front=1.02)
        self.assertEqual(code, 1)
        self.assertTrue(reason.startswith("No motion for"), reason)

    def test_run_that_never_starts_is_not_a_normal_finish(self):
        # 6.3 follow-up S1: gaps from the first sweep kept the corner runner in
        # Acquire; it never armed and ended as a normal "Time limit".
        code, reason, commands, _, _, client = self.corner_gap_run(0, 3)
        self.assertEqual(code, 1)
        self.assertIn("not started", reason)
        client.arm.assert_not_called()
        self.assertEqual(commands, [])
        code, reason, *_ = self.corner_gap_run(0, 3, client=False)  # preview never drives
        self.assertEqual((code, reason), (0, "Time limit"))

    def test_deadline_before_arming_fails_only_for_drive(self):
        # A short deadline with clean scans expires during initial confirmation.
        code, reason, commands, _, _, client = self.corner_gap_run(50, 3, seconds=.4)
        self.assertEqual(code, 1)
        self.assertIn("Time limit before the run started", reason)
        self.assertEqual(commands, [])
        client.arm.assert_not_called()
        client.stop.assert_called_once()
        self.assertEqual(self.corner_gap_run(50, 3, seconds=.4, client=False)[:2],
                         (0, "Time limit"))

    def test_scan_quality_counts_each_sweep_once_and_each_missing_bin(self):
        samples = []
        for i, missing in enumerate(((), (22, 23), (22,)), 1):
            ranges = tuple(math.nan if j in missing else 1. for j in range(72))
            samples.append(dict(sweep=Sweep(i, i-.1, i, ranges, 500)))
        with tempfile.TemporaryDirectory() as folder:
            save_diagnostics(Path(folder), samples, (0, 0, 0), "Time limit", None, False)
            report = json.loads((Path(folder)/"diagnostics.json").read_text())
        self.assertEqual(report["scans"], 3)
        self.assertEqual(report["incomplete_sweeps"], 2)
        self.assertEqual(report["incomplete_percent"], 66.67)
        self.assertEqual(report["missing_bin_counts"], {"22": 2, "23": 1})

    def test_scan_quality_without_samples_is_unknown(self):
        with tempfile.TemporaryDirectory() as folder:
            save_diagnostics(Path(folder), [], (0, 0, 0), "No fresh sweep", None, True)
            report = json.loads((Path(folder)/"diagnostics.json").read_text())
        self.assertEqual(report["incomplete_sweeps"], 0)
        self.assertIsNone(report["incomplete_percent"])
        self.assertEqual(report["missing_bin_counts"], {})

    def test_occasional_gaps_while_moving_are_not_reported(self):
        reader, client = Reader(), Mock()
        reader.gaps = set(range(5, 60, 9))
        with patch.object(CoverageRoom, "command", return_value=(12, 12, "Perimeter")), \
                patch("argus_avoidance.indoor_run.math.hypot", return_value=1.):
            self.assertEqual(self.trial(reader, client, seconds=5), (0, "Time limit"))

    def test_backward_travel_stops_forward_drive(self):
        reader, client = Reader(), Mock()
        x = 0.
        def reverse(left, right):
            nonlocal x
            self.assertGreater(min(left, right), 0)
            x -= .01
            reader.world = room_world(a=1.1-x, c=1.3+x)
        client.drive.side_effect = reverse
        with patch.object(CoverageRoom, "command", return_value=(12, 12, "Perimeter")):
            self.assertEqual(self.trial(reader, client),
                             (1, "Measured reverse motion during forward drive"))
        client.stop.assert_called_once()

    def test_intermittent_holds_pause_but_do_not_reset_stall_timer(self):
        for seconds, expected in ((4, (0, "Time limit")), (8, (1, "No measured motion"))):
            reader, client = Reader(), Mock()
            reader.gaps = set(range(4, 80, 2))
            self.assertEqual(self.trial(reader, client, seconds=seconds), expected)
            client.stop.assert_called_once()

    def test_no_motion_disarms(self):
        result, reason = self.trial(Reader(), Mock(), seconds=5)
        self.assertEqual((result, reason), (1, "No measured motion"))

    def test_only_verified_bounded_phone_profile_can_launch(self):
        profile = dict(indoor=True, commissioned=False, trial_enabled=True,
                       geometry_verified=True, seconds=8, front_deg=7.5, radius=.23,
                       sensor_x=.08, sensor_y=0)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"profile.json"
            path.write_text(json.dumps(profile | {"seconds":20, "indoor_pivot_verified":True}))
            self.assertIn("20", load_roam_args(path, True))
            for change in ({"geometry_verified":False}, {"seconds":9}, {"continuous":True},
                           {"seconds":21, "indoor_pivot_verified":True},
                           {"seconds":20, "indoor_pivot_verified":"false"},
                           {"radius":.15}, {"seconds":91,"indoor_trial_verified":True}):
                path.write_text(json.dumps(profile | change))
                self.assertIsNone(load_roam_args(path, True))
            path.write_text(json.dumps(profile))
            self.assertIsNone(load_roam_args(path, False))
            launch = Mock()
            claim_phone_start(Mock(), dict(follow_pending=True, follow_kind="roam",
                              epoch=12, follow_token="abc"), None, launch, load_roam_args(path, True))
            cmd = launch.call_args.args[0]
            self.assertIn("argus_avoidance.indoor_run", cmd)
            self.assertEqual(cmd[-2:], ["--expected-epoch", "12"])
