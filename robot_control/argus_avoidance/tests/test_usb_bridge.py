"""Check local bridge routing while its USB controller is replaced."""

from http.server import ThreadingHTTPServer
import json
import math
from pathlib import Path
import sys
import threading
import unittest
from unittest import mock
import urllib.error
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from argus_avoidance.follow import ControlError
from argus_avoidance.c1 import Sweep
from argus_avoidance.usb_bridge import (BridgeHandler, claim_phone_start, drive_active,
                                        load_roam_args, poll_health, poll_state,
                                        HEALTH_FAILURE_LIMIT)


class Controller:
    def __init__(self):
        self.calls = []
        self.fail = False

    def request(self, path, values):
        self.calls.append((path, values))
        if self.fail:
            raise ControlError("Expired", 409)
        return {"status": 204 if path.endswith("/drive") else 200, "mode": "stopped", "epoch": 3}


class USBBridgeTests(unittest.TestCase):
    def setUp(self):
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), BridgeHandler)
        self.server.controller = Controller()
        self.server.usb_lock = threading.Lock()
        self.worker = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.worker.start()
        self.address = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join()

    def call(self, path, body=None):
        request = urllib.request.Request(self.address + path, data=body)
        return urllib.request.urlopen(request, timeout=1)

    def test_state_and_drive_reach_single_usb_owner(self):
        with self.call("/state") as response:
            self.assertEqual(json.load(response)["epoch"], 3)
        with self.call("/auto/drive", b"session=a&seq=1&l=5&r=5") as response:
            self.assertEqual(response.status, 204)
            self.assertEqual(response.read(), b"")
        self.assertEqual(self.server.controller.calls[1][1]["seq"], "1")

    def test_late_drive_never_reaches_serial_port(self):
        with mock.patch("argus_avoidance.usb_bridge.time", monotonic=mock.Mock(side_effect=[1., 1.16])):
            with self.assertRaises(urllib.error.HTTPError) as error:
                self.call("/auto/drive", b"session=a&seq=1&l=5&r=5")
        self.assertEqual(error.exception.code, 503)
        self.assertEqual(self.server.controller.calls, [])

    def test_drive_survives_one_health_poll_wait(self):
        # A health poll holds the port for up to ~75 ms; that must not
        # reject the drive queued behind it.
        with mock.patch("argus_avoidance.usb_bridge.time", monotonic=mock.Mock(side_effect=[1., 1.09])):
            with self.call("/auto/drive", b"session=a&seq=1&l=5&r=5") as response:
                self.assertEqual(response.status, 204)
        self.assertEqual(self.server.controller.calls[0][0], "/auto/drive")

    def test_recent_drive_defers_health_poll(self):
        with self.call("/auto/drive", b"session=a&seq=1&l=5&r=5"):
            pass
        sent = self.server.last_drive
        self.assertTrue(drive_active(self.server, sent + .1))
        self.assertFalse(drive_active(self.server, sent + 1.))


    def test_rejection_status_survives_transport(self):
        self.server.controller.fail = True
        with self.assertRaises(urllib.error.HTTPError) as error:
            self.call("/auto/drive", b"session=a&seq=1&l=5&r=5")
        self.assertEqual(error.exception.code, 409)

    def test_unknown_or_malformed_requests_do_not_reach_usb(self):
        for path, body, status in (("/auto/arm", None, 404), ("/stop", b"x=1", 404),
                                   ("/auto/arm", b"epoch=1&epoch=2", 400)):
            with self.subTest(path=path, body=body):
                with self.assertRaises(urllib.error.HTTPError) as error:
                    self.call(path, body)
                self.assertEqual(error.exception.code, status)
        self.assertEqual(self.server.controller.calls, [])

    @mock.patch("argus_avoidance.usb_bridge.time.monotonic", return_value=12.17)
    def test_lidar_sweep_is_read_only_and_preserves_unknown_bins(self, clock):
        hub = mock.Mock()
        hub.error = None
        ranges = [2.0] * 72
        ranges[4] = math.nan
        hub.latest = Sweep(3, 12.0, 12.1, tuple(ranges), 500)
        self.server.lidar_hub = hub
        with self.call("/lidar/sweep") as response:
            data = json.load(response)["sweep"]
        self.assertEqual((data["sequence"], data["started"]), (3, 12.0))
        self.assertIsNone(data["ranges"][4])
        self.assertEqual(self.server.controller.calls, [])
        clock.return_value = 12.31
        with self.assertRaises(urllib.error.HTTPError) as error:
            self.call("/lidar/sweep")
        self.assertEqual(error.exception.code, 503)
        self.assertNotIn("ranges", json.load(error.exception))
        self.assertEqual(self.server.controller.calls, [])

    def test_lidar_fault_cannot_return_old_clear_scan(self):
        hub = mock.Mock()
        hub.error = "C1 disconnected"
        self.server.lidar_hub = hub
        with self.assertRaises(urllib.error.HTTPError) as error:
            self.call("/lidar/sweep")
        self.assertEqual(error.exception.code, 503)

    def test_phone_roaming_reads_single_owner_bridge_profile(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "roam.json"
            path.write_text(json.dumps({"commissioned": True, "lidar": "/dev/c1",
                                        "front_deg": 90, "sensor_x": 0.08,
                                        "sensor_y": 0, "radius": 0.15,
                                        "wall_gap": 0.30}))
            args = load_roam_args(path, lidar_bridge=True)
        self.assertEqual(args[args.index("--lidar") + 1], "bridge")
        self.assertEqual(args[args.index("--wall-gap") + 1], "0.3")

    def test_trial_explicitly_passes_defaults_to_the_cli(self):
        import tempfile
        profile = dict(trial_enabled=True, lidar="/dev/c1", front_deg=7.5,
                       sensor_x=0.08, sensor_y=0, radius=0.15)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "roam.json"
            path.write_text(json.dumps(profile))
            args = load_roam_args(path, lidar_bridge=True)
        for option in ("--cruise", "--slow", "--turn"):
            self.assertEqual(args[args.index(option) + 1], "12")

    def test_uncommissioned_phone_trial_is_bounded_and_uses_bridge(self):
        import tempfile
        profile = {"commissioned": False, "trial_enabled": True,
                   "lidar": "/dev/c1", "front_deg": 90, "sensor_x": 0.08,
                   "sensor_y": 0, "radius": 0.15, "wall_gap": 0.25,
                   "cruise": 12, "slow": 12, "turn": 12,
                   "seconds": 20, "continuous": False, "follow_wall": "right",
                   "finish_at_wall_end": True}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "roam.json"
            path.write_text(json.dumps(profile))
            args = load_roam_args(path, lidar_bridge=True)
            self.assertIn("--trial", args)
            self.assertNotIn("--commissioned", args)
            self.assertEqual(args[args.index("--seconds") + 1], "20")
            self.assertEqual(args[args.index("--lidar") + 1], "bridge")
            controller = self.server.controller
            launch = mock.Mock(return_value=object())
            state = {"follow_pending": True, "follow_kind": "roam",
                     "epoch": 42, "follow_token": "1234567890abcdef"}
            claim_phone_start(controller, state, None, launch, args)
            command = launch.call_args.args[0]
            self.assertIn("--drive", command)
            self.assertIn("--trial", command)
            self.assertIn("--expected-epoch", command)
            self.assertIn("--finish-at-wall-end", command)
            self.assertEqual(command[command.index("--follow-wall") + 1], "right")
            path.write_text(json.dumps(profile | {"cruise": 15, "slow": 15, "seconds": 14}))
            faster = load_roam_args(path, lidar_bridge=True)
            self.assertEqual(faster[faster.index("--cruise") + 1], "15")
            path.write_text(json.dumps(profile | {"cruise": 35, "slow": 12, "seconds": 3}))
            brief = load_roam_args(path, lidar_bridge=True)
            self.assertEqual(brief[brief.index("--cruise") + 1], "35")
            path.write_text(json.dumps(profile | {"cruise": 35, "slow": 18, "seconds": 30,
                                                  "close_wall_radius_m": 0.1854}))
            close = load_roam_args(path, lidar_bridge=True)
            self.assertEqual(close[close.index("--close-wall-radius") + 1], "0.1854")
            self.assertEqual(close[close.index("--seconds") + 1], "30")
            path.write_text(json.dumps(profile | {"seconds": 31, "close_wall_radius_m": 0.1854}))
            with self.assertRaises(ValueError):
                load_roam_args(path, lidar_bridge=True)
            for change in ({"continuous": True}, {"seconds": 21},
                           {"cruise": 16}, {"turn": 13}, {"follow_wall": "both"},
                           {"cruise": 35, "seconds": 4}, {"cruise": 36, "seconds": 3},
                           {"cruise": 35, "slow": 16, "seconds": 3},
                           {"follow_wall": None, "cruise": 13}, {"follow_wall": None}):
                path.write_text(json.dumps(profile | change))
                with self.assertRaises(ValueError):
                    load_roam_args(path, lidar_bridge=True)
            path.write_text(json.dumps(profile | {"trial_enabled": False}))
            self.assertIsNone(load_roam_args(path, lidar_bridge=True))

    def test_start_claim_launches_once_with_captured_epoch(self):
        controller = self.server.controller
        launch = mock.Mock(return_value=object())
        state = {"follow_pending": True, "epoch": 42, "follow_token": "1234567890abcdef"}
        child = claim_phone_start(controller, state, None, launch)
        self.assertIs(child, launch.return_value)
        self.assertEqual(controller.calls[0], ("/follow/claim", {"epoch": 42, "token": "1234567890abcdef"}))
        self.assertIn("42", launch.call_args.args[0])
        self.assertIn("--expected-epoch", launch.call_args.args[0])

    def test_stale_claim_and_running_child_do_not_launch(self):
        state = {"follow_pending": True, "epoch": 42, "follow_token": "1234567890abcdef"}
        launch = mock.Mock()
        self.server.controller.fail = True
        self.assertIsNone(claim_phone_start(self.server.controller, state, None, launch))
        self.server.controller.fail = False
        child = mock.Mock()
        child.poll.return_value = None
        self.assertIs(claim_phone_start(self.server.controller, state, child, launch), child)
        launch.assert_not_called()


class HealthPollTests(unittest.TestCase):
    def test_missed_polls_are_tolerated_until_the_limit(self):
        def late():
            raise ControlError("ESP32 serial state reply timed out")
        failures = 0
        for _ in range(HEALTH_FAILURE_LIMIT - 1):
            state, failures = poll_health(late, failures)
            self.assertIsNone(state)
        state, failures = poll_health(lambda: {"mode": "auto"}, failures)
        self.assertEqual((state, failures), ({"mode": "auto"}, 0))
        for _ in range(HEALTH_FAILURE_LIMIT - 1):
            _, failures = poll_health(late, failures)
        with self.assertRaises(ControlError):
            poll_health(late, failures)

    def test_rejected_display_frame_falls_back_to_state(self):
        controller = mock.Mock()
        controller.request.side_effect = [ControlError("bad map", 400), {"mode": "stopped"}]
        sweep = mock.Mock(started=0.)
        hub = mock.Mock(latest=sweep, front_deg=7.5)
        with mock.patch("argus_avoidance.usb_bridge.time", monotonic=mock.Mock(return_value=.1)), \
                mock.patch("argus_avoidance.usb_bridge.map_frame", return_value=bytes(80)):
            self.assertEqual(poll_state(controller, hub, True), {"mode": "stopped"})
        self.assertEqual(controller.request.call_args_list[-1].args, ("/state",))
        controller.request.side_effect = [ControlError("lost", 503)]
        with mock.patch("argus_avoidance.usb_bridge.time", monotonic=mock.Mock(return_value=.1)), \
                mock.patch("argus_avoidance.usb_bridge.map_frame", return_value=bytes(80)):
            with self.assertRaises(ControlError):
                poll_state(controller, hub, True)


class ReplyClassificationTests(unittest.TestCase):
    """A garbled reply is a protocol fault (502), never a skippable lost reply (503)."""

    def test_garbled_or_oversized_http_reply_is_not_a_lost_reply(self):
        from argus_avoidance.follow import ESP32AutoClient
        client = ESP32AutoClient("http://127.0.0.1:9", timeout=.1)
        for body in (b"{", b"x" * 4097):
            response = mock.MagicMock()
            response.__enter__.return_value.read.return_value = body
            with self.subTest(len(body)), mock.patch("urllib.request.urlopen", return_value=response):
                with self.assertRaises(ControlError) as error:
                    client.request("/auto/drive", {"seq": 1})
                self.assertEqual(error.exception.status, 502)

    def test_unreachable_esp32_is_a_lost_reply(self):
        from argus_avoidance.follow import ESP32AutoClient
        client = ESP32AutoClient("http://127.0.0.1:9", timeout=.1)
        with mock.patch("urllib.request.urlopen", side_effect=TimeoutError("timed out")):
            with self.assertRaises(ControlError) as error:
                client.request("/auto/drive", {"seq": 1})
        self.assertEqual(error.exception.status, 503)


if __name__ == "__main__":
    unittest.main()
