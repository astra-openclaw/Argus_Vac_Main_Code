"""V3.3 controller and stream regressions with no serial or network access."""
import http.client
import math
import unittest
from unittest.mock import MagicMock, patch

from argus_avoidance.c1 import Revolution, Sweep
from argus_avoidance.v33.control import Control, SimMotor
from argus_avoidance.v33.sensors import Sensors, points_packet, sweep_packet


class TestControl(unittest.TestCase):
    def setUp(self):
        self.now = 1.
        self.motor = SimMotor()
        self.ready = True
        self.control = Control(self.motor, lambda mode: self.ready, lambda: self.now)

    def arm(self, mode="manual"):
        return self.control.request("/"+mode+"/arm", {"epoch": self.control.epoch})["session"]

    def test_stop_revokes_queued_arm_and_drive(self):
        token = self.arm()
        epoch = self.control.epoch
        command = dict(session=token, seq=1, l=10, r=12)
        self.control.request("/drive", command)
        self.control.request("/stop", {})
        with self.assertRaises(PermissionError):
            self.control.request("/manual/arm", dict(epoch=epoch))
        with self.assertRaises(PermissionError):
            self.control.request("/drive", dict(command, seq=2))
        self.assertFalse(self.motor.armed)
        self.assertEqual(self.motor.wheels, (0, 0))

    def test_expiry_survives_reconnect_and_readiness_loss(self):
        self.arm()
        self.now += .35
        self.control.check()
        self.assertFalse(self.motor.armed)
        self.arm()
        self.ready = False
        self.control.check()
        self.ready = True
        self.assertFalse(self.motor.armed)
        self.assertIsNone(self.control.session)

    def test_only_current_owner_can_drive(self):
        old = self.arm("auto")
        token = self.arm()
        with self.assertRaises(PermissionError):
            self.control.request("/auto/stop", dict(session=old))
        self.assertEqual(self.control.session, token)
        command = dict(session=token, seq=1, l=12, r=14)
        self.control.request("/drive", command)
        with self.assertRaises(ValueError):
            self.control.request("/drive", command)
        self.assertFalse(self.motor.armed)

    def test_bad_or_expired_input(self):
        with self.assertRaises(PermissionError):
            self.control.request("/manual/arm", dict(epoch=self.control.epoch), .8)
        token = self.arm("assist")
        with self.assertRaises(ValueError):
            self.control.request("/drive", dict(session=token, seq=1, l=-5, r=5))
        self.assertFalse(self.motor.armed)

    def test_preview_policy_has_no_motion_path(self):
        self.ready = False
        for endpoint in ("/manual/arm", "/assist/arm", "/auto/arm", "/follow/start", "/roam/start"):
            with self.assertRaises(PermissionError):
                self.control.request(endpoint, dict(epoch=self.control.epoch))
        self.assertFalse(self.motor.armed)


class TestStreams(unittest.TestCase):
    def test_raw_returns_never_fill_a_gap(self):
        s = Sweep(1, 1., 1.1, (math.nan,)+(2.,)*71, 401)
        detail = Revolution(s, ((2.5, 1., 53), (2.6, 1.1, 50)))
        self.assertEqual(points_packet(detail, 7.5, 1.2)["points"], detail.returns)
        self.assertIsNone(sweep_packet(s, 1.2)["sweep"]["ranges"][0])
        with self.assertRaises(OSError):
            points_packet(detail, 7.5, 1.4)

    @patch("argus_avoidance.v33.sensors.raw_clock", return_value=1.01)
    @patch("argus_avoidance.v33.sensors.check_snapshot_headers", return_value=1.)
    @patch("argus_avoidance.v33.sensors.urllib.request.urlopen")
    def test_truncated_camera_then_recovery(self, get, validate, clock):
        sensors = Sensors({})
        frame = b"\xff\xd8test\xff\xd9"
        response = MagicMock()
        response.__enter__.return_value.read.return_value = frame
        get.side_effect = [http.client.IncompleteRead(b""), response]
        sensors.done = MagicMock()
        sensors.done.is_set.side_effect = [False, False, True]
        sensors.camera_loop()
        clock.assert_called_once_with()
        validate.assert_called_once_with(response.__enter__.return_value.headers, 1.01, None)
        self.assertEqual(sensors.frame, (1., frame))

    def test_replay_reports_first_gap_and_no_endpoint(self):
        from argus_avoidance.v33.replay import replay
        from argus_avoidance.v3.stationary_capture import FORMAT
        rows = [dict(now=1.+i*.2, sweep=dict(sequence=i+1, started=.9+i*.2,
                finished=.99+i*.2, nodes=300, ranges=[1.]*67+[None]+[1.]*4))
                for i in range(2)]
        report = replay(dict(format=FORMAT, pose=[0., 0., 0.], samples=2, rows=rows))
        self.assertEqual(report["first_issue"], dict(row=1, reason="incomplete"))
        self.assertEqual(report["missing_by_sector"], {67: 2})
        self.assertIsNone(report["endpoint_mm_left_mm_ccw_deg"])
