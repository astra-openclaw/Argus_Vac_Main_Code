import threading
import unittest
from types import SimpleNamespace

from argus_avoidance.v33.manual import ManualControl, ManualHandler


class FakeMotor:
    def __init__(self):
        self.confirmed_stop = (10, 1)
        self.identity = self.confirmed_stop
        self.wheels = (0, 0)
        self.entered = threading.Event()
        self.release = threading.Event()
        self.block = False
        self.fail = False
        self.drives = []

    def stopped_identity(self):
        return self.identity

    def arm(self):
        self.confirmed_stop = None
        return self.identity

    def drive(self, left, right):
        self.drives.append((left, right))
        self.entered.set()
        if self.block:
            if not self.release.wait(2):
                raise RuntimeError("test drive blocked")
        if self.fail:
            raise OSError("drive ACK missing")
        self.wheels = left, right

    def stop(self):
        self.wheels = (0, 0)
        self.confirmed_stop = self.identity


class TestManualControl(unittest.TestCase):
    def setUp(self):
        self.motor = FakeMotor()
        self.now = 1.
        self.launched = []
        self.control = ManualControl(self.motor, True, lambda: self.launched.append(True),
                                     clock=lambda: self.now)

    def arm(self):
        return self.control.request("/manual/arm", {"epoch": self.control.epoch})["session"]

    def drive(self, session, seq=1, l=100, r=-100):
        return self.control.request("/drive", dict(session=session, seq=seq, l=l, r=r))

    def test_manual_only_and_lease(self):
        state = self.control.state()
        self.assertEqual(state["available"], ["manual"])
        self.assertTrue(state["stop_confirmed"])
        self.assertFalse(state["simulation"])
        session = self.arm()
        self.assertFalse(self.control.state()["stop_confirmed"])
        self.drive(session)
        self.assertEqual(self.motor.wheels, (100, -100))
        self.now += .36
        self.control.check()
        self.assertEqual(self.motor.wheels, (0, 0))
        self.assertTrue(self.control.state()["stop_confirmed"])
        self.assertRaises(PermissionError, self.drive, session)

    def test_no_other_mode_or_second_arm(self):
        self.assertRaises(PermissionError, self.control.request, "/assist/arm", {})
        self.arm()
        self.assertRaises(PermissionError, self.arm)
        self.assertRaises(PermissionError, self.control.request, "/network/development", {})

    def test_invalid_input_stops(self):
        session = self.arm()
        self.assertRaises(ValueError, self.drive, session, 1, 101, 0)
        self.assertTrue(self.control.state()["stop_confirmed"])

    def test_stale_requests(self):
        self.assertRaises(PermissionError, self.control.request, "/manual/arm",
                          {"epoch": self.control.epoch}, self.now - .11)
        epoch = self.control.epoch
        self.control.request("/stop", {})
        self.now += .01
        self.assertRaises(PermissionError, self.control.request, "/manual/arm", {"epoch": epoch})

    def test_ack_failure_latches(self):
        session = self.arm()
        self.motor.fail = True
        self.assertRaises(OSError, self.drive, session)
        self.assertEqual(self.control.state()["available"], [])
        self.now += .01
        self.control.request("/stop", {})
        self.now += .01
        self.assertRaises(PermissionError, self.arm)

    def test_development_locks_authority(self):
        state = self.control.request("/network/development", {})
        self.assertEqual(self.launched, [True])
        self.assertFalse(state["drive_enabled"])
        self.assertRaises(PermissionError, self.arm)

    def test_failed_switch_stays_stopped(self):
        def reject():
            raise OSError("sudo rejected")
        self.control.launch = reject
        self.assertRaises(OSError, self.control.request, "/network/development", {})
        self.assertTrue(self.control.state()["stop_confirmed"])
        self.assertEqual(self.control.state()["available"], ["manual"])

    def test_development_requires_same_mega_identity(self):
        self.motor.identity = (99, 2)
        self.assertRaises(OSError, self.control.request, "/network/development", {})
        self.assertEqual(self.launched, [])
        self.assertEqual(self.control.state()["available"], [])

    def test_stop_pending_during_drive(self):
        session = self.arm()
        self.motor.block = True
        errors = []

        def in_flight():
            try:
                self.drive(session)
            except Exception as exc:
                errors.append(exc)

        drive = threading.Thread(target=in_flight)
        drive.start()
        self.assertTrue(self.motor.entered.wait(1))
        stop = threading.Thread(target=self.control.request, args=("/stop", {}))
        stop.start()
        try:
            # Let the Stop thread signal its intent before releasing the delayed ACK.
            import time
            deadline = time.monotonic() + 1
            while not self.control._cancelled() and time.monotonic() < deadline:
                threading.Event().wait(.001)
            self.assertTrue(self.control._cancelled())
        finally:
            self.motor.release.set()
            drive.join(2)
            stop.join(2)
        self.assertFalse(drive.is_alive())
        self.assertFalse(stop.is_alive())
        self.assertIsInstance(errors[0], PermissionError)
        self.assertEqual(self.motor.wheels, (0, 0))
        self.assertEqual(len(self.motor.drives), 1)
        self.assertTrue(self.control.state()["stop_confirmed"])



class TestManualAuthorization(unittest.TestCase):
    def authorized(self, ip="10.42.0.20", method="GET", **changes):
        headers = {"Host": "10.42.0.1:8833", "X-Argus-Direct": "1"}
        if method == "POST":
            headers["Origin"] = "https://10.42.0.1:8833"
        for key, value in changes.items():
            if value is None:
                headers.pop(key, None)
            else:
                headers[key] = value
        handler = SimpleNamespace(client_address=(ip, 123), headers=headers, command=method)
        return ManualHandler.authorized(handler)

    def test_hotspot_address_bounds(self):
        for ip in ("10.42.0.1", "10.42.0.20", "10.42.0.90"):
            with self.subTest(ip=ip):
                self.assertTrue(self.authorized(ip))
        for ip in ("10.42.0.0", "10.42.0.2", "10.42.0.19", "10.42.0.91",
                   "10.42.1.20", "127.0.0.1", "192.168.0.20"):
            with self.subTest(ip=ip):
                self.assertFalse(self.authorized(ip))

    def test_host_and_direct_header(self):
        for changes in ({"Host": None}, {"Host": "example.com:8833"},
                        {"Host": "10.42.0.1"}, {"X-Argus-Direct": None},
                        {"X-Argus-Direct": "0"}):
            with self.subTest(changes=changes):
                self.assertFalse(self.authorized(**changes))

    def test_post_requires_matching_origin(self):
        self.assertTrue(self.authorized(method="POST"))
        for origin in (None, "http://10.42.0.1:8833", "https://example.com",
                       "https://10.42.0.1", "null"):
            with self.subTest(origin=origin):
                self.assertFalse(self.authorized(method="POST", Origin=origin))

    def test_get_origin_optional_but_must_match_if_present(self):
        self.assertTrue(self.authorized())
        self.assertTrue(self.authorized(Origin="https://10.42.0.1:8833"))
        self.assertFalse(self.authorized(Origin="https://example.com"))



class TestVideoConnection(unittest.TestCase):
    def test_keep_alive_only_for_reads(self):
        import http.client
        from argus_avoidance.v33.manual import ManualHandler, Server
        server = Server(("127.0.0.1", 0), ManualHandler)
        server.local = False
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        client = http.client.HTTPConnection(*server.server_address, timeout=2)
        try:
            client.request("GET", "/")
            self.assertIn(b'data-direct="1"', client.getresponse().read())
            first = client.sock
            self.assertIsNotNone(first)
            client.request("GET", "/control.js")
            self.assertIn(b"presentFrame", client.getresponse().read())
            self.assertIs(first, client.sock)
            client.request("POST", "/drive", body=b"{}")
            reply = client.getresponse()
            self.assertEqual(reply.status, 401)
            self.assertTrue(reply.will_close)
            reply.read()
        finally:
            client.close()
            server.shutdown()
            server.server_close()
            worker.join(2)

if __name__ == "__main__":
    unittest.main()
