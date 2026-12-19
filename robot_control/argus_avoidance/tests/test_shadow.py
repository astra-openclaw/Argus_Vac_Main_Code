"""No hardware. Exercise the same session that consumes Pi bridge captures."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from argus_avoidance.c1 import C1Reader, Sweep, check_health
from argus_avoidance.rooms_v2 import Sensor, ROOMS
from argus_avoidance.v3.shadow import (Shadow, Measurement, DisabledDrive,
                                       inspect_floor, recovery_probe, run)


class WatchdogTests(unittest.TestCase):
    def test_report_health_code_little_endian(self):
        check_health(bytes(3))
        with self.assertRaisesRegex(OSError, 'protection stop.*status=2 error=0x0004'):
            check_health(bytes([2, 4, 0]))

    def reader(self, chunks):
        port = Mock(in_waiting=1)
        times = [0.]
        def read(_):
            times[0] += .11
            return next(chunks, b'')
        port.read.side_effect = read
        return C1Reader('fake', serial_factory=lambda **kw: port, clock=lambda: times[0])

    def test_no_first_revolution(self):
        reader = self.reader(iter([]))
        reader._read()
        self.assertIsNone(reader.latest)
        self.assertIn('timeout after sequence 0', reader.error)

    def test_bytes_without_revolutions_do_not_keep_old_scan_alive(self):
        start = bytes((5, 1, 0, 160, 15))
        node = bytes((6, 1, 0, 160, 15))
        for chunk in (b'', node*110, b'abc'):
            reader = self.reader(iter([start+node*110+start]+[chunk]*12))
            reader._read()
            self.assertIsNone(reader.latest)
            self.assertIn('timeout after sequence 1', reader.error)


class ShadowTests(unittest.TestCase):
    def setUp(self):
        self.room = ROOMS['doorway']
        self.sensor = Sensor(self.room, 1, .005)
        self.session = Shadow((7.5, .08, 0.), 20.)

    def sweep(self, i):
        return self.sensor.sweep(self.room.start, i+1, i*.2)

    def test_stale_cached_and_missing_latch_even_if_stream_recovers(self):
        for s in (None, self.sweep(0), Sweep(3, -1., -.9, (2.,)*72, 400)):
            sim = Shadow((7.5, .08, 0.), 20.)
            sim.tick(0., self.sweep(0))
            row = sim.tick(.2, s)
            self.assertEqual(row['state'], 'FAULT_STOP')
            self.assertIsNone(row['proposal'])
            with self.assertRaises(RuntimeError):
                sim.tick(.4, self.sweep(2))

    def test_bounded_recheck_has_no_motion_api(self):
        reader = Mock(latest=None)
        waits = []
        self.assertEqual(recovery_probe(reader, 0, -1., sleep=waits.append), 'still_faulted')
        self.assertEqual(len(waits), 5)
        class Stream:
            i = 0
            @property
            def latest(obj):
                obj.i += 1
                return self.sweep(obj.i)
        source = Stream()
        self.assertEqual(recovery_probe(source, 0, -1., lambda: source.i*.2,
                                        waits.append), 'fresh_again_restart_required')
        self.assertEqual(source.i, 3)

    def test_hold_then_cancel_no_reactivation(self):
        self.session.tick(0., self.sweep(0))
        with patch.object(self.session.pilot.grid, 'observe', return_value=False):
            hold = self.session.tick(.2, self.sweep(1))
        self.assertEqual(hold['state'], 'HOLD')
        self.assertIsNone(hold['proposal'])
        end = self.session.tick(.4, None, cancel=True)
        self.assertEqual(end['state'], 'CANCELLED')
        self.assertIsNone(end['proposal'])

    def test_no_feedback_never_synthesizes_translation(self):
        for i in range(91):
            row = self.session.tick(i*.2, self.sweep(i))
            self.assertFalse(row['progress'] or row['measured'] or row['drive_enabled'])
        self.assertEqual(row['state'], 'INCOMPLETE')
        self.assertFalse(self.session.pilot.grid.covered.any())
        self.assertIn('required_m', inspect_floor(self.session.pilot))
        with self.assertRaises(PermissionError):
            DisabledDrive().send('forward')

    def test_explicit_increment_and_nonfinite_measurement(self):
        self.session.tick(0., self.sweep(0))
        with patch.object(self.session.pilot, 'suggest', return_value=('forward', 90., 90.)):
            self.session.tick(.2, self.sweep(1))
        row = self.session.tick(.4, self.sweep(2), measurement=Measurement(.02, 0., False))
        self.assertTrue(row['measured'] and row['progress'])
        row = self.session.tick(.6, self.sweep(3), measurement=Measurement(math.nan, 0., False))
        self.assertEqual(row['state'], 'FAULT_STOP')

    def test_bad_timestamp_still_writes_fault_and_replay(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            profile = root/'profile.json'
            profile.write_text('{"front_deg":7.5,"sensor_x":0.08,"sensor_y":0}')
            args = SimpleNamespace(folder=root/'live', profile=profile, seconds=5, replay=None)
            bad = Sweep(2, math.nan, 1., (2.,)*72, 400)
            with patch('argus_avoidance.v3.shadow.BridgeC1Reader', return_value=Mock(latest=bad)), \
                    patch('argus_avoidance.v3.shadow.recovery_probe', return_value='still_faulted'), \
                    patch('builtins.print', wraps=print):
                run(args)
                args.replay = root/'live'/'capture.jsonl'
                args.folder = root/'replay'
                run(args)
            for name in ['live', 'replay']:
                row = json.loads((root/name/'summary.json').read_text())['final']
                self.assertEqual(row['state'], 'FAULT_STOP')
                self.assertEqual(row['fault'], 'invalid_timestamp')
                self.assertIsNone(row['proposal'])
