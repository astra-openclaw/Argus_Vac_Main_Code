"""Motor-free acquisition, replay and small-motion experiments."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

import numpy as np

from argus_avoidance.c1 import C1Reader, Revolution
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.relative import align, binned, cloud
from argus_avoidance.v3.scan_study import read, study
from argus_avoidance.v3.stationary_capture import capture

POSE = (7.5, .08, 0.)
PROFILE = dict(front_deg=7.5, sensor_x=.08, sensor_y=0.)


class AcquisitionTests(unittest.TestCase):
    def test_optional_detail_preserves_minima_and_clears_on_timeout(self):
        start = bytes((5, 1, 0, 160, 15))  # 0 deg, 1 m
        near = bytes((6, 129, 0, 208, 7))  # 1 deg, .5 m
        invalid = bytes((2, 1, 0, 144, 1))  # quality 0
        for enabled in (False, True):
            port = Mock(in_waiting=1)
            now = [0.]
            reader = C1Reader('fake', serial_factory=lambda **_: port,
                              clock=lambda: now[0], keep_returns=enabled)
            snapshots = []
            def chunk(_):
                now[0] += .1
                if now[0] == .1:
                    return start+near*98+invalid+start
                snapshots.append((reader.latest, reader.detail))
                return b''
            port.read.side_effect = chunk
            reader._read()
            sweep, detail = snapshots[0]
            self.assertEqual(sweep.nodes, 100)
            self.assertEqual(sweep.ranges[0], .5)
            self.assertTrue(all(math.isnan(v) for v in sweep.ranges[1:]))
            if enabled:
                self.assertIs(detail.sweep, sweep)
                self.assertEqual(detail.returns, ((0., 1., 1),)+((1., .5, 1),)*98)
            else:
                self.assertIsNone(detail)
            self.assertIn('timeout', reader.error)
            self.assertIsNone(reader.latest)
            self.assertIsNone(reader.detail)


class ReplayTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.room = ROOMS['lounge']
        self.sensor = Sensor(self.room, 37, .005)
        self.state = dict(mode='stopped', follow_pending=False, left=0, right=0,
                          epoch=10, boot_id=55)
        self.tick = 0

    @property
    def latest(self):
        self.tick += 1
        return self.sensor.sweep(self.room.start, self.tick, self.now)

    @property
    def detail(self):
        rays = self.sensor.rays(self.room.start)
        # Replay the same geometry, including multiple nodes in each bin.
        from dataclasses import replace
        sweep = replace(self.latest, ranges=tuple(rays.reshape(72, 5).min(1).tolist()))
        return Revolution(sweep, tuple((i+.5, r, 1) for i, r in enumerate(rays.tolist())))

    def sleep(self, delta):
        self.now += delta

    def sample(self, detailed=False):
        return capture(PROFILE, self, 3, lambda: self.state, lambda: self.now,
                       self.sleep, detailed=detailed)

    def test_capture_round_trip_and_legacy_jsonl(self):
        data = self.sample()
        with TemporaryDirectory() as folder:
            path = Path(folder)/'capture.jsonl'
            path.write_text(json.dumps(data))
            result = study(*read(path))
            self.assertEqual(result['to_first'], {'matched': 2})
            self.assertFalse(result['drive_enabled'])
            self.assertIsNone(result['detailed_to_first'])
            path.write_text('\n'.join(map(json.dumps, [dict(pose=POSE, seconds=8),
                                                       *data['rows']])))
            self.assertEqual(study(*read(path)), result)

    def test_capture_checks_ownership_after_last_sweep(self):
        states = iter([self.state]*3 + [dict(self.state, epoch=11)])
        with self.assertRaisesRegex(ValueError, 'changed'):
            capture(PROFILE, self, 3, lambda: next(states), lambda: self.now, self.sleep)

    def test_missing_sectors_counted_but_not_merged(self):
        rows = self.sample()['rows']
        for row in rows[1:]:
            row['sweep']['ranges'][38] = None
        report = study(POSE, rows)
        self.assertEqual(report['stream_fault'], 'incomplete')
        self.assertEqual(report['missing_bins'], {38: 2})
        self.assertEqual((report['sweeps'], report['recorded']), (1, 3))
        self.assertEqual(report['to_first'], {})

    def test_reset_stale_and_error_are_terminal(self):
        rows = self.sample()['rows']
        second = rows[1]
        for item, reason in [
            (dict(second, error='bridge_unavailable'), 'bridge_error_or_cancel'),
            (dict(second, now=second['now']+.4), 'poll_deadline'),
            (dict(second, sweep=dict(second['sweep'], sequence=1)), 'duplicate_or_reset'),
            (dict(second, sweep=dict(second['sweep'], started=0)), 'stale_or_clock')]:
            report = study(POSE, [rows[0], item, rows[2]])
            self.assertEqual(report['stream_fault'], reason)
            self.assertEqual(report['sweeps'], 1)

    def test_exact_returns_must_reproduce_bin_minima(self):
        rows = json.loads(json.dumps(self.sample(detailed=True)))['rows']
        self.assertEqual(study(POSE, rows)['detailed_to_first'], {'matched': 2})
        rows[1]['sweep']['ranges'][0] += .02
        with self.assertRaisesRegex(ValueError, 'reproduce'):
            study(POSE, rows)


class MatchTests(unittest.TestCase):
    def test_known_motion_and_unrelated_scan(self):
        room = ROOMS['lounge']
        sensor = Sensor(room, 97, .005)
        def scan(pose):
            return binned(sensor.sweep(pose, 1, 1.), POSE)
        x, y, _ = room.start
        ref = scan(room.start)
        fit = align(ref, scan((x+.04, y-.03, math.radians(2.))))
        self.assertEqual(fit.reason, 'matched')
        u, v, theta = fit.pose
        self.assertLess(math.hypot(u-.04, v+.03), .008)
        self.assertLess(abs(math.degrees(theta)-2), .5)
        self.assertIsNone(align(ref, scan((x+.25, y+.15, .3))).pose)

    def test_repeated_surfaces_with_shifted_sampling(self):
        def repeated(offset):
            degrees = np.arange(72)*5+1.3*np.sin(np.arange(72))+offset
            a = np.radians(degrees)
            distances = 1.35+.25*np.cos(2*a)+.1*np.sin(4*a)+.011*np.sin(3*a)
            return cloud(distances, degrees, (0., 0., 0.))
        self.assertEqual(align(repeated(0), repeated(1)).reason, 'rotational_alias')

    def test_large_circular_surface_does_not_establish_heading(self):
        points = cloud([3.]*72, np.arange(72)*5+2.5, POSE)
        self.assertIsNone(align(points, points).pose)

    def test_sparse_angles_cannot_bridge_missing_arc(self):
        with self.assertRaisesRegex(ValueError, 'Missing arc'):
            cloud([1.]*60, np.arange(60)*5, POSE)
