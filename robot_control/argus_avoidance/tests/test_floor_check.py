"""Synthetic stopped checks only."""
import unittest
from unittest.mock import patch

from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.floor_check import CAMERA, STATE, check, stationary


class FloorTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.index = 0
        self.state = dict(mode='stopped', follow_pending=False, left=0, right=0,
                          epoch=1, boot_id=2, guard='clear', guard_latched=False)
        self.camera = dict(state='clear', processing_ms=5.)
        self.room = ROOMS['doorway']
        self.sensor = Sensor(self.room, 1, .005)

    @property
    def latest(self):
        self.index += 1
        return self.sensor.sweep(self.room.start, self.index, self.now)

    def fetch(self, url):
        self.assertIn(url, (CAMERA, STATE))
        if url == STATE:
            return self.state
        return dict(self.camera, captured_at=self.now-.04)

    def sleep(self, delta):
        self.now += delta

    def sample(self, fetch=None):
        return check(dict(front_deg=7.5, sensor_x=.08, sensor_y=0.), self,
                     fetch or self.fetch, lambda: self.now, self.sleep, lambda: self.now)

    def test_motion_pending_or_missing_identity_rejected(self):
        for values in (dict(left=1), dict(right=False), dict(follow_pending=True),
                       dict(boot_id=None), dict(epoch=False), dict(mode='auto')):
            with self.assertRaises(ValueError):
                stationary(dict(self.state, **values))

    def test_new_owner_ends_check(self):
        def change(url):
            if self.index >= 5:
                self.state['epoch'] = 2
            return self.fetch(url)
        with self.assertRaisesRegex(ValueError, 'ownership'):
            self.sample(change)

    def test_expired_calibration_and_transient_guard_latch(self):
        def change(url):
            if self.index == 5:
                self.state['guard_latched'] = True
                self.camera.update(state='fault', reason='Floor calibration expired')
            else:
                self.state['guard_latched'] = False
                self.camera.update(state='clear')
            return self.fetch(url)
        row = self.sample(change)
        self.assertIn('Floor calibration expired', row['issues'])
        self.assertTrue(any('latched' in item for item in row['issues']))
        self.assertEqual(row['result'], 'BLOCKED')

    def test_registration_failure_preserves_other_issues_and_stops(self):
        self.state.update(guard='unavailable')
        self.camera.update(state='fault', reason='Floor calibration expired')
        for fit, detail in ((None, 'Insufficient straight wall support'),
                            ((0., ([(1., 4)], [])), 'Missing wall-normal axis: Y')):
            with self.subTest(detail=detail), patch(
                    'argus_avoidance.v3.registration.walls', return_value=fit) as match:
                self.index = 0
                row = self.sample()
                match.assert_called_once()
                self.assertEqual(self.index, 1)
                self.assertEqual(row['result'], 'BLOCKED')
                self.assertFalse(row['drive_enabled'])
                self.assertEqual(set(row['issues']), {
                    'Scan check failed: registration', detail, 'Floor calibration expired',
                    'ESP32 guard unavailable, blocked or latched'})

    def test_lost_anchor_is_distinct_from_missing_axis(self):
        with patch('argus_avoidance.v3.registration.correction', return_value=None):
            row = self.sample()
        self.assertEqual(row['ticks'], 2)
        self.assertEqual(row['result'], 'BLOCKED')
        self.assertEqual(set(row['issues']), {'Scan check failed: registration',
                                             'No unambiguous position correction'})

    def test_clear_fixture_is_never_drive_permission(self):
        probe = dict(start_free=1, possible_cells=12, strips=3, candidates=1)
        with patch('argus_avoidance.v3.floor_check.inspect_floor', return_value=probe):
            row = self.sample()
        self.assertEqual(row['result'], 'STATIONARY_CHECK_ONLY')
        self.assertFalse(row['drive_enabled'])
