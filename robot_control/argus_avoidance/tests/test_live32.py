"""Stationary preview fault boundaries with simulated bridge data."""
import unittest
from unittest.mock import patch

from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.live32 import preview
from argus_avoidance.v3.relative import Match


class LiveTests(unittest.TestCase):
    def setUp(self):
        self.now = 1.
        self.room = ROOMS['lounge']
        self.sensor = Sensor(self.room, 37, .005)
        self.index = 0
        self.state = dict(mode='stopped', follow_pending=False, epoch=1, boot_id=9,
                          left=0, right=0)

    @property
    def latest(self):
        self.index += 1
        return self.sensor.sweep(self.room.start, self.index, self.now)

    def sleep(self, delta):
        self.now += delta

    def sample(self):
        return preview(dict(front_deg=7.5, sensor_x=.08, sensor_y=0.), self, 3,
                       lambda: self.state, lambda: self.now, self.sleep)

    def test_epoch_change_during_match_invalidates_result(self):
        def stop(*args):
            self.state['epoch'] += 1
            return Match('matched', (0., 0., 0.))
        with patch('argus_avoidance.v3.live32.align', side_effect=stop):
            with self.assertRaisesRegex(ValueError, 'Controller changed'):
                self.sample()
        self.assertEqual(self.index, 2)

    def test_pair_cannot_hide_lost_reference(self):
        good = Match('matched', (0., 0., 0.))
        with patch('argus_avoidance.v3.live32.align',
                   side_effect=[good, Match('low_overlap'), good]):
            report = self.sample()
        self.assertEqual(report['result'], 'INCONCLUSIVE')
        self.assertEqual(report['comparisons'], {'matched': 1, 'reference_low_overlap': 1})
        self.assertEqual(report['endpoint_map']['accepted'], 2)
        self.assertFalse(report['drive_enabled'])

    def test_disagreement_does_not_add_evidence(self):
        good = Match('matched', (0., 0., 0.))
        with patch('argus_avoidance.v3.live32.align',
                   side_effect=[good, Match('matched', (.04, 0., 0.)), good]):
            report = self.sample()
        self.assertEqual(report['comparisons']['pose_disagreement'], 1)
        self.assertEqual(report['endpoint_map']['accepted'], 2)

    def test_compute_delay_invalidates_fresh_input(self):
        def slow(*args):
            self.now += .25
            return Match('matched', (0., 0., 0.))
        with patch('argus_avoidance.v3.live32.align', side_effect=slow):
            with self.assertRaisesRegex(ValueError, 'Stale result'):
                self.sample()

    def test_refresh_failure_cannot_reuse_older_sample(self):
        from dataclasses import replace
        from unittest.mock import Mock, PropertyMock
        first = self.latest
        reader = Mock()
        type(reader).latest = PropertyMock(side_effect=[
            replace(first, started=1.06, finished=1.16), None])
        with self.assertRaisesRegex(ValueError, 'missing'):
            preview(dict(front_deg=7.5, sensor_x=.08, sensor_y=0.), reader, 3,
                    lambda: self.state, lambda: self.now, self.sleep)
