"""Independent ruler values are scoring inputs only."""
import math
import unittest
from unittest.mock import patch

import numpy as np

from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.dense_audit import audit
from argus_avoidance.v3.offset_study import compare_offset, estimate
from argus_avoidance.v3.relative import Match, _nearest, _segments, cloud
from argus_avoidance.v3.scan_study import sector_minima
from argus_avoidance.v3.shadow import record


class OffsetTests(unittest.TestCase):
    def setUp(self):
        self.room = ROOMS['lounge']
        self.sensor = Sensor(self.room, 97, .005)
        self.before = self.sample(1, 0.)
        self.after = self.sample(21, .05)

    def sample(self, start, dx):
        x, y, yaw = self.room.start
        rows = []
        for sequence in range(start, start+4):
            now = sequence*.2
            sweep = self.sensor.sweep((x+dx, y, yaw), sequence, now)
            rows.append(dict(now=now, sweep=record(sweep)))
        return [7.5, .08, 0.], rows

    def test_known_forward_and_blind_reference(self):
        result = compare_offset(self.before, self.after, 50.)
        measured = result['sectors']
        self.assertGreaterEqual(measured['matched'], 3)
        self.assertAlmostEqual(measured['forward_mm']['median'], 50., delta=5.)
        self.assertFalse(result['drive_enabled'])
        self.assertNotIn('detail', result)
        changed = compare_offset(self.before, self.after, 25.)['sectors']
        self.assertEqual(measured['forward_mm'], changed['forward_mm'])
        self.assertAlmostEqual(changed['signed_forward_error_mm']['median'], 25., delta=5.)

    def test_uneven_sampling_keeps_nearest_per_sector(self):
        degrees = (np.arange(500)+.5)*.72
        distances = self.sensor.rays(self.room.start, np.radians(7.5-degrees))
        expected = [min(d for angle, d in zip(degrees, distances) if int(angle//5) == k)
                    for k in range(72)]
        np.testing.assert_array_equal(sector_minima(distances, degrees), expected)

    def test_dense_pruning_matches_exhaustive_inliers(self):
        degrees = (np.arange(500)+.5)*.72
        rays = self.sensor.rays(self.room.start, np.radians(7.5-degrees))
        reference = cloud(rays, degrees, (7.5, .08, 0.))
        edges = _segments(reference)
        query = reference + [.035, -.02]
        query[:4] = [[0., 0.], [-1., 1e-12], [-1., -1e-12], [10., 0.]]
        for limit in (.035, .045, .11):
            result = _nearest(query, edges, limit)
            brute = [_nearest(chunk, edges, limit) for chunk in np.split(query, 5)]
            expected = [np.concatenate(column) for column in zip(*brute)]
            valid = expected[2] < limit**2
            np.testing.assert_array_equal(result[2] < limit**2, valid)
            for actual, exact in zip(result, expected):
                np.testing.assert_allclose(actual[valid], exact[valid], atol=1e-12)

    def test_identical_asymmetric_views_have_zero_offset(self):
        for ref, cur in zip(self.before[1], self.after[1]):
            cur['sweep']['ranges'] = ref['sweep']['ranges']
        result = compare_offset(self.before, self.after, 0.)['sectors']
        for key in ('forward_mm', 'left_mm', 'yaw_deg'):
            self.assertEqual(result[key]['median'], 0.)

    def test_large_reference_does_not_expand_search_or_replace_pose(self):
        other = self.sample(21, .15)
        other[1][0]['sweep']['nodes'] *= 2
        large = compare_offset(self.before, other, 150.)
        self.assertTrue(large['outside_local_window'])
        self.assertEqual(large['stationary_controls'][1]['high_node_counts'], 1)
        self.assertAlmostEqual(large['front_range_reduction_mm'], 150., delta=7.)
        self.assertIsNone(large['sectors']['forward_mm'])
        self.assertEqual(large['sectors']['outcomes'],
                         compare_offset(self.before, other, 5.)['sectors']['outcomes'])

    def test_bad_or_reused_recordings_rejected(self):
        for second in (self.before, (self.after[0], self.after[1][:-1]),
                       ([5., .08, 0.], self.after[1])):
            with self.assertRaises(ValueError):
                compare_offset(self.before, second, 50.)
        self.after[1][-1]['sweep']['ranges'][9] = None
        with self.assertRaisesRegex(ValueError, 'incomplete'):
            compare_offset(self.before, self.after, 50.)
        with self.assertRaises(ValueError):
            compare_offset(self.before, self.after, math.nan)

    def test_failed_matches_never_count_as_zero_motion(self):
        with patch('argus_avoidance.v3.offset_study.align', return_value=Match('low_overlap')):
            result = estimate([1, 2], [3, 4], 50.)
        self.assertEqual(result['outcomes'], {'low_overlap': 2})
        self.assertIsNone(result['forward_mm'])
        self.assertIsNone(result['signed_forward_error_mm'])

    def test_dense_audit_keeps_unknown_bins_and_reports_internal_gaps(self):
        pose, rows = self.before
        for row in rows:
            distances = row['sweep']['ranges']
            row['returns'] = [(i+.5, distances[i//5], 1) for i in range(360)]
        rows[0]['sweep']['ranges'][0] = None
        del rows[0]['returns'][:5]
        del rows[1]['returns'][:3]
        result = audit(pose, rows)
        self.assertEqual(result['outcomes'], {'incomplete': 1, 'missing_arc': 1, 'eligible': 2})
        self.assertEqual(result['largest_gap_deg'], [1., 6.])
        self.assertFalse(result['drive_enabled'])
        rows[0]['sweep']['ranges'][0] = 4.
        with self.assertRaisesRegex(ValueError, 'disagrees'):
            audit(pose, rows)
