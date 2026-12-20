"""Deterministic nearest-segment ties for small registration clouds."""
import math
import unittest

import numpy as np

from argus_avoidance.v3.relative import _nearest


class RelativeTieTests(unittest.TestCase):
    def test_tie_cannot_cross_inlier_threshold(self):
        limit = .045
        distances = np.sqrt(limit**2 + np.array([1e-16, -1e-16]))
        segments = (np.column_stack((np.zeros(2), distances)),
                    np.array([[1., 0.], [-1., 0.]]),
                    np.array([[0., 1.], [0., -1.]]), np.array([.2, .2]))
        for count in (179, 180):
            normal, _, squared = _nearest(np.zeros((count, 2)), segments, limit)
            self.assertTrue(np.all(normal[:, 1] == -1.))
            self.assertTrue(np.all(squared < limit**2))

    def nearest(self, difference):
        first_distance = math.sqrt(.01**2 + difference)
        segments = (
            np.array([[0., first_distance], [0., .01]]),
            np.array([[1., 0.], [-1., 0.]]),
            np.array([[0., 1.], [0., -1.]]),
            np.array([.2, .2]),
        )
        normal, residual, dist2 = _nearest(np.array([[0., 0.]]), segments, .045)
        return first_distance, normal[0], residual[0], dist2[0]

    def test_near_tie_uses_first_segment_and_preserves_distance(self):
        first_distance, normal, residual, dist2 = self.nearest(1e-16)
        np.testing.assert_array_equal(normal, [0., 1.])
        self.assertEqual(residual, -first_distance)
        self.assertEqual(dist2, first_distance**2)
        self.assertGreater(dist2, .01**2)

    def test_distinct_distance_uses_nearest_segment(self):
        _, normal, residual, dist2 = self.nearest(1e-9)
        np.testing.assert_array_equal(normal, [0., -1.])
        self.assertEqual(residual, .01)
        self.assertEqual(dist2, .01**2)
