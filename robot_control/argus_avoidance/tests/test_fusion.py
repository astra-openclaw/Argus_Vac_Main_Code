import math
import unittest
import numpy as np

from argus_avoidance.v3.fusion import EndpointMap, consistent


class FusionTests(unittest.TestCase):
    def test_reobservation_after_forward_move_and_occlusion(self):
        grid = EndpointMap()
        grid.observe(1., np.array([[1.02, .12], [1.03, .12]]), (0., 0., 0.))
        self.assertEqual(grid.summary()['repeated_cells'], 0)
        grid.observe(1.2, np.array([[.97, .12]]), (.05, 0., 0.))
        grid.observe(1.4, np.array([[.80, -.12]]), (.05, 0., 0.))
        self.assertEqual(grid.summary()['history_only_repeated'], 1)
        self.assertEqual(grid.summary()['observed_cells'], 2)
        grid.expire(3.21)
        self.assertEqual(grid.summary()['observed_cells'], 1)
        self.assertEqual(grid.summary()['repeated_cells'], 0)

    def test_transform_and_disagreement(self):
        start = (.02, .01, math.pi/2)
        step = (.03, 0., 0.)
        self.assertTrue(consistent(start, step, (.02, .04, math.pi/2)))
        self.assertFalse(consistent(start, step, (.05, .01, math.pi/2)))
        self.assertFalse(consistent(start, step, (.02, .04, math.pi/2+.04)))

    def test_duplicate_cannot_reinforce_a_hit(self):
        grid = EndpointMap()
        pts = np.array([[.51, 0.]])
        grid.observe(1., pts, (0., 0., 0.))
        with self.assertRaises(ValueError):
            grid.observe(1., pts, (0., 0., 0.))
        self.assertEqual(grid.summary()['repeated_cells'], 0)
