"""Static, synthetic geometry; no simulator, scan, or navigation dependencies."""

import json
import math
from types import SimpleNamespace
import unittest

from argus_avoidance.clearance_v2 import Envelope
from argus_avoidance.score_v2 import Scorer


def scorer(boxes=(), posts=(), start=(.5, .5, 0.)):
    room = SimpleNamespace(width=2., height=2., start=start, boxes=boxes, posts=posts)
    return Scorer(room, Envelope(.22, .18, .19, .04, .32))


class PhysicalGapTests(unittest.TestCase):
    def test_asymmetric_body_walls_and_minimum(self):
        score = scorer()
        self.assertAlmostEqual(score.update((.3, 1, 0)), .12)
        self.assertAlmostEqual(score.update((.3, 1, math.pi)), .08)
        self.assertAlmostEqual(score.update((1, .3, math.pi/2)), .12)
        self.assertAlmostEqual(score.update((1, .3, 0)), .11)
        self.assertAlmostEqual(score.report()['min_clearance_m'], .08)
        self.assertAlmostEqual(score.update((1, 1.7, math.pi/4)),
                               .3 - .41/math.sqrt(2))
        self.assertEqual(score.update((1.78, 1, 0)), 0.)
        self.assertEqual(score.update((.1, 1, 0)), 0.)
        score.update((1, 1, 0))
        self.assertEqual(score.report()['min_clearance_m'], 0.)

    def test_post_corner_distance_and_tangency(self):
        score = scorer(posts=((1.25, 1.23, .02),))
        self.assertAlmostEqual(score.update((1, 1, 0)), .03)
        score = scorer(posts=((1., 1.27, .05),))
        self.assertAlmostEqual(score.update((1, 1, 0)), .03)
        self.assertEqual(score.update((1, 1, math.pi/2)), 0.)
        self.assertEqual(score.update((1, 1.27, 0)), 0.)

    def test_box_true_euclidean_gap_and_rotated_separating_axis(self):
        score = scorer(boxes=((1.25, 1.23, 1.4, 1.4),))
        self.assertAlmostEqual(score.update((1, 1, 0)), .05)
        score = scorer(boxes=((1.2, 1.2, 1.4, 1.4),))
        # World projections overlap, but the nearest box corner is ahead.
        self.assertAlmostEqual(score.update((1, 1, math.pi/4)), math.sqrt(.08) - .22)
        self.assertEqual(score.update((1.1, 1.1, math.pi/4)), 0.)

    def test_crossing_edges_and_containment(self):
        for box in ((.4, .99, 1.6, 1.01), (.99, .99, 1.01, 1.01),
                    (.6, .6, 1.4, 1.4), (1.22, .9, 1.5, 1.1)):
            with self.subTest(box=box):
                score = scorer(boxes=(box,))
                self.assertEqual(score.update((1, 1, 0)), 0.)
                self.assertEqual(score.report()['covered_cells'], 0)

    def test_invalid_pose_rejected(self):
        with self.assertRaises(ValueError):
            scorer().update((1, math.nan, 0))


class CoverageTests(unittest.TestCase):
    def test_reference_inflation_swath_and_json(self):
        score = scorer()
        report = score.report()
        json.dumps(report, allow_nan=False)
        self.assertIsNone(report['min_clearance_m'])
        # 40 cells, four excluded per wall, one restored per wall by strip.
        self.assertEqual(report['reachable_cells'], 34**2)
        self.assertEqual(report['coverage_pct'], 0.)
        self.assertEqual(report['repeat_pct'], 0.)
        score.update((1.025, 1.025, 0))
        report = score.report()
        self.assertAlmostEqual(report['coverage_pct'], 300 / 34**2)
        json.dumps(report, allow_nan=False)

    def test_flood_excludes_space_beyond_too_narrow_gap(self):
        score = scorer(boxes=((1., 0., 1.05, 1.7),))
        score.update((1.5, 1., 0))
        self.assertEqual(score.report()['covered_cells'], 0)
        self.assertGreater(score.report()['reachable_cells'], 0)
        self.assertLess(score.report()['reachable_cells'], 34**2 / 2)
        score.update((.5, 1., 0))
        self.assertGreater(score.report()['covered_cells'], 0)
        self.assertLess(scorer(posts=((1., 1., .1),)).report()['reachable_cells'], 34**2)

    def test_blocked_start_does_not_snap_across_room(self):
        score = scorer(posts=((.5, .5, .1),))
        self.assertEqual(score.report()['reachable_cells'], 0)
        score.update((1, 1, 0))
        self.assertEqual(score.report()['coverage_pct'], 0.)

    def test_lateral_strip_rotates_through_axle(self):
        score = scorer()
        score.update((1.025, 1.025, 0))
        score.update((1.025, 1.075, 0))  # one new cell along strip
        self.assertEqual(score.report()['covered_cells'], 4)
        score.update((1.025, 1.075, math.pi/2))  # two new lateral cells
        self.assertEqual(score.report()['covered_cells'], 6)
        self.assertEqual(score.report()['repeat_pct'], 0.)

    def test_stationary_and_slow_samples_are_one_pass_until_reentry(self):
        score = scorer()
        for step in range(11):
            for _ in range(10):
                score.update((1.025 + step*.005, 1.025, 0))
        self.assertEqual(score.report()['covered_cells'], 6)
        self.assertEqual(score.report()['repeat_pct'], 0.)
        for step in reversed(range(11)):
            score.update((1.025 + step*.005, 1.025, 0))
        self.assertEqual(score.report()['covered_cells'], 6)
        self.assertEqual(score.report()['cell_passes'], 9)
        self.assertAlmostEqual(score.report()['repeat_pct'], 100/3)
