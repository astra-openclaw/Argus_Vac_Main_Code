"""Offline geometry contracts only; no hardware, timing or stopping validation.

These are synthetic dimensions, not robot calibration.  A positive result must
certify the whole route, but a conservative bound need not equal the true gap.
"""

from dataclasses import FrozenInstanceError
import math
import unittest

from argus_avoidance.c1 import Sweep
from argus_avoidance.clearance_v2 import Envelope, clearance


DIMENSIONS = dict(front=0.20, rear=0.15, half_width=0.16,
                  margin=0.03, horizon=0.35)


def scan(*hits, fill=4.0, yaw=0.0, x=0.0, y=0.0):
    """Raw C1 bin i spans yaw - 5*(i+1) to yaw - 5*i degrees."""
    ranges = [fill] * 72
    for index, depth in hits:
        ranges[index] = depth
    return Sweep(1, 1.0, 1.1, tuple(ranges), 720).scan(front_deg=yaw, x=x, y=y)


class EnvelopeTests(unittest.TestCase):
    def test_all_dimensions_required_and_frozen(self):
        for field in DIMENSIONS:
            with self.subTest(field=field), self.assertRaises(TypeError):
                Envelope(**{k: v for k, v in DIMENSIONS.items() if k != field})
        envelope = Envelope(**DIMENSIONS)
        with self.assertRaises(FrozenInstanceError):
            envelope.margin = 0.0

    def test_dimensions_positive_and_finite(self):
        for field in DIMENSIONS:
            for bad in (0.0, -0.01, math.nan, math.inf, -math.inf):
                with self.subTest(field=field, bad=bad), self.assertRaises(
                        (ValueError, TypeError)):
                    Envelope(**{**DIMENSIONS, field: bad})


class ClearanceTests(unittest.TestCase):
    def check_routes(self, sweep, **changes):
        result = clearance(sweep, Envelope(**{**DIMENSIONS, **changes}))
        self.assertIsInstance(result, dict)
        self.assertEqual(set(result), {'forward', 'left', 'right'})
        for route, gap in result.items():
            self.assertNotIsInstance(gap, bool)
            self.assertTrue(math.isfinite(gap), (route, gap))
        return result

    def test_uniform_open_space_has_finite_metric_bounds(self):
        for depth in (1.0, 12.0):
            gaps = self.check_routes(scan(fill=depth))
            # Each route reaches at least the tip of its margin-padded nose.
            for gap in gaps.values():
                self.assertGreater(gap, 0)
                self.assertLessEqual(gap, depth - 0.58 + 1e-12)

    def test_minimum_valid_depth_inside_body_blocks_all(self):
        gaps = self.check_routes(scan((32, 0.05)))
        for gap in gaps.values():
            self.assertLessEqual(gap, 0)

    def test_straight_exit_after_quarter_turn_is_directional(self):
        # With yaw +2.5, raw bins 54 and 18 point left and right. At
        # 0.50 m both are beyond any corner during the pivot itself.
        for index, blocked, clear in ((54, 'left', 'right'), (18, 'right', 'left')):
            with self.subTest(index=index):
                gaps = self.check_routes(scan((index, 0.50), yaw=2.5))
                self.assertLessEqual(gaps[blocked], 0)
                self.assertGreater(gaps[clear], 0)
                self.assertGreater(gaps['forward'], 0)

    def test_forward_horizon_is_added_once_to_nose(self):
        sweep = scan((0, 0.50), yaw=2.5)
        gaps = self.check_routes(sweep)
        self.assertLessEqual(gaps['forward'], 0)
        self.assertGreater(gaps['left'], 0)
        self.assertGreater(gaps['right'], 0)
        self.assertGreater(self.check_routes(sweep, horizon=0.10)['forward'], 0)

    def test_forward_does_not_sweep_a_corner_radius_sideways(self):
        # 35..40 degrees: even the nearest edge has y >= 0.264 m,
        # outside the translated strip (0.19), inside a broad disc sweep.
        gaps = self.check_routes(scan((64, 0.46)))
        self.assertGreater(gaps['forward'], 0)

    def test_sensor_offset_and_yaw_in_axle_frame(self):
        # Bin 18 now looks forward. From behind the axle it sees a point
        # at (0.50, 0.10), even though its measured range exceeds 0.58.
        front = self.check_routes(scan((18, 0.62), yaw=92.5, x=-0.12, y=0.10))
        self.assertLessEqual(front['forward'], 0)
        # Bin 0 looks right, from the left side of the body.
        side = self.check_routes(scan((0, 0.65), yaw=-87.5, x=0.10, y=0.14))
        self.assertLessEqual(side['right'], 0)
        self.assertGreater(side['left'], 0)
        self.assertGreater(side['forward'], 0)

    def test_intermediate_rear_corner_sweep_includes_margin(self):
        # At +/-atan2(0.16, 0.15) one rear corner points straight aft.
        # Its padded radius is ~0.2493 m; neither endpoint pose reaches
        # this return. Testing just the initial and final boxes misses it.
        gaps = self.check_routes(scan((36, 0.248), yaw=2.5))
        self.assertGreater(gaps['forward'], 0)
        self.assertLessEqual(gaps['left'], 0)
        self.assertLessEqual(gaps['right'], 0)

    def test_strict_contact_and_upper_bound_on_gap(self):
        contact = 0.20 + 0.35 + 0.03
        for depth in (contact, contact - 0.01):
            with self.subTest(depth=depth):
                gaps = self.check_routes(scan((0, depth), yaw=2.5))
                self.assertLessEqual(gaps['forward'], 0)
        gaps = self.check_routes(scan((0, 0.70), yaw=2.5))
        self.assertGreater(gaps['forward'], 0)
        self.assertLessEqual(gaps['forward'], 0.70 - contact + 1e-12)

    def test_bin_edge_intrudes_even_when_centre_ray_misses(self):
        # 20..25 degrees: the centre return has y=0.205 (>0.19),
        # but the 20-degree edge reaches (0.503, 0.183) inside the strip.
        for index in (67, 4):  # mirrored about the forward axis
            with self.subTest(index=index):
                gaps = self.check_routes(scan((index, 0.535)))
                self.assertLessEqual(gaps['forward'], 0)


if __name__ == '__main__':
    unittest.main()
