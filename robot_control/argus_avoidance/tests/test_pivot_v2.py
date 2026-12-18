"""Offline C1 pivot contracts. Dimensions are synthetic, not calibration."""

import math
import unittest

from argus_avoidance.c1 import Sweep
from argus_avoidance.clearance_v2 import Envelope, clearance
from argus_avoidance.pivot_v2 import pivot_gap


BODY = Envelope(front=0.20, rear=0.15, half_width=0.15,
                margin=0.03, horizon=0.35)
RADIUS = math.hypot(0.20, 0.15) + 0.03


def scan(*hits, fill=4.0, yaw=0.0, x=0.0, y=0.0, count=72):
    """Bin i covers yaw - 5*(i+1) through yaw - 5*i degrees."""
    ranges = [fill] * count
    for i, depth in hits:
        ranges[i] = depth
    return Sweep(1, 1.0, 1.1, tuple(ranges), 720).scan(front_deg=yaw, x=x, y=y)


class PivotGapTests(unittest.TestCase):
    def gap(self, observation, travel=BODY.horizon, body=BODY):
        gap = pivot_gap(observation, body, travel)
        self.assertNotIsInstance(gap, bool)
        self.assertTrue(math.isfinite(gap))
        return gap

    def test_open_metric_bound(self):
        for depth in (1.5, 12.0):
            with self.subTest(depth=depth):
                gap = self.gap(scan(fill=depth))
                self.assertGreater(gap, 0)
                self.assertLessEqual(gap, depth - BODY.horizon - RADIUS + 1e-12)

    def test_forward_contact_depends_on_requested_travel(self):
        observation = scan((0, BODY.horizon + RADIUS), yaw=2.5)
        self.assertGreater(self.gap(observation, travel=0.08), 0)
        self.assertLessEqual(self.gap(observation), 0)

    def test_initial_disk_includes_longer_end_and_margin(self):
        rear_long = Envelope(front=0.15, rear=0.20, half_width=0.15,
                             margin=0.03, horizon=0.35)
        # Aft return outside the unpadded disk and the final disk.
        for body in (BODY, rear_long):
            with self.subTest(body=body):
                self.assertLessEqual(self.gap(scan((36, 0.275), yaw=2.5),
                                              body=body), 0)

    def test_clockwise_bins_and_mount_translation(self):
        # Bin 12 is centred at +30 degrees. From (-.12, -.13) its
        # centre hit is (.504, .230), within .28 of the final axle.
        hit = (12, 0.72)
        self.assertLessEqual(self.gap(scan(hit, yaw=92.5, x=-0.12, y=-0.13)), 0)
        # Rotate the same observation 180 degrees: now safely behind.
        self.assertGreater(self.gap(scan(hit, yaw=-87.5, x=-0.12, y=-0.13)), 0)

    def test_sector_edges_not_just_centre_rays(self):
        # At 20 degrees the hit is .278 m from the final axle; at
        # 22.5 degrees it is over .28 m away. Exercise either bin edge.
        for index in (4, 67):
            with self.subTest(index=index):
                self.assertLessEqual(self.gap(scan((index, 0.58))), 0)

    def test_between_axle_samples(self):
        # The 50-degree edge just cuts the disk at x ~= .235 m.
        # Both endpoints, the midpoint and a 1 cm axle grid miss it.
        depth = (RADIUS - 1e-6) / math.sin(math.radians(50))
        self.assertLessEqual(self.gap(scan((61, depth))), 0)

    def test_corridor_allows_forward_but_not_pivot(self):
        # Parallel walls at y = +/- .25 m. Use the nearest wall return
        # anywhere in each five-degree sector, capped at four metres.
        hits = []
        for i in range(72):
            lateral = max(abs(math.sin(math.radians(5 * k))) for k in (i, i + 1))
            hits.append((i, min(4.0, 0.25 / lateral)))
        observation = scan(*hits)
        self.assertGreater(clearance(observation, BODY)['forward'], 0)
        self.assertLessEqual(self.gap(observation), 0)

    def test_invalid_travel(self):
        # A horizon above 1 isolates True from an out-of-bounds distance.
        body = Envelope(front=0.20, rear=0.15, half_width=0.15,
                        margin=0.03, horizon=1.25)
        for bad in (True, False, 0, -0.01, math.inf, -math.inf, math.nan,
                    math.nextafter(body.horizon, math.inf)):
            with self.subTest(travel=bad), self.assertRaises(ValueError):
                pivot_gap(scan(), body, bad)

    def test_invalid_ranges_even_behind_axle(self):
        self.assertLessEqual(self.gap(scan((36, 0.05))), 0)
        for bad in (None, True, math.nan, math.inf, -math.inf, 0.049, 12.01):
            observation = scan((36, bad))
            with self.subTest(depth=bad), self.assertRaises(ValueError):
                pivot_gap(observation, BODY, BODY.horizon)

    def test_invalid_bin_count(self):
        for count in (71, 73):
            observation = scan(count=count)
            with self.subTest(count=count), self.assertRaises(ValueError):
                pivot_gap(observation, BODY, BODY.horizon)


if __name__ == '__main__':
    unittest.main()
