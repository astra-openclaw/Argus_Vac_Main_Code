"""Black-box tests for pivot departure history in local odometry."""

from math import radians
import unittest

from argus_avoidance.oscillation_v2 import HeadingHistory


class TestHeadingHistory(unittest.TestCase):
    def setUp(self):
        self.history = HeadingHistory()

    def test_empty_history(self):
        penalty = self.history.penalty(1.0, -2.0, radians(37))
        self.assertIsInstance(penalty, float)
        self.assertEqual(penalty, 0.0)

    def test_nearby_and_distant_headings(self):
        self.history.depart(0.0, 0.0, radians(70))
        for offset in (0, -10, 10, -45, 45, -180):
            with self.subTest(offset=offset):
                yaw = radians(70 + offset)
                penalty = self.history.penalty(0.0, 0.0, yaw)
                self.assertIsInstance(penalty, float)
                if abs(offset) <= 10:
                    self.assertGreater(penalty, 0.0)
                else:
                    self.assertEqual(penalty, 0.0)

    def test_wrap_in_both_directions(self):
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                history = HeadingHistory()
                history.depart(0.0, 0.0, radians(sign * 175))
                penalty = history.penalty(0.0, 0.0, radians(-sign * 175))
                self.assertGreater(penalty, 0.0)

    def test_rotation_and_jitter_do_not_accumulate_as_displacement(self):
        self.history.depart(1.0, -2.0, 0.0)
        for _ in range(10):
            for yaw in (90, 180, -90, 0):
                self.history.penalty(1.0, -2.0, radians(yaw))
            for dx in (-0.02, 0.02):
                self.assertGreater(self.history.penalty(1.0 + dx, -2.0, 0.0), 0.0)

    def test_penalty_clears_from_initial_not_latest_departure(self):
        self.history.depart(1.0, -2.0, 0.0)
        self.history.depart(1.0, -1.94, radians(90))
        self.assertGreater(self.history.penalty(1.0, -1.89, 0.0), 0.0)
        # 13 cm from the first departure, only 7 cm from the second.
        self.assertEqual(self.history.penalty(1.0, -1.87, 0.0), 0.0)
        self.assertEqual(self.history.penalty(1.0, -1.87, radians(90)), 0.0)
        # Returning must not revive old headings.
        self.assertEqual(self.history.penalty(1.0, -2.0, 0.0), 0.0)

    def test_depart_clears_old_history_and_records_new_heading(self):
        self.history.depart(0.0, 0.0, 0.0)
        self.history.depart(-0.06, 0.0, radians(90))
        self.history.depart(-0.13, 0.0, radians(-90))
        self.assertGreater(self.history.penalty(-0.13, 0.0, radians(-90)), 0.0)
        for old in (0, 90):
            with self.subTest(old=old):
                self.assertEqual(self.history.penalty(-0.13, 0.0, radians(old)), 0.0)

    def test_diagonal_displacement_uses_straight_line_distance(self):
        self.history.depart(0.0, 0.0, 0.0)
        self.assertGreater(self.history.penalty(0.08, 0.08, 0.0), 0.0)
        self.assertEqual(self.history.penalty(0.05, 0.12, 0.0), 0.0)

    def test_eight_distinct_departures_are_retained(self):
        headings = range(-180, 180, 45)
        for heading in headings:
            self.history.depart(0.0, 0.0, radians(heading))
        for heading in headings:
            with self.subTest(heading=heading):
                self.assertGreater(self.history.penalty(0.0, 0.0, radians(heading)), 0.0)

    def test_ninth_departure_evicts_oldest_not_most_recent(self):
        # Keep all eight survivors at least 45 degrees from the first.
        survivors = (45, 90, 125, 160, -165, -130, -95, -50)
        self.history.depart(0.0, 0.0, 0.0)
        for heading in survivors:
            self.history.depart(0.0, 0.0, radians(heading))
        self.assertEqual(self.history.penalty(0.0, 0.0, 0.0), 0.0)
        for heading in survivors:
            with self.subTest(heading=heading):
                self.assertGreater(self.history.penalty(0.0, 0.0, radians(heading)), 0.0)


if __name__ == "__main__":
    unittest.main()
