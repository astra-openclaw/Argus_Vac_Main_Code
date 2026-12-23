import unittest

from argus_avoidance.v3.corner_loop import CornerLoop


class CornerLoopTests(unittest.TestCase):
    def setUp(self):
        self.loop = CornerLoop()

    def seed(self):
        self.loop.record(0, (0.0, 0.0), (10, 10))
        self.loop.record(7, (0.35, 0.0), (25, 15))
        self.loop.record(14, (0.01, 0.01), (11, 10))

    def test_detects_at_fourth_turn_and_masks_goal_neighborhoods(self):
        self.seed()
        self.assertTrue(self.loop.select(21, (0.36, 0.01), (26, 15)))
        self.assertTrue(self.loop.active(21))
        excluded = self.loop.excluded(21, (30, 40))
        self.assertEqual(excluded.shape, (30, 40))
        self.assertEqual(excluded.dtype.kind, "b")
        self.assertTrue(excluded[10, 10])
        self.assertTrue(excluded[10, 17])
        self.assertTrue(excluded[15, 32])
        self.assertFalse(excluded[16, 17])
        self.assertFalse(excluded[10, 18])
        self.assertFalse(excluded[0, 0])

    def test_assessments_do_not_record_turns(self):
        self.loop.record(0, (0, 0), (10, 10))
        for t in range(1, 10):
            self.assertFalse(self.loop.select(t, (0.35, 0), (25, 15)))
        self.loop.record(10, (0.35, 0), (25, 15))
        self.assertFalse(self.loop.select(14, (0, 0), (10, 10)))
        self.loop.record(14, (0, 0), (10, 10))
        self.assertTrue(self.loop.select(21, (0.35, 0), (25, 15)))

    def test_one_u_turn_and_continued_route_do_not_trigger(self):
        self.loop.record(0, (0, 0), None)
        self.loop.record(7, (0.35, 0), None)
        self.loop.record(14, (0, 0), None)
        self.assertFalse(self.loop.select(21, (0, 0.35), None))
        self.assertFalse(self.loop.active(21))

    def test_small_jitter_and_long_legs_do_not_trigger(self):
        for separation in (0.08, 0.8):
            with self.subTest(separation=separation):
                loop = CornerLoop()
                loop.record(0, (0, 0), (10, 10))
                loop.record(7, (separation, 0), (25, 15))
                loop.record(14, (0, 0), (10, 10))
                self.assertFalse(loop.select(21, (separation, 0), (25, 15)))

    def test_expiry_and_duplicate_assessment(self):
        self.seed()
        self.assertTrue(self.loop.select(21, (0.35, 0), (25, 15)))
        self.assertFalse(self.loop.select(22, (0.36, 0), (35, 20)))
        self.assertFalse(self.loop.excluded(22, (40, 40))[20, 35])
        self.assertTrue(self.loop.active(80.9))
        self.assertFalse(self.loop.active(81))
        self.assertFalse(self.loop.excluded(81, (40, 40)).any())

    def test_old_turn_history_expires(self):
        self.seed()
        self.assertFalse(self.loop.select(30.1, (0.35, 0), (25, 15)))

    def test_clock_rewind_clears_history_and_exclusions(self):
        self.seed()
        self.assertTrue(self.loop.select(21, (0.35, 0), (25, 15)))
        self.assertFalse(self.loop.active(1))
        self.assertFalse(self.loop.excluded(1, (40, 40)).any())
        self.assertFalse(self.loop.select(2, (0.35, 0), (25, 15)))

    def test_edge_goals_are_clipped_and_missing_goals_are_ignored(self):
        self.loop.record(0, (0, 0), (0, 0))
        self.loop.record(7, (0.35, 0), None)
        self.loop.record(14, (0, 0), (0, 0))
        self.assertTrue(self.loop.select(21, (0.35, 0), None))
        excluded = self.loop.excluded(21, (20, 30))
        self.assertTrue(excluded[0, 6])
        self.assertTrue(excluded[6, 0])
        self.assertFalse(excluded[19, 29])


if __name__ == "__main__":
    unittest.main()
