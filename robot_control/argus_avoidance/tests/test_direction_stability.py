import unittest
from argus_avoidance.heading_replay import Replay


class Direction(unittest.TestCase):
    def setUp(self):
        self.r = Replay()
        self.points = [(i, 3., 1) for i in range(360)]

    def tick(self, seq, extra=None, **changes):
        p = dict(sequence=seq, age_ms=110, front=7.5,
                 points=self.points+([extra] if extra else []))
        a = self.r.compare({**p, **changes}, 20)
        self.assertFalse(a['drive_enabled'])
        self.assertEqual(a['status'], 'hold')
        if a['stable_candidate']:
            self.assertEqual(a['stable_direction'], 'straight_only')
        return a

    def prime(self):
        for i in range(1, 7):
            a = self.tick(i, (180,.30,1) if i%2 else None)
            self.assertIsNone(a['stable_candidate'])
            self.assertEqual(a['direction_count'], min(i,3))
            self.assertEqual(a['stable_direction'], 'straight_only' if i>=3 else None)

    def test_mixed(self):
        self.prime()
        self.assertEqual(self.tick(7,(0,.40,1))['direction_count'],0)
        self.assertIsNone(self.tick(8)['stable_direction'])

    def test_vetoes(self):
        for kw in (dict(extra=(110,.25,1)),dict(age_ms=281),
                   dict(points=self.points[6:]),dict(front=0)):
            self.r = Replay()
            self.prime()
            a = self.tick(7,**kw)
            self.assertEqual(a['direction_count'],0)
            self.assertIsNone(a['stable_direction'])

    def test_gaps_and_reset(self):
        self.prime()
        self.assertEqual(self.tick(8)['direction_count'],1)
        self.assertEqual(self.tick(8)['direction_count'],0)
        self.assertEqual(self.tick(9)['direction_count'],0)

    def test_same(self):
        for i in range(1,5):
            a = self.tick(i)
            self.assertEqual(a['direction_count'], a['agreement_count'])
