import unittest
from argus_avoidance.heading_replay import Replay

FORWARD = 'ordinary_forward_candidate'
ESCAPE = 'straight_escape_candidate'


class Stability(unittest.TestCase):
    def setUp(self):
        self.replay = Replay()
        self.points = [(a, 3., 1) for a in range(360)]

    def tick(self, seq, hit=None, **updates):
        points = self.points + ([hit] if hit else [])
        packet = dict(sequence=seq, front=7.5, age_ms=100, points=points)
        packet.update(updates)
        result = self.replay.compare(packet, 20)
        self.assertIs(result['drive_enabled'], False)
        self.assertEqual(result['status'], 'hold')
        return result['agreement_count'], result['stable_candidate']

    def prime(self):
        self.assertEqual([self.tick(i) for i in range(1,5)],
                         [(1,None),(2,None),(3,FORWARD),(3,FORWARD)])

    def test_block_cancels_without_debounce(self):
        self.prime()
        self.assertEqual(self.tick(5,(0,.40,1)), (0,None))
        self.assertEqual([self.tick(i) for i in (6,7,8)],
                         [(1,None),(2,None),(3,FORWARD)])

    def test_escape_needs_own_streak(self):
        self.prime()
        self.assertEqual([self.tick(i,(180,.30,1)) for i in (5,6,7)],
                         [(1,None),(2,None),(3,ESCAPE)])
        self.assertEqual(self.tick(8),(1,None))

    def test_gaps_and_invalid_scans(self):
        self.prime()
        self.assertEqual(self.tick(6),(1,None))
        self.assertEqual(self.tick(7,age_ms=280),(0,None))
        self.assertEqual(self.tick(8),(1,None))
        self.assertEqual(self.tick(9,points=self.points[5:]),(0,None))
        self.assertEqual(self.tick(10),(1,None))
        self.assertEqual(self.tick(11,(110,.25,1)),(0,None))

    def test_duplicate_ends_recording(self):
        self.prime()
        for seq in (4,5,6,7):
            self.assertEqual(self.tick(seq),(0,None))

    def test_alternation_never_stabilizes(self):
        for seq in range(1,9):
            self.assertEqual(self.tick(seq, (180,.30,1) if seq%2 else None),(1,None))
