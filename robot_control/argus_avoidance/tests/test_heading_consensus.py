import unittest
from argus_avoidance.heading_replay import Replay


class Consensus(unittest.TestCase):
    def test_all_routes_required(self):
        r = Replay()
        def step(seq, d=.274):
            p = dict(sequence=seq, front=7.5, age_ms=130,
                     points=[(a,3.,1) for a in range(360)]+[(125,d,1)])
            result = r.compare(p, 20)
            self.assertEqual(result['status'],'hold')
            self.assertFalse(result['drive_enabled'])
            return result
        for i in range(1,4):
            result = step(i)
            self.assertTrue(result['sensitive'])
            self.assertIsNone(result['stable_direction'])
            self.assertEqual(result['consensus_count'],i)
        self.assertEqual(result['consensus_direction'],'straight_only')
        self.assertEqual(step(4,.262)['consensus_count'],0)
        self.assertEqual(step(5)['consensus_count'],1)
        self.assertEqual(step(7)['consensus_count'],1)
        self.assertEqual(step(7)['consensus_count'],0)
