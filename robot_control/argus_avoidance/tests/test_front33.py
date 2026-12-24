import runpy
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

tool = runpy.run_path(str(Path(__file__).resolve().parents[1]/'tools/check-front33'))


class FrontCheck(unittest.TestCase):
    def setUp(self):
        self.p = dict(sequence=2, front=358, age_ms=180,
                      points=[[353, .5, 2], [358, .5, 1], [3, .5, 4]])

    def test_wrap(self):
        self.assertEqual(tool['inspect'](self.p, .02, 1, None), (2, 358, [(-5,.5),(0,.5),(5,.5)]))

    def test_unknown(self):
        for change in (dict(age_ms=281), dict(sequence=1), dict(front=0),
                       dict(points=self.p['points'][:2]), dict(points=[[0, float('nan'), 1]])):
            with self.assertRaises(ValueError):
                tool['inspect']({**self.p, **change}, .02, 1, 358)

    def test_edges_and_unknown(self):
        clear = [(a, 2.) for a in range(-89,90,5)]
        check = lambda pts: tool['corridor'](pts, .20, .18, .15)
        self.assertEqual(check(clear), "CLEAR")
        self.assertEqual(check(clear[1:]), "UNKNOWN")
        for a in (-23, 0, 23):
            self.assertEqual(check(clear+[(a,.44)]), "BLOCKED")
        for a in (-35,35):
            self.assertEqual(check(clear+[(a,.44)]), "CLEAR")
        self.assertEqual(check([(0,.54)]), "BLOCKED")

    def test_transport_failure(self):
        con = Mock()
        con.getresponse.return_value.status = 503
        with patch('http.client.HTTPSConnection', return_value=con):
            with self.assertRaises(ValueError):
                tool['read'](None)
            con.request.side_effect = TimeoutError
            with self.assertRaises(TimeoutError):
                tool['read'](None)

    def test_points_only(self):
        con = Mock()
        reply = con.getresponse.return_value
        reply.status, reply.read.return_value = 200, b'{}'
        with patch('http.client.HTTPSConnection', return_value=con):
            tool['read'](None)
        con.request.assert_called_once_with('GET', '/points', headers={'X-Argus-Direct':'1'})
