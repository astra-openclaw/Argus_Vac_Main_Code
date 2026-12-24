from pathlib import Path
import runpy
import unittest
from unittest.mock import patch

tool = runpy.run_path(str(Path(__file__).resolve().parents[1]/'tools/parked-advisory33'))


class ParkedAdvisory(unittest.TestCase):
    def setUp(self):
        self.packet = dict(sequence=2, age_ms=110, front=7.5,
                           points=[(i, 2., 3) for i in range(360)])

    def test_open(self):
        self.assertEqual(tool['assess'](self.packet, 1, .03, 1)[0], 'forward')

    def test_trapped(self):
        self.packet['points'] = [(i,.25,3) for i in range(360)]
        self.assertEqual(tool['assess'](self.packet, 1, .03, 1)[0], 'blocked')

    def test_bad_input(self):
        for delta in (dict(sequence=1), dict(age_ms=271), dict(front=0),
                      dict(points=self.packet['points'][6:])):
            with self.assertRaises(ValueError):
                tool['assess']({**self.packet, **delta}, 1, .03, 1)

    def test_turn_reserve_and_rotation(self):
        scan = tool['assess'](self.packet, 1, .03, 1)[2]
        with patch.dict(tool['choose'].__globals__, {'pivot_gap': lambda s, b, d: -1}):
            self.assertEqual(tool['choose'](scan, (15,90)), 'blocked')
        with patch.dict(tool['choose'].__globals__, {
                'pivot_gap': lambda s,b,d: 1 if s.sensor_y < 0 else -1}):
            self.assertEqual(tool['choose'](scan, (15,)), 'left15')
