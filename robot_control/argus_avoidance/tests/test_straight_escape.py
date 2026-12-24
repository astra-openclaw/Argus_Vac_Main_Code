"""Synthetic fixtures only; not a physical robot profile."""
import math
import unittest
from argus_avoidance.core import Scan
from argus_avoidance.straight_escape import analyze


def rect(a,b,c,d):
    return [(a,c),(a,d),(b,c),(b,d)]


class Escape(unittest.TestCase):
    def setUp(self):
        self.parts = dict(body=rect(-.23,.07,-.15,.15),
                          left=rect(-.13,-.03,.15,.185),
                          right=rect(-.13,-.03,-.185,-.15),
                          caster=rect(0,.06,-.03,.03),extras=[])

    def test_scene(self):
        self.assertEqual(self.result({}).reason,'ordinary_forward_candidate')

    def result(self,hits,yaw=0.,now=1.1):
        bins = [3.]*72
        for angle,r in hits.items():
            bins[angle//5]=r
        scan=Scan(tuple(bins),-math.pi/72,-math.tau/72,.05,12.,1.,.08,0.,math.radians(yaw))
        return analyze(scan,self.parts,(-.08,0.),now=now)

    def test_clear_rear_escape(self):
        a=self.result({180:.30})
        self.assertEqual(a.reason,'straight_escape_candidate')
        self.assertLess(a.reserve_start,0)
        self.assertGreater(min(a.swept_gap,a.reserve_end),0)

    def test_contact_or_margin(self):
        for yaw in (7.5,-5.74):
            self.assertEqual(self.result({145:.217},yaw).reason,'body_or_margin_conflict')
        self.assertEqual(self.result({180:.27}).reason,'body_or_margin_conflict')

    def test_mid_sweep(self):
        for a in (48,312):
            self.assertEqual(self.result({a:.27}).reason,'body_or_margin_conflict')

    def test_no_pivot_at_exit(self):
        self.assertEqual(self.result({0:.53}).reason,'no_exit_reserve')

    def test_protrusion(self):
        self.parts['extras']=rect(-.27,-.21,-.03,.03)
        self.assertEqual(self.result({180:.30}).reason,'body_or_margin_conflict')

    def test_invalid_inputs(self):
        self.assertEqual(self.result({5:math.inf}).reason,'invalid_scan_or_limits')
        self.assertEqual(self.result({},now=1.31).reason,'invalid_scan_or_limits')
        del self.parts['caster']
        self.assertEqual(self.result({}).reason,'missing_outline')


class ArgusStudy(unittest.TestCase):
    def setUp(self):
        from argus_avoidance.straight_escape import argus_study_outline
        self.parts = argus_study_outline()

    result = Escape.result

    def test_dimensions(self):
        for name in ('left', 'right'):
            x,y = zip(*self.parts[name])
            self.assertAlmostEqual(max(x)-min(x),.080)
            self.assertAlmostEqual(max(y)-min(y),.035)
        self.assertAlmostEqual(max(x for x,y in self.parts['body']),.070)
        self.assertAlmostEqual(min(x for x,y in self.parts['body']),-.230)
        self.assertAlmostEqual(max(y for x,y in self.parts['left']) -
                               min(y for x,y in self.parts['right']),.370)

    def test_old_observation(self):
        for yaw in (7.5,-5.74):
            self.assertEqual(self.result({145:.217},yaw).reason,'body_or_margin_conflict')

    def test_straight_only(self):
        self.assertEqual(self.result({180:.300}).reason,'straight_escape_candidate')
        self.assertEqual(self.result({180:.300,0:.42}).reason,'body_or_margin_conflict')
