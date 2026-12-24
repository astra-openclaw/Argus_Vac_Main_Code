import math
import unittest
from dataclasses import replace

from argus_avoidance.core import Scan
from argus_avoidance.straight_escape import analyze, argus_study_outline, reviewed_candidate


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.parts = argus_study_outline()
        self.axle = (-.08, 0.)
        self.scan = Scan((3.,)*72, -math.pi/72, -math.pi/36, .05, 12., 1., .08, 0., 0.)

    def case(self, index=36, distance=.30, yaw=0., **kw):
        bins = list(self.scan.ranges)
        bins[index] = distance
        scan = replace(self.scan, ranges=tuple(bins), sensor_yaw=math.radians(yaw))
        return analyze(scan,self.parts,self.axle,now=1.1,**kw).reason

    def test_truncated_deck_even_if_caster_masks_length(self):
        for part in ('body','caster'):
            self.parts[part] = [(max(-.12,x),y) for x,y in self.parts[part]]
            self.assertEqual(self.case(36,.2),'undersized_outline')

    def test_diamond_keeps_extrema_but_loses_corners(self):
        self.parts['body']=[(.07,0),(-.08,.15),(-.23,0),(-.08,-.15)]
        self.assertEqual(self.case(),'undersized_outline')

    def test_narrow_tire_same_span(self):
        self.parts['right']=[(x,min(-.18,y)) for x,y in self.parts['right']]
        self.assertEqual(self.case(),'undersized_outline')

    def test_uncertain_hit(self):
        for yaw in (-6.53,-5.74,0,7.5,354.26):
            self.assertEqual(self.case(22,.25,yaw),'body_or_margin_conflict')

    def test_limits(self):
        for field in ('travel','margin'):
            self.assertEqual(self.case(**{field:.039}),'invalid_scan_or_limits')
        self.axle=(0.,0.)
        self.assertEqual(self.case(),'pose_mismatch')

    def test_no_evidence_no_advice(self):
        def check(**kw):
            return reviewed_candidate(self.scan,self.parts,self.axle,now=1.1,**kw).reason
        args={}
        for field,value,reason in [('measured_outline',True,'outline_unverified'),
                ('verified_heading',True,'heading_unverified'),
                ('fresh_sequence',True,'scan_unverified'),
                ('observed_bins',[2]*72,'scan_unverified')]:
            self.assertEqual(check(**args),reason)
            args[field]=value
        self.assertEqual(check(**args),'ordinary_forward_candidate')
        args['observed_bins'][3]=0
        self.assertEqual(check(**args),'scan_unverified')
