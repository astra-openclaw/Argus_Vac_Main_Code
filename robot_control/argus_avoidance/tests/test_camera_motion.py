import unittest
import cv2
import numpy as np
from argus_avoidance.v33.camera_motion import Tracker


class CameraMotion(unittest.TestCase):
    def setUp(self):
        self.t = 0.
        self.tracker = Tracker(lambda: self.t+.01)
        self.im = np.random.default_rng(5).integers(0,256,(480,640,3),dtype=np.uint8)

    def pair(self, a, b):
        self.tracker.update(a,self.t)
        self.t += .03
        return self.tracker.update(b,self.t)

    def test_shift_and_sign(self):
        for x,y in [(0,0),(-4,2),(1,-3),(5,8)]:
            shifted=cv2.warpAffine(self.im,np.float32([[1,0,x],[0,1,y]]),(640,480))
            f=self.pair(self.im,shifted)
            self.assertEqual(f.reason,'tracked')
            self.assertAlmostEqual(f.dx_px,x,delta=.15)
            self.assertAlmostEqual(f.dy_px,y,delta=.15)
            self.t += .03

    def test_blank(self):
        a=np.zeros_like(self.im)
        self.assertEqual(self.pair(a,a).reason,'texture')

    def test_small_patch(self):
        a=self.im.copy()
        a[:,90:]=0
        self.assertIsNone(self.pair(a,a).dx_px)

    def test_changed_scene(self):
        self.assertIsNone(self.pair(self.im,255-self.im).dx_px)

    def test_time(self):
        t=self.tracker
        t.update(self.im,0.)
        self.assertEqual(t.update(self.im,0.).reason,'sequence')
        self.t=.1
        self.assertEqual(t.update(self.im,.1).reason,'initial')
        self.t=.2
        self.assertEqual(t.update(self.im,.2).reason,'gap')
        self.t=.4
        self.assertEqual(t.update(self.im,.3).reason,'stale')

    def test_late_processing(self):
        t=self.tracker
        t.update(self.im,0.)
        t.clock=iter((.04,.09)).__next__
        self.assertEqual(t.update(self.im,.03).reason,'late')

    def test_wrong_size(self):
        self.assertEqual(self.tracker.update(self.im[:100],0.).reason,'format')

    def test_future_does_not_poison(self):
        self.assertEqual(self.tracker.update(self.im,1000.).reason,'stale')
        self.assertEqual(self.tracker.update(self.im,0.).reason,'initial')

    def test_repeated_pixels_are_not_stop_proof(self):
        self.pair(self.im,self.im)
        self.t=.06
        self.assertEqual(self.tracker.update(self.im,self.t).reason,'possible_freeze')
