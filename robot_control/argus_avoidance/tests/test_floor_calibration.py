import unittest
import cv2
import numpy as np
from argus_avoidance.v33.floor_calibration import GRID, calibrate, detect, project


class FloorTest(unittest.TestCase):
    def setUp(self):
        self.H = np.array([[1.8,1.,320],[0,-.7,445],[0,.003,1.]])
        self.p = project(self.H,GRID)
        self.samples = [self.p.copy() for _ in range(5)]

    def test_scale_sign_and_perspective(self):
        self.samples[1] = self.p[::-1]
        m = calibrate(self.samples)
        pts = np.array([[0,30],[40,60],[-20,95]])
        pix = project(self.H,pts)
        np.testing.assert_allclose(m.mm(pix),pts,atol=.001)
        np.testing.assert_allclose(m.displacement(pix[:1],pix[1:2]),[[40,30]],atol=.001)
        self.assertRaises(ValueError,m.mm,[[0,0]])

    def test_shift(self):
        self.samples[2]+=3
        self.assertRaises(ValueError,calibrate,self.samples)

    def test_warp(self):
        for s in self.samples:
            s[17,1]+=10
        self.assertRaises(ValueError,calibrate,self.samples)

    def test_bad_frames(self):
        for shape in [(480,640,3),(240,320,3)]:
            self.assertRaises(ValueError,detect,np.zeros(shape,np.uint8))

    def test_small(self):
        self.assertRaises(ValueError,calibrate,[p*.15 for p in self.samples])

    def test_metric_flow(self):
        from argus_avoidance.v33.floor_calibration import floor_shift
        m = calibrate(self.samples)
        a = np.random.default_rng(30).integers(0,256,(480,640,3),dtype=np.uint8)
        motion = np.array([[1.,0,3],[0,1,-2],[0,0,1]])
        b = cv2.warpPerspective(a,self.H@motion@np.linalg.inv(self.H),(640,480))
        np.testing.assert_allclose(floor_shift(m,a,b,.02),[3,-2],atol=.25)
        self.assertRaises(ValueError,floor_shift,m,a,b,.10)
        self.assertRaises(ValueError,floor_shift,m,a,a,.02)
        self.assertRaises(ValueError,floor_shift,m,a,255-a,.02)

    def test_measured_print(self):
        m=calibrate(self.samples,205.2,153.9)
        pair=project(self.H,np.array([[0,30],[40,60]]))
        np.testing.assert_allclose(m.displacement(pair[:1],pair[1:]),[[38,28.5]],atol=.01)
        self.assertRaises(ValueError,calibrate,self.samples,0,162)
