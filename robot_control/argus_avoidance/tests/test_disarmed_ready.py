import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from argus_avoidance.c1 import Sweep, Revolution
from argus_avoidance.v33.qualify_straight import wait_disarmed, MegaError


class Readiness(unittest.TestCase):
    def setUp(self):
        self.now = 1.
        self.reader = SimpleNamespace(error=None, first_sweep_timeout=3., detail=None)
        self.sensors = SimpleNamespace(reader=self.reader, jpeg=Mock())
        self.motor = Mock(session=None, confirmed_stop=(5, 8))
        self.motor.link_current.return_value = True

    def tearDown(self):
        self.motor.arm.assert_not_called()
        self.motor.drive.assert_not_called()

    def feed(self, *frames):
        events = iter(frames)
        def advance(_):
            self.now += .1
            item = next(events, None)
            if item is None:
                return
            if item == 'camera':
                self.sensors.jpeg.side_effect = OSError('no camera')
                return
            self.sensors.jpeg.side_effect = None
            seq, missing = abs(item), item < 0
            points = tuple((i,2.,2) for i in range(360) if not missing or i//5 != 14)
            sweep = Sweep(seq,self.now-.1,self.now,(2.,)*72,360)
            self.reader.detail = Revolution(sweep,points)
        advance(0)
        return wait_disarmed(self.sensors,self.motor,clock=lambda:self.now,sleep=advance)

    def test_early_gap_then_recovery(self):
        self.assertEqual(self.feed(1,-2,3,4,5),5)

    def test_skip_and_repeat(self):
        self.assertEqual(self.feed(1,1,2,4,5,6),6)

    def test_frozen_stream(self):
        with self.assertRaisesRegex(RuntimeError,'timeout'):
            self.feed(1,2)

    def test_missing_bin_diagnostics(self):
        with self.assertRaisesRegex(RuntimeError,'14: 3'):
            self.feed(-1,-2,-3)

    def test_camera_gap(self):
        self.assertEqual(self.feed(1,2,'camera',3,4,5),5)

    def test_reader_restart(self):
        with self.assertRaisesRegex(RuntimeError,'reset'):
            self.feed(4,5,1)

    def test_usb_loss(self):
        self.motor.link_current.return_value = False
        self.assertRaises(MegaError,self.feed,1,2,3)

    def test_armed_motor(self):
        self.motor.session = (5,9)
        self.assertRaises(MegaError,self.feed,1,2,3)

    def test_sensor_fault(self):
        self.reader.error = 'C1 protection stop'
        with self.assertRaisesRegex(RuntimeError,'protection'):
            self.feed(1,2,3)

    def test_streak_after_three_seconds(self):
        self.assertEqual(self.feed(*([None]*20), *range(-1,-11,-1), 11,12,13),13)
        self.assertGreater(self.now,4.1)
        self.assertEqual(self.reader.first_sweep_timeout,3.)

    def test_wait_is_bounded_even_with_new_incomplete_sweeps(self):
        with self.assertRaisesRegex(RuntimeError,'timeout'):
            self.feed(*range(-1,-90,-1))
        self.assertAlmostEqual(self.now,7.1,delta=.101)
