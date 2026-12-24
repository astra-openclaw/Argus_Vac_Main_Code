import unittest
from unittest.mock import patch
from test_mega33 import FakeSerial
from argus_avoidance.v33.mega import MegaError
from argus_avoidance.v33.qualify_straight import Qualification, ZeroMega, IsolatedAuthority


class ZeroTrial(unittest.TestCase):
    def setUp(self):
        self.m = ZeroMega('fake', serial_factory=FakeSerial, timeout=.01)
        self.m.link_current = lambda: True
        self.good = True
        self.trial = Qualification(self.m, lambda: self.good)
        self.addCleanup(self.trial.close)
        self.port = self.m.port

    def test_wire_rejects_nonzero(self):
        for cmd in ('D','A','S','Q','unknown'):
            self.assertRaises(MegaError,self.m._request,cmd,7,1,1,0,1)
        self.assertEqual([r[0] for r in self.port.received],['S','Q'])

    def test_only_compatible_targets(self):
        a = self.trial._motor
        a.arm()
        for pair in [(10,-10),(-10,-10),(9,9),(100,100)]:
            self.assertRaises(MegaError,a.drive,*pair)
        a.drive(10,10)
        a.stop()
        self.assertEqual(a.acks,1)
        self.assertTrue(all(r[4:] == (0,0) for r in self.port.received))
        self.assertRaises(MegaError,a.arm)

    def test_identity_mismatch(self):
        self.port.epoch += 1
        self.assertRaises(MegaError,self.trial._motor.arm)
        self.assertNotIn('A',[r[0] for r in self.port.received])

    def test_link_lost(self):
        a=self.trial._motor
        a.arm()
        self.m.link_current=lambda: False
        self.assertRaises(MegaError,a.drive,10,10)
        self.m.link_current=lambda: True
        self.assertNotIn('D',[r[0] for r in self.port.received])

    def test_readiness_veto(self):
        a=self.trial._motor
        a.arm()
        self.good=False
        self.assertRaises(MegaError,a.drive,10,10)
        self.assertNotIn('D',[r[0] for r in self.port.received])

    def test_no_ack(self):
        a=self.trial._motor
        a.arm()
        self.port.drop='D'
        self.assertRaises(MegaError,a.drive,10,10)
        self.assertEqual(self.port.received[-1][0],'S')
        self.assertEqual(a.acks,0)

    def test_reject_other_transport(self):
        self.assertRaises(TypeError,IsolatedAuthority,object(),lambda:True)

    def test_complete_path(self):
        now = [0.]
        self.trial._clock = self.trial._control.clock = lambda: now[0]
        self.trial.readiness(True,0.)
        self.trial.start()
        for i in range(1,10):
            now[0] = .09*i
            packet = dict(sequence=i, age_ms=105, front=7.5,
                          points=[(a,3.,1) for a in range(360)])
            self.trial.readiness(True,now[0])
            self.trial.observe(packet,now[0])
        state = self.trial.status()
        self.assertEqual(state['reason'],'time_limit')
        self.assertEqual(state['targets'],(0,0))
        self.assertFalse(state['drive_enabled'])
        self.assertGreaterEqual(state['acks'],2)
        self.assertEqual(state['commands'],state['acks'])
        self.assertTrue(all(r[4:]==(0,0) for r in self.port.received))
        self.assertEqual([r[0] for r in self.port.received][-2:],['S','Q'])
