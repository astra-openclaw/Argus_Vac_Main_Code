"""Hypothetical handoff in virtual time only. No hardware or live clients."""
import unittest
from argus_avoidance.heading_replay import Replay
from argus_avoidance.v33.control import Control, SimMotor


class SimulatedHandoff(unittest.TestCase):
    def setUp(self):
        self.t = 0.
        self.motor = SimMotor()
        self.control = Control(self.motor, lambda m: m == 'auto', lambda: self.t)
        self.replay = Replay()
        self.started = False
        self.seq = 0

    def sample(self, n, age=100, distance=.274):
        self.t = n/10
        self.control.check()
        p = dict(sequence=n, front=7.5, age_ms=age,
                 points=[(a,3.,1) for a in range(360)]+[(125,distance,1)])
        r = self.replay.compare(p,20)
        self.assertFalse(r['drive_enabled'])
        if not r['consensus_direction']:
            if self.control.session:
                self.control.request('/stop', {})
            return
        if not self.started:
            self.started = True
            self.control.request('/auto/arm',dict(epoch=self.control.epoch))
        if self.control.session:
            self.seq += 1
            self.control.request('/auto/drive',dict(session=self.control.session,
                                                   seq=self.seq,l=10,r=10))

    def start(self):
        for i in (1,2):
            self.sample(i)
            self.assertFalse(self.motor.armed)
        self.sample(3)
        self.assertEqual(self.motor.wheels,(10,10))

    def stopped(self):
        self.assertEqual(self.motor.wheels,(0,0))
        self.assertFalse(self.motor.armed)
        for n in range(5,9):
            self.sample(n)
            self.assertFalse(self.motor.armed)

    def test_conflict(self):
        self.start()
        self.sample(4,distance=.262)
        self.stopped()

    def test_stale(self):
        self.start()
        self.sample(4,age=300)
        self.stopped()

    def test_silence(self):
        self.start()
        self.t = self.control.deadline
        self.control.check()
        self.stopped()
