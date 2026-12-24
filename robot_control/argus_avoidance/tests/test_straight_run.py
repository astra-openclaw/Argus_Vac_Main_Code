import threading
import unittest
from unittest.mock import patch
from argus_avoidance.v33.straight_run import StraightRun


class Trial(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.ready = True
        self.run1 = StraightRun(clock=lambda: self.now)
        self.addCleanup(self.run1.close)
        self.run1.readiness(True,self.now)
        self.run1.start()

    def tick(self, seq, age=105, hit=3.):
        self.now += .09
        p = dict(sequence=seq, age_ms=age, front=7.5,
                 points=[(a,3.,1) for a in range(360)]+[(0,hit,1)])
        self.run1.readiness(self.ready,self.now)
        self.run1.observe(p,self.now-.01)
        return self.run1.status()

    def prime(self):
        for i in (1,2):
            self.assertEqual(self.tick(i)['simulated_wheels'],(0,0))
        self.assertEqual(self.tick(3)['simulated_wheels'],(10,10))

    def ended(self):
        self.assertEqual(self.run1.status()['simulated_wheels'],(0,0))
        self.assertFalse(self.run1.status()['drive_enabled'])
        self.assertRaises(RuntimeError,self.run1.start)
        self.assertEqual(self.tick(20)['phase'],'stopped')

    def test_time_not_renewable(self):
        self.prime()
        for i in range(4,10):
            state=self.tick(i)
        self.assertEqual(state['reason'],'time_limit')
        self.ended()

    def test_no_input_watchdog(self):
        self.prime()
        self.now += .20
        self.assertTrue(self.run1._done.wait(.5))
        self.assertEqual(self.run1.status()['reason'],'scan_timeout')
        self.ended()

    def test_bad_geometry(self):
        self.prime()
        self.tick(4,hit=.25)
        self.ended()

    def test_stale(self):
        self.prime()
        self.tick(4,age=299)
        self.ended()

    def test_gap(self):
        self.prime()
        self.tick(5)
        self.ended()

    def test_readiness(self):
        self.prime()
        self.ready=False
        self.run1.readiness(False,self.now)
        self.assertTrue(self.run1._done.wait(.5))
        self.ended()

    def test_clock(self):
        self.prime()
        self.now=-1
        self.ended()

    def test_abort_during_processing(self):
        self.prime()
        original=self.run1._replay.compare
        def interrupt(*args):
            self.run1.stop()
            return original(*args)
        with patch.object(self.run1._replay,'compare',interrupt):
            self.tick(4)
        self.assertEqual(self.run1.status()['commands'],1)
        self.ended()

    def test_concurrent(self):
        self.prime()
        with self.run1._input:
            self.tick(4)
        self.ended()

    def test_start_timeout(self):
        self.now=2.
        self.ended()

    def test_failed_clock(self):
        self.prime()
        with patch.object(self.run1,'_clock',side_effect=RuntimeError):
            with self.assertRaises(RuntimeError):
                self.run1.status()
        self.ended()

    def test_worker_failure(self):
        t=StraightRun(clock=lambda: 0.)
        t.readiness(True,0.)
        with patch.object(threading.Thread,'start',side_effect=RuntimeError):
            self.assertRaises(RuntimeError,t.start)
        self.assertEqual(t.status()['reason'],'watchdog_start_failed')
        t.close()

    def test_expired_readiness(self):
        self.now=.31
        self.run1.readiness(True,self.now)
        self.assertEqual(self.run1.status()['reason'],'readiness_lost')

    def test_bad_age(self):
        self.prime()
        self.tick(4,age=float('nan'))
        self.ended()
