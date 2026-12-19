"""Synthetic Ethernet and stopped-controller events. No control transport."""
import unittest

from argus_avoidance.c1 import Sweep
from argus_avoidance.v3.link_check import Rehearsal


class LinkTests(unittest.TestCase):
    def setUp(self):
        self.runlog = Rehearsal()

    def sample(self, n, connected, stop=False, **fields):
        t = n/5
        state = dict(mode='stopped', left=0, right=0, follow_pending=False,
                     boot_id=4, epoch=10+int(stop),
                     reason='Operator stop; select control again' if stop else 'idle')
        state.update(fields)
        return self.runlog.observe(t, connected,
            Sweep(n+1, t-.15, t-.05, (2.,)*72, 504), state)

    def test_stop_between_disconnect_and_reconnection(self):
        for i in range(37):
            done = self.sample(i, i == 0 or i >= 31, i >= 14)
            self.assertEqual(done, i == 36)
        self.assertEqual(self.runlog.offline, 30)
        self.assertFalse(self.runlog.summary('LINK_CHECK_ONLY')['drive_enabled'])

    def test_already_disconnected_or_stop_at_transition_is_insufficient(self):
        with self.assertRaises(ValueError):
            self.sample(0, False)
        self.setUp()
        self.sample(0, True)
        with self.assertRaises(ValueError):
            self.sample(1, False, True)

    def test_reject_reboot_unrelated_epoch_motion_and_pending_start(self):
        for change in [dict(boot_id=5), dict(epoch=11), dict(left=1),
                       dict(follow_pending=True), dict(mode='manual')]:
            self.setUp()
            self.sample(0, True)
            self.sample(1, False)
            with self.assertRaises(ValueError):
                self.sample(2, False, **change)

    def test_repeated_scan_or_poll_gap(self):
        for n in [1, 5]:
            self.setUp()
            self.sample(0, True)
            self.sample(1, False)
            with self.assertRaises(ValueError):
                self.sample(n, False)

    def test_no_stop_is_not_a_pass(self):
        self.sample(0, True)
        for i in range(1, 33):
            self.sample(i, False)
        with self.assertRaises(ValueError):
            self.sample(33, True)
