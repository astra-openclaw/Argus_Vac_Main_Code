"""Exercise ranking and the unchanged safety veto together."""
import math
import unittest

from argus_avoidance.oscillation_v2 import HeadingHistory
from argus_avoidance.recent_v2 import Trail
from argus_avoidance.closed_loop_v2 import run, ROOMS
from tests.test_lidar_v2 import sample, make


class RecoveryTests(unittest.TestCase):
    def test_departure_penalty_breaks_a_return_turn(self):
        hist = HeadingHistory()
        nav = make(x=0.)
        sweep = sample(1, 0)
        trail = Trail()
        args = (1, sweep, nav.pose, nav.envelope, (90,))
        side, _, _ = trail.suggest(*args)
        self.assertIn(side, ('left','right'))
        hist.depart(0, 0, math.pi/2 if side == 'left' else -math.pi/2)
        choice, left, right = trail.suggest(*args, history=hist)
        self.assertIn(choice, ('left','right'))
        angle = left if choice == 'left' else right
        self.assertNotEqual((choice, angle), (side, 90))
        self.assertIsNone(trail.suggest(1, sample(1,*range(72)), nav.pose,
                                        nav.envelope, (90,), history=hist)[0])

    def test_sensor_loss_during_recovery_policy_still_latches(self):
        trial = run(ROOMS['dining'], seconds=8, policy='recovery', dropout=range(6,32))
        self.assertEqual(trial['result']['outcome'], 'FAULT_STOP')
