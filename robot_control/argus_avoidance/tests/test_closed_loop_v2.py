import unittest
from unittest.mock import patch

from argus_avoidance.closed_loop_v2 import ROOMS, run
from argus_avoidance.rooms_v2 import Room


class TrialTests(unittest.TestCase):
    def test_delayed_half_turn_stays_valid_before_motion(self):
        for side, yaw in [('left', 1.48), ('right', -1.48)]:
            with self.subTest(side=side):
                room = Room('open', 4., 4., (), (), (2., 2., yaw))
                # Force only the route preference. Real clearance still applies.
                with patch('argus_avoidance.closed_loop_v2.Trail.suggest',
                           return_value=(side, 180., 180.)):
                    trace = run(room, seconds=1, noise=0, policy='wide',
                                stress='lag')['trace']
                self.assertEqual(trace[1]['direction'], side)
                self.assertEqual(trace[2]['pose'][2], yaw)
                self.assertEqual(trace[2]['reason'], 'available')
                self.assertEqual(trace[2]['direction'], side)

    def test_crosses_partition_without_map(self):
        trial = run(ROOMS['doorway'], seconds=13)
        self.assertGreater(trial['trace'][-1]['pose'][0], 2.5)
        self.assertEqual(trial['result']['outcome'], 'TIMEOUT')
        self.assertGreater(trial['result']['min_clearance_m'], 0.)
        self.assertNotEqual(trial['trace'][0]['ranges'], trial['trace'][20]['ranges'])

    def test_single_missed_sweep(self):
        trial = run(ROOMS['lounge'], seconds=5, dropout=(6,))
        self.assertEqual(trial['trace'][6]['state'], 'HOLD')
        self.assertIsNone(trial['trace'][6]['direction'])
        self.assertGreater(trial['result']['transitions']['EXPLORE'], 1)

    def test_persistent_loss(self):
        trial = run(ROOMS['dining'], seconds=8, dropout=range(6, 30))
        self.assertEqual(trial['result']['outcome'], 'FAULT_STOP')
        self.assertIsNone(trial['trace'][-1]['direction'])
