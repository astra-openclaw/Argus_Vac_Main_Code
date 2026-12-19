import unittest

from argus_avoidance.closed_loop_v2 import run
from argus_avoidance.heldout_v2 import CASES
from argus_avoidance.robustness_v2 import PROFILES


class StressTests(unittest.TestCase):
    def test_matched_initial_scan_and_distinct_dynamics(self):
        trials = {p: run(CASES['galley-a'], seconds=3, seed=41, policy='recovery',
                         stress=p)['trace'] for p in PROFILES}
        base = trials['nominal']
        for trace in trials.values():
            self.assertEqual(trace[0]['ranges'], base[0]['ranges'])
        self.assertEqual(base[3]['pose'], base[3]['pose'][:2]+[base[3]['heading_estimate']])
        self.assertNotEqual(base[3]['pose'], base[0]['pose'])
        self.assertEqual(trials['lag'][3]['pose'], base[0]['pose'])
        self.assertLess(trials['slip'][8]['pose'][0], base[8]['pose'][0])
        self.assertNotEqual(trials['combined'][8]['pose'][2],
                            trials['combined'][8]['heading_estimate'])

    def test_dropout_fault_with_delay(self):
        t = run(CASES['galley-a'], seconds=8, seed=73, policy='recovery',
                stress='combined', dropout=range(6, 41))
        self.assertEqual(t['result']['outcome'], 'FAULT_STOP')
        self.assertIsNone(t['trace'][-1]['direction'])

    def test_unknown_stress_rejected(self):
        with self.assertRaises(ValueError):
            run(CASES['office-a'], stress='typo')

    def test_pending_motor_request_is_not_standstill(self):
        t = run(CASES['galley-a'], seconds=.4, policy='recovery', stress='lag')
        self.assertTrue(any(t['trace'][2]['queued']))
        self.assertEqual(t['trace'][2]['state'], 'STOPPING')
        self.assertEqual(t['result']['outcome'], 'TIMEOUT')
        self.assertFalse(any(t['trace'][-1]['queued']))
        self.assertGreater(t['result']['elapsed'], .4)
