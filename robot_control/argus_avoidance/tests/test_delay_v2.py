import unittest

from argus_avoidance.closed_loop_v2 import PIVOT_TRAVEL, run
from argus_avoidance.delay_v2 import DelayBudget
from argus_avoidance.heldout_v2 import CASES


class DelayBudgetTests(unittest.TestCase):
    def assert_safety_floors(self, budget, delay):
        self.assertGreaterEqual(budget.delay, .2)
        self.assertGreaterEqual(budget.reserve, PIVOT_TRAVEL)
        if delay == .4:
            required = .16 * (.2 + delay) + .16**2 / (2 * .35) + .03
            self.assertGreaterEqual(budget.reserve + 1e-12, required)
        for omega in (-1.5, -.3, 0., .3, 1.5):
            with self.subTest(omega=omega):
                tail = budget.turn_tail(omega)
                original = abs(omega) * .2 + omega**2 / (2 * 4)
                self.assertGreaterEqual(tail + 1e-12, original)
                if delay == .4:
                    required = abs(omega) * delay + omega**2 / (2 * 2.5)
                    self.assertGreaterEqual(tail + 1e-12, required)

    def test_initial_budget_assumes_worst_case(self):
        budget = DelayBudget()
        self.assertAlmostEqual(budget.delay, .4)
        self.assert_safety_floors(budget, .4)

    def test_immediate_response_keeps_minimum_delay(self):
        budget = DelayBudget()
        budget.observe(0., 'forward', False)
        budget.observe(.2, 'forward', True)
        self.assertGreaterEqual(budget.delay, .2)

    def test_first_motion_excludes_one_observation_tick(self):
        # Motion is sampled before the new request. Repeating the request
        # while the motor is still idle must not restart the onset clock.
        for onset, expected in ((.4, .2), (.6, .4)):
            with self.subTest(onset=onset):
                budget = DelayBudget()
                for now in (0., .2, .4, .6):
                    budget.observe(now, 'forward', now >= onset)
                    self.assertGreaterEqual(budget.delay, .2)
                    if now == onset:
                        break
                self.assertAlmostEqual(budget.delay, expected)
                self.assert_safety_floors(budget, expected)


class DelayedRecoveryTests(unittest.TestCase):
    def assert_drained(self, trial):
        final = trial['trace'][-1]
        self.assertIsNone(final['direction'])
        self.assertFalse(any(final['queued']))

    def test_dropout_latches_fault_under_lag(self):
        trial = run(CASES['galley-a'], seconds=8, seed=73, policy='recovery',
                    stress='lag', delay_aware=True, dropout=range(6, 41))
        self.assertEqual(trial['result']['outcome'], 'FAULT_STOP')
        self.assertEqual(trial['trace'][-1]['state'], 'FAULT_STOP')
        self.assert_drained(trial)

    def test_timer_waits_for_pending_command_to_drain(self):
        trial = run(CASES['galley-a'], seconds=.4, policy='recovery',
                    stress='lag', delay_aware=True)
        expiry = trial['trace'][2]
        self.assertTrue(any(expiry['queued']))
        self.assertEqual(expiry['state'], 'STOPPING')
        self.assertEqual(trial['result']['outcome'], 'TIMEOUT')
        self.assertGreater(trial['result']['elapsed'], .4)
        self.assert_drained(trial)
