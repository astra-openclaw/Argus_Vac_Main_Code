"""Synthetic motion across keyframes and loss of tracking."""
import math
import unittest
from unittest.mock import patch

from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.relative import Match
from argus_avoidance.v3.shadow import record
from argus_avoidance.v3.travel32 import track


def trajectory(dx, turn, moving_samples=20):
    room = ROOMS['lounge']
    sensor = Sensor(room, 37, .005)
    x, y, yaw = room.start
    rows = []
    for i in range(25):
        fraction = min(1., i/moving_samples)
        t = 10+i*.2
        pos = (x+fraction*dx, y, yaw+math.radians(turn*fraction))
        rows.append(dict(now=t, sweep=record(sensor.sweep(pos, i+1, t))))
    return dict(rows=rows, pose=[7.5, .08, 0.], samples=len(rows))


class TravelTests(unittest.TestCase):
    def test_known_offsets_beyond_initial_reference(self):
        for dx, turn in ((.25, 0.), (0., 15.), (.2, 10.)):
            result = track(trajectory(dx, turn))
            self.assertFalse(result['drive_enabled'])
            self.assertGreater(result['keyframe_changes'], 1)
            x, y, heading = result['final_forward_mm_left_mm_ccw_deg']
            self.assertLess(math.hypot(x-dx*1000, y), 10.)
            self.assertAlmostEqual(heading, turn, delta=.5)

    def test_final_pose_and_median_during_motion(self):
        data = trajectory(.25, 0., moving_samples=24)
        data['rows'] = data['rows'][:5]
        data['samples'] = 5
        matches = [Match('matched', (x/1000, 0., 0.))
                   for x in (10, 20, 10, 30, 10, 40, 10)]
        with patch('argus_avoidance.v3.travel32.align', side_effect=matches):
            result = track(data)
        self.assertEqual(result['result'], 'STUDY_ONLY')
        self.assertEqual(result['accepted'], 5)
        final = result['final_forward_mm_left_mm_ccw_deg']
        median = result['last_five_median_forward_mm_left_mm_ccw_deg']
        self.assertEqual(final, [40., 0., 0.])
        self.assertEqual(median, [20., 0., 0.])

    def test_loss_does_not_rebase_or_report_arrival(self):
        with patch('argus_avoidance.v3.travel32.align', return_value=Match('outside_window')):
            result = track(trajectory(.2, 10.))
        self.assertEqual(result['fault'], 'registration')
        self.assertEqual(result['accepted'], 1)
        self.assertEqual(result['keyframe_changes'], 0)
        self.assertIsNone(result['final_forward_mm_left_mm_ccw_deg'])
        self.assertIsNone(result['last_five_median_forward_mm_left_mm_ccw_deg'])

    def test_missing_sector_stops_map(self):
        data = trajectory(.25, 0.)
        data['rows'][10]['sweep']['ranges'][38] = None
        result = track(data)
        self.assertEqual(result['fault'], 'incomplete')
        self.assertLessEqual(result['endpoint_map']['accepted'], 10)
        self.assertIsNone(result['final_forward_mm_left_mm_ccw_deg'])
        self.assertIsNone(result['last_five_median_forward_mm_left_mm_ccw_deg'])
