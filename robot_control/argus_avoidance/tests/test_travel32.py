"""Synthetic motion across keyframes and loss of tracking."""
from functools import partial
import io
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, PropertyMock, patch
from contextlib import redirect_stderr
from urllib.error import HTTPError

from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.relative import Match
from argus_avoidance.v3.shadow import record, unpack
from argus_avoidance.v3.stationary_capture import capture
from argus_avoidance.v3.travel32 import INTERRUPTED_FORMAT, capture_to_file, main, track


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
    def test_real_fit_wraparound_gap(self):
        import numpy as np
        from argus_avoidance.v3.relative import _segments
        theta = np.radians(np.arange(1, 72)*5.)
        ring = np.column_stack((np.cos(theta), np.sin(theta)))
        self.assertEqual(len(_segments(ring, 0)[0]), 70)
        data = json.loads(json.dumps(trajectory(.1, 0.)))
        data['rows'][8]['sweep']['ranges'][0] = None
        result = track(data, study_gap=True, study_fit=True)
        x, y, heading = result['final_forward_mm_left_mm_ccw_deg']
        self.assertLess(math.hypot(x-100, y), 10.)
        self.assertLess(abs(heading), .5)
        data['rows'][18]['sweep']['ranges'][71] = None
        result = track(data, study_gap=True, study_fit=True)
        self.assertEqual(result['result'], 'LOST')
        self.assertIsNone(result['final_forward_mm_left_mm_ccw_deg'])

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

    def test_offline_gap_masks_ray_and_preserves_segment_metadata(self):
        data = trajectory(.25, 0.)
        data['rows'] = data['rows'][:5]
        data['samples'] = 5
        data['rows'][2]['sweep']['ranges'][38] = None
        with patch('argus_avoidance.v3.travel32.align',
                   return_value=Match('matched', (0., 0., 0.))) as align:
            result = track(data, study_gap=True)
        self.assertEqual(result['result'], 'STUDY_ONLY')
        self.assertEqual(result['accepted'], 5)
        self.assertEqual(result['partial_sweeps'], 1)
        self.assertTrue(result['study_gap'])
        self.assertFalse(result['drive_enabled'])
        masked = [call for call in align.call_args_list
                  if call.kwargs.get('current_gap') is not None]
        self.assertTrue(masked)
        self.assertTrue(all(len(call.args[1]) == 71 and
                            call.kwargs['current_gap'] == 38 for call in masked))
        self.assertTrue(any(len(call.args[0]) == 71 and
                            call.kwargs.get('reference_gap') == 38
                            for call in align.call_args_list))

    def test_offline_gap_does_not_allow_other_faults(self):
        for fault in ('multiple', 'repeated', 'bad_nodes', 'bad_time', 'range'):
            with self.subTest(fault=fault):
                data = trajectory(.25, 0.)
                second = data['rows'][1]['sweep']
                second['ranges'][38] = None
                if fault == 'multiple':
                    second['ranges'][39] = None
                elif fault == 'repeated':
                    data['rows'][3]['sweep']['ranges'][38] = None
                elif fault == 'bad_nodes':
                    second['nodes'] = 99
                elif fault == 'bad_time':
                    second['finished'] = data['rows'][1]['now'] + 1.
                else:
                    second['ranges'][39] = float('nan')
                with patch('argus_avoidance.v3.travel32.align',
                           return_value=Match('matched', (0., 0., 0.))):
                    result = track(data, study_gap=True)
                self.assertEqual(result['result'], 'LOST')
                self.assertIsNone(result['final_forward_mm_left_mm_ccw_deg'])

    def test_study_fit_uses_experimental_match_and_shorter_keyframes(self):
        data = trajectory(.25, 0.)
        data['rows'] = data['rows'][:5]
        data['samples'] = 5
        with patch('argus_avoidance.v3.travel32.align',
                   return_value=Match('matched', (.025, 0., 0.))) as align:
            result = track(data, study_fit=True)
        self.assertTrue(result['study_fit'])
        self.assertEqual(result['keyframe_changes'], 4)
        self.assertTrue(all(call.kwargs['study_fit'] for call in align.call_args_list))

    def test_study_flags_rejected_for_live_capture(self):
        for flag in ('--study-gap', '--study-fit'):
            with self.subTest(flag=flag), patch('sys.argv', [
                    'travel32', 'recording.json', '--profile', 'profile.json', flag]), \
                    patch('argus_avoidance.v3.travel32.BridgeC1Reader') as reader, \
                    redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as exit:
                main()
            self.assertEqual(exit.exception.code, 2)
            reader.assert_not_called()

    def test_http_fault_saves_only_verified_prefix(self):
        data = trajectory(.25, 0.)
        reader = Mock()
        type(reader).latest = PropertyMock(
            side_effect=[unpack(row['sweep']) for row in data['rows'][:4]])
        failure = HTTPError('http://private', 503, 'private error', None, None)
        fetch = Mock(side_effect=[{}] * 4 + [failure])
        clock = Mock(side_effect=[9.7, 10., 10., 10., 10.2, 10.2, 10.2,
                                  10.4, 10.4, 10.4, 10.6, 10.6])
        capture_with_fakes = partial(capture, fetch=fetch, clock=clock, sleep=Mock())
        profile = dict(front_deg=7.5, sensor_x=.08, sensor_y=0.)
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / 'recording.json'
            with patch('argus_avoidance.v3.stationary_capture.stationary', return_value='stopped'), \
                    patch('argus_avoidance.v3.travel32.capture', side_effect=capture_with_fakes):
                report = capture_to_file(output, profile, reader, 5)
            saved = json.loads(output.read_text())
            self.assertEqual(saved, json.loads(json.dumps(report)))
            self.assertEqual(saved['format'], INTERRUPTED_FORMAT)
            self.assertEqual(saved['result'], 'INTERRUPTED')
            self.assertEqual(saved['fault'], 'HTTP 503')
            self.assertFalse(saved['drive_enabled'])
            self.assertEqual(saved['samples'], 5)
            self.assertEqual(saved['recorded'], 3)
            self.assertEqual(saved['rows'], json.loads(json.dumps(data['rows'][:3])))
            self.assertNotIn('private', output.read_text())
            with self.assertRaisesRegex(ValueError, 'Unsupported recording format'):
                track(saved)
