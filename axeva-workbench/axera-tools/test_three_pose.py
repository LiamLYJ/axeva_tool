import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from model import DEFAULT_MODEL, Model, SUGGESTED_IDS
from session import Session


class ThreePoseTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.s = Session(Model(DEFAULT_MODEL), folder.name)
        self.s.config = dict(mode='ssh', host='board', device_label='robot')
        self.s.connected = True
        self.s.backend = MagicMock()
        self.ids = list(SUGGESTED_IDS)
        self.n = len(self.ids)
        self.port = '/dev/ttyS1'

    def tokens(self):
        return {k: v['sample_id'] for k, v in self.s.state()['three_pose']['poses'].items()}

    def feedback(self, positions, run_id=None):
        return dict(ids=self.ids, port=self.port, positions=positions,
                    positions_raw=[(0x8000 | -p) if p < 0 else p for p in positions],
                    offset_bytes=[[0, 1] for _ in self.ids], mouth_torque=0,
                    torque=[int(bool(run_id) and i % 2 == 0) for i in range(self.n)], run_id=run_id)

    def capture(self, slot, positions, run_id=None, **options):
        self.s.backend.request.return_value = self.feedback(positions, run_id)
        self.s.capture_three_pose(dict(pose=slot, port=self.port, run_id=run_id, sample_ids=self.tokens(), **options))

    def angles(self, slot, angles):
        return self.s.update_three_pose(dict(pose=slot, angles_deg=angles, sample_ids=self.tokens()))

    def solve(self):
        return self.s.update_three_pose(dict(sample_ids=self.tokens()), solve=True)

    def test_three_captures_mixed_and_off_signed_asymmetric_and_wrapped(self):
        signs = [(-1)**i for i in range(self.n)]
        a = [4090 if s == 1 else -3 for s in signs]
        b = [45 if i % 3 else -20 for i in range(self.n)]
        c = [-20 if v == 45 else 45 for v in b]
        b[4], c[4] = 205, -15
        b[5], c[5] = 0, -45
        self.capture('A', a, 'first-run')
        self.assertEqual(self.s.state()['three_pose']['poses']['A']['angles_deg'], [0]*self.n)
        to_counts = lambda values: [(z + round(sign*q*4096/360)) % 4096
                                    for z, sign, q in zip(a, signs, values)]
        self.capture('B', to_counts(b), 'mixed-run')
        self.s.backend.request.assert_called_with('hold-measure', run_id='mixed-run')
        self.angles('B', b)
        self.capture('C', to_counts(c))
        self.s.backend.request.assert_called_with('snapshot', port=self.port, ids=self.ids, allow_signed=True)
        self.angles('C', c)
        result = self.solve()
        self.assertTrue(result['all_fits_ok'])
        for i, row in enumerate(result['joints']):
            self.assertEqual((row['id'], row['zero_count'], row['sign']), (self.ids[i], a[i], signs[i]))
            self.assertEqual([row['lower_deg'], row['upper_deg']], sorted([b[i], c[i]]))
        exported = self.s.export_three_pose()
        self.assertEqual(exported['poses']['A']['feedback']['positions_raw'][1], 0x8003)
        for record in (exported, self.s.export_three_pose_encoder()):
            self.assertEqual(record['poses']['A']['counts'][1], -3)
            self.assertEqual(record['poses']['A']['single_turn_counts'][1], 4093)
        self.assertEqual(json.loads(next(self.s.out_dir.glob('survey-*.json')).read_text())
                         ['captures']['three_pose']['result'], result)
        self.assertFalse(self.s.profile['quality'].get('servo_calibration'))
        self.assertEqual(self.s.captures['servo_snapshots'], [])
        old = self.tokens()
        self.capture('B', to_counts(b))
        self.assertIsNone(self.s.state()['three_pose']['result'])
        with self.assertRaises(ValueError):
            self.s.update_three_pose(dict(pose='B', angles_deg=b, sample_ids=old))
        self.capture('A', a)
        self.assertEqual(list(self.tokens()), ['A'])

    def test_multiturn_range_and_recall_use_signed_feedback(self):
        for slot, count in zip('ABC', [-60, -4156, 109]):
            self.capture(slot, [count]*self.n)
        self.angles('B', [-360]*self.n)
        self.angles('C', [169*360/4096]*self.n)
        result = self.solve()
        self.assertTrue(result['all_fits_ok'])
        self.assertEqual(result['joints'][0]['lower_deg'], -360)
        self.s.control_pose_hold('recall', dict(pose='A', port=self.port, supported=True,
                                                sample_id=self.tokens()['A']))
        self.s.backend.request.assert_called_with('hold-recall', port=self.port, ids=self.ids,
            pose='A', positions=[-60]*self.n, offset_bytes=[[0, 1]]*self.n)
        self.capture('B', [-60]*self.n)  # Same phase as -4156, missing the measured revolution.
        self.angles('B', [-360]*self.n)
        self.assertFalse(self.solve()['all_fits_ok'])

    def test_partial_recall_pins_saved_signed_pose_and_release_confirmation(self):
        positions = [4090, -60, 4449] + [1300]*(self.n-3)
        self.capture('A', positions)
        token = self.tokens()['A']
        request = dict(pose='A', sample_id=token, supported=True, run_id='run', port=self.port,
                       release_tokens={'11': 'release-one'}, rearm_released=True)
        self.s.backend.request.reset_mock()
        for updates in (dict(sample_id='old'), dict(supported=False), dict(rearm_released=False),
                        dict(run_id=None), dict(release_tokens={}), dict(release_tokens={'34': 'other'}),
                        dict(release_tokens={'11': ''}), dict(port='/dev/ttyS2')):
            with self.subTest(updates=updates), self.assertRaises(ValueError):
                self.s.control_pose_hold('recall', dict(request, **updates))
        self.s.backend.request.assert_not_called()
        self.s.control_pose_hold('recall', request)
        self.s.backend.request.assert_called_once_with(
            'hold-recall-live', port=self.port, ids=self.ids, pose='A', positions=positions,
            offset_bytes=[[0, 1]]*self.n, run_id='run', release_tokens={'11': 'release-one'},
            confirmed=True, sample_id=token, target_source='three_pose')
        self.assertEqual(self.tokens(), {'A': token})

    def test_count_directions_survive_reload_and_keep_external_observations(self):
        n = self.n
        self.capture('A', [100]*n)
        self.capture('B', [-100]*n)
        self.angles('B', [-20]*n)
        self.capture('C', [400]*n)
        req = dict(sample_ids=self.tokens(), directions=[1]*n, previous_directions=None,
                   previous_b_angles_deg=[-20]*n)
        section = self.s.state()['three_pose']
        self.assertNotIn('directions', section['poses']['B'])
        self.assertEqual(section['encoder_result']['joints'][0]['b_direction'], -1)
        with self.assertRaises(ValueError):
            self.s.save_three_pose_directions(dict(req, previous_b_angles_deg=[1]*n))
        self.s.save_three_pose_directions(req)
        self.assertEqual(self.s.state()['three_pose']['poses']['B']['angles_deg'], [-20]*n)
        self.assertEqual(self.s.state()['three_pose']['poses']['B']['directions'], [1]*n)
        with self.assertRaises(ValueError):
            self.s.save_three_pose_directions(req)
        export = self.s.export_three_pose_encoder()
        self.assertEqual(export['poses']['C']['angles_deg'], [None]*n)
        row = export['joints'][0]
        self.assertEqual(row['sign'], -1)
        self.assertAlmostEqual(row['c_deg'], -300*360/4096)
        self.assertAlmostEqual(row['b_deg'], 200*360/4096)
        self.assertIsNone(self.s.captures['three_pose']['result'])
        disk = json.loads(next(self.s.out_dir.glob('survey-*.json')).read_text())['captures']
        self.s.captures = disk
        self.assertEqual(self.s.export_three_pose_encoder(), export)
        self.angles('C', [-25]*n)
        self.assertEqual(self.s.export_three_pose_encoder()['joints'][0]['c_deg'], row['c_deg'])
        self.capture('C', [101]*n)
        self.assertEqual(self.s.state()['three_pose']['poses']['B']['directions'], [1]*n)
        self.capture('B', [-105]*n)
        self.assertNotIn('directions', self.s.state()['three_pose']['poses']['B'])
        self.capture('A', [0]*n)
        with self.assertRaises(ValueError):
            self.s.export_three_pose_encoder()

    def test_sign_only_ab_export_and_optional_c_checks_across_recapture(self):
        n = self.n
        self.assertTrue(self.s.state()['three_pose']['supports_direction_reference'])
        self.capture('A', [100]*n)
        with self.assertRaises(ValueError):
            self.capture('B', [120]*n, is_endpoint='false')
        self.capture('B', [123]*n, is_endpoint=False)
        self.s.save_three_pose_directions(dict(pose='B', sample_ids=self.tokens(), directions=[-1]*n,
            previous_directions=None, previous_angles_deg=[None]*n))
        ab = self.s.export_three_pose_encoder()
        self.assertFalse(self.s.state()['three_pose']['poses']['B']['is_endpoint'])
        self.assertEqual(set(ab['poses']), {'A','B'})
        self.assertEqual(ab['directions_ready_count'], n)
        self.assertTrue(ab['all_directions_ready'])
        self.assertFalse(ab['all_ranges_ready'])
        self.assertTrue(all(j['zero_count'] == 100 and j['sign'] == -1 and
                            j['c_deg'] is None and j['range_rad'] is None for j in ab['joints']))
        self.capture('C', [80]*n)
        with self.assertRaisesRegex(ValueError, 'B.+端点'):
            self.solve()
        req = dict(pose='C', sample_ids=self.tokens(), directions=[1]*n,
                   previous_directions=None, previous_angles_deg=[None]*n)
        self.s.save_three_pose_directions(req)
        with self.assertRaisesRegex(ValueError, '其他页面'):
            self.s.save_three_pose_directions(dict(req, directions=[-1]*n))
        self.assertEqual(self.s.state()['three_pose']['poses']['C']['directions'], [1]*n)
        self.capture('B', [150]*n, is_endpoint=True)
        self.s.save_three_pose_directions(dict(sample_ids=self.tokens(), directions=[-1]*n,
            previous_directions=None, previous_b_angles_deg=[None]*n))
        self.assertTrue(self.s.export_three_pose_encoder()['all_ranges_ready'])
        self.capture('C', [100]*n)
        self.assertNotIn('directions', self.s.state()['three_pose']['poses']['C'])
        with self.assertRaisesRegex(ValueError, '其他页面'):
            self.s.save_three_pose_directions(dict(req, sample_ids=self.tokens(), previous_angles_deg=[0]*n))
        self.s.save_three_pose_directions(dict(req, sample_ids=self.tokens(), directions=[0]*n))
        self.assertTrue(self.s.export_three_pose_encoder()['all_ranges_ready'])
        self.assertTrue(all(j['c_direction'] == 0 and j['upper_deg'] == 0
                            for j in self.s.export_three_pose_encoder()['joints']))

    def test_invalid_angles_missing_same_side_and_ambiguous_data(self):
        for slot, p in zip('ABC', [1000, 1001, 999]):
            self.capture(slot, [p]*self.n)
        with self.assertRaises(ValueError):
            self.angles('A', [1]*self.n)
        for invalid in ([True]*self.n, [math.inf]*self.n, [1], [math.nan]*self.n):
            with self.assertRaises(ValueError):
                self.angles('B', invalid)
        self.angles('B', [None]+[.1]*(self.n-1))
        self.angles('C', [-.1]*self.n)
        with self.assertRaisesRegex(ValueError, 'ID 10'):
            self.solve()
        self.angles('B', [-15]+[.1]*(self.n-1))
        with self.assertRaisesRegex(ValueError, '负端'):
            self.solve()
        self.angles('B', [45]+[.1]*(self.n-1))
        with self.assertRaisesRegex(ValueError, '这一列'):
            self.s.update_three_pose(dict(pose='B', sample_ids=self.tokens(), angles_deg=[10]*self.n,
                                          previous_angles_deg=[None]*self.n))
        rows = self.solve()['joints']
        self.assertEqual([r['fit_status'] for r in rows], ['mismatch']+['ambiguous']*(self.n-1))
        self.assertTrue(all(r['sign'] is None for r in rows))
        self.assertEqual(rows[0]['upper_deg'], 45)
        with patch.object(self.s, 'save', side_effect=OSError('disk')):
            with self.assertRaises(OSError):
                self.angles('B', [12]*self.n)
        self.assertEqual(self.s.export_three_pose()['joints'], rows)

    def test_measuring_requires_same_source_offsets_and_valid_stable_feedback(self):
        with self.assertRaises(ValueError):
            self.capture('B', [100]*self.n)
        self.capture('A', [100]*self.n)
        args = dict(pose='B', port=self.port, sample_ids=self.tokens())
        fb = self.feedback([500]*self.n)
        for bad in (dict(positions_raw=[0x8003]*self.n), dict(torque=[1]*self.n), dict(ids=self.ids[::-1]),
                    dict(mouth_torque=1), dict(offset_bytes=[[0, 0]]*self.n)):
            self.s.backend.request.return_value = dict(fb, **bad)
            with self.assertRaises(ValueError):
                self.s.capture_three_pose(args)
        self.s.backend.request.side_effect = [fb, self.feedback([506]*self.n)]
        with self.assertRaisesRegex(ValueError, '不稳定'):
            self.s.capture_three_pose(args)
        self.s.config['host'] = 'other-board'
        with self.assertRaisesRegex(ValueError, '不一致'):
            self.s.capture_three_pose(args)
        self.assertEqual(set(self.tokens()), {'A'})

    def test_unpowered_recapture_checks_unwrapped_displacement_before_replacing_slot(self):
        self.capture('A', [0]*self.n)
        self.capture('B', [-16]*self.n)
        self.angles('B', [-2]*self.n)
        previous = self.s.state()['three_pose']
        args = dict(pose='B', port=self.port, sample_ids=self.tokens())
        for first, second in [(300,4396), (4095,-1), (4400,305), (-2,3)]:
            with self.subTest(first=first, second=second):
                self.s.backend.request.side_effect = [
                    self.feedback([first]+[12]*(self.n-1)), self.feedback([second]+[12]*(self.n-1))]
                with self.assertRaisesRegex(ValueError, '不稳定'):
                    self.s.capture_three_pose(args)
                self.assertEqual(self.s.state()['three_pose'], previous)
        # Movement of four counts across signed zero or beyond one turn is stable.
        self.s.backend.request.side_effect = [self.feedback([-2,4400]+[12]*(self.n-2)),
                                              self.feedback([2,4396]+[12]*(self.n-2))]
        new = self.s.capture_three_pose(args)
        self.assertEqual(new['counts'][:2], [2,4396])
        self.assertNotEqual(new['sample_id'], args['sample_ids']['B'])
