"""Reproduce the published operator ranges from the real measurement windows."""
import hashlib
import json
import unittest
from pathlib import Path
from statistics import median

from three_pose import encoder_result
from worker import signed_position


ARCHIVE = Path(__file__).resolve().parents[2] / 'calibration' / 'ax650n-qmi8658a'


def load(name):
    return json.loads((ARCHIVE / name).read_bytes())


class ArchivedCalibrationTests(unittest.TestCase):
    def test_id33_revision_matches_probe_windows_and_preserves_other_joints(self):
        source_file = ARCHIVE / 'source/axeva-encoder-ranges.json'
        source = json.loads(source_file.read_bytes())
        final = load('axeva-encoder-ranges.json')
        survey = load('axera-tools-imu-survey.json')
        self.assertEqual(source['poses'], survey['captures']['three_pose']['poses'])
        self.assertEqual(source['session_id'], final['session_id'])
        changed = [a['id'] for a, b in zip(source['joints'], final['joints']) if a != b]
        self.assertEqual(changed, [33])
        ids = [row['id'] for row in final['joints']]
        self.assertEqual(ids, survey['model']['suggested_ids'])
        index = ids.index(33)
        for slot, pose in final['poses'].items():
            self.assertEqual(pose['single_turn_counts'], [n % 4096 for n in pose['counts']])
            provenance = pose['provenance']
            self.assertEqual(provenance['whole_body_sample_id'], source['sample_ids'][slot])
            sample = load(provenance['per_axis_evidence']['33'])
            self.assertEqual(sample['baseline_encoder_sha256'], hashlib.sha256(source_file.read_bytes()).hexdigest())
            self.assertEqual(sample['identity'], pose['identity'])
            positions = []
            for read in sample['collected']:
                probe = read['result']
                registers = {entry['address']: entry['bytes'] for entry in probe['inspect']}
                self.assertEqual((probe['id'], probe['ping_status'], probe['read_status']), (33, 0, 0))
                self.assertEqual(registers['0x28'], [0])
                self.assertEqual(registers['0x1F'], pose['feedback']['offset_bytes'][index])
                positions.append(signed_position(probe['position_raw']))
            self.assertEqual(positions, sample['observed_counts'])
            self.assertEqual(len(positions), 5)
            self.assertEqual(median(positions), pose['counts'][index])
        computed = encoder_result(final['poses'])
        self.assertEqual(computed['joints'], final['joints'])
        self.assertTrue(computed['all_ranges_ready'])

    def test_imu_profile_and_independent_mount_check_are_traceable(self):
        survey = load('axera-tools-imu-survey.json')
        profile = load('axera-tools-imu-profile.json')
        self.assertEqual(survey['profile'], profile)
        self.assertEqual(profile['calibrated'], {'gyro': True, 'accel': True, 'mount': False})
        self.assertEqual(set(survey['captures']['faces']), {'x+', 'x-', 'y+', 'y-', 'z+', 'z-'})
        (verification_path,) = (ARCHIVE / 'imu-mount-evidence').glob('imu-static-verification-*.json')
        verification = json.loads(verification_path.read_bytes())
        estimate = verification_path.parent / verification['estimate_file']
        self.assertEqual(hashlib.sha256(estimate.read_bytes()).hexdigest(), verification['estimate_sha256'])
        self.assertFalse(verification['verification']['passed'])
        self.assertFalse(verification['applied_to_live_profile'])
