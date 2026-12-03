import copy
import math
import unittest

from model import SUGGESTED_IDS
from three_pose import checked_directions, encoder_result


def capture(slot, counts, angles):
    return dict(sample_id=slot, counts=counts, angles_deg=angles,
                identity={'host': 'test'}, feedback={'ids': list(SUGGESTED_IDS), 'offset_bytes': [[0, 0]]*14})


def fixture():
    return {
        'A': capture('a', [2037,167,4112,4154,2054,2157,1821,2055,1090,3013,2120,1291,456,3093], [0]*14),
        'B': capture('b', [1834,-15,3537,4449,1340,1857,2130,2439,1084,3240,2368,1810,210,3680],
                     [-30,-20,-40,-40,-45,-40,-40,-45,-30,-30,-20,-40,-40,-45]),
        'C': capture('c', [2474,453,4201,2859,2507,2563,1300,1604,924,2589,1916,923,1542,2373], [None]*14),
    }


class EncoderAnglesTests(unittest.TestCase):
    def test_saved_b_sign_and_raw_multiturn_give_independent_degrees(self):
        poses = fixture()
        original = copy.deepcopy(poses)
        result = encoder_result(poses)
        self.assertEqual(poses, original)
        self.assertEqual(result['sample_ids'], {'A':'a', 'B':'b', 'C':'c'})
        self.assertFalse(result['all_ranges_ready'])
        self.assertEqual(sum(row['status']=='ok' for row in result['joints']), 13)
        rows = {j['id']:j for j in result['joints']}
        self.assertEqual(rows[11]['b_delta_counts'], -182)
        self.assertEqual(rows[11]['b_deg'], -15.99609375)
        self.assertEqual(rows[11]['c_deg'], 25.13671875)
        self.assertEqual(rows[11]['direction_source'], 'saved_b_angle')
        self.assertEqual(rows[11]['expected_c_direction'], 1)
        self.assertEqual(rows[11]['b_residual_deg'], 4.00390625)
        self.assertIsNone(rows[11]['c_residual_deg'])
        self.assertEqual(rows[13]['sign'], -1)
        self.assertEqual(rows[13]['c_deg'], 1295*360/4096)
        self.assertEqual(rows[33]['status'], 'same_side')
        self.assertEqual(rows[33]['expected_c_direction'], 1)
        self.assertEqual(rows[33]['b_deg'], -6*360/4096)
        self.assertEqual(rows[33]['c_deg'], -166*360/4096)
        self.assertTrue(rows[33]['weak_b'])
        self.assertIsNone(rows[33]['range_rad'])
        self.assertIsNone(rows[33]['lower_deg'])

    def test_explicit_direction_overrides_manual_angle_and_unknown_stays_unknown(self):
        poses = fixture()
        poses['B']['directions'] = [1,None]+[-1]*12
        before = encoder_result(poses)['joints']
        self.assertEqual(before[0]['direction_source'], 'explicit')
        self.assertEqual(before[0]['expected_c_direction'], -1)
        self.assertIsNone(before[1]['expected_c_direction'])
        self.assertEqual(before[0]['sign'], -1)
        self.assertEqual(before[1]['status'], 'missing_b_direction')
        self.assertIsNone(before[1]['c_deg'])
        self.assertEqual(before[1]['c_magnitude_deg'], 25.13671875)
        poses['B']['angles_deg'][0] = 1.
        poses['C']['angles_deg'][0] = -999.
        after = encoder_result(poses)['joints']
        for key in ('b_deg','c_deg','sign','range_rad','status'):
            self.assertEqual(after[0][key], before[0][key])
        self.assertEqual(after[0]['b_residual_deg'], after[0]['b_deg']-1)
        self.assertEqual(after[0]['c_residual_deg'], after[0]['c_deg']+999)
        self.assertIsNone(after[1]['b_residual_deg'])

    def test_direct_differences_keep_multiple_turns_and_zero_endpoints(self):
        poses = dict(A=capture('a',[0]*14,[0]*14), B=capture('b',[-5120]*14,[-1]*14),
                     C=capture('c',[8192]*14,[4]*14))
        poses['C']['counts'][0] = 0
        result = encoder_result(poses)
        self.assertTrue(result['all_ranges_ready'])
        first, second = result['joints'][:2]
        self.assertEqual(first['range_rad'], [math.radians(-450), 0.])
        self.assertEqual(second['c_deg'], 720.)
        self.assertEqual(second['b_deg'], -450.)

    def test_missing_motion_weak_boundary_and_duplicate_are_local(self):
        poses = fixture()
        poses['A']['counts'][:4] = [0]*4
        poses['B']['counts'][:4] = [0,7,8,191]
        poses['C']['counts'][:4] = [12,-3,-3,191]
        rows = encoder_result(poses)['joints']
        self.assertEqual([r['status'] for r in rows[:4]], ['no_b_motion','weak_b','ok','duplicate_endpoints'])
        self.assertEqual(rows[0]['b_deg'], 0)
        self.assertIsNone(rows[0]['c_deg'])
        self.assertGreater(rows[0]['c_magnitude_deg'], 0)
        self.assertIsNotNone(rows[1]['c_deg'])
        self.assertIsNone(rows[1]['upper_deg'])
        self.assertFalse(rows[2]['weak_b'])
        self.assertIsNotNone(rows[2]['upper_deg'])
        self.assertIsNone(rows[3]['lower_deg'])
        self.assertEqual(rows[4]['status'], 'ok')

    def test_partial_snapshots_and_zero_manual_angles(self):
        p = fixture()
        for poses, status in [(None,'missing_a'), ({'A':p['A']},'missing_b'),
                              ({'A':p['A'],'B':p['B']},'missing_c')]:
            result = encoder_result(poses)
            self.assertFalse(result['all_ranges_ready'])
            self.assertEqual(len(result['joints']), len(SUGGESTED_IDS))
            self.assertEqual(result['joints'][0]['status'], status)
        p['B']['angles_deg'][0] = 0
        self.assertIsNone(encoder_result(p)['joints'][0]['b_direction'])
        p['B']['angles_deg'][0] = None
        self.assertIsNone(encoder_result(p)['joints'][0]['c_residual_deg'])
        del p['B']
        row = encoder_result(p)['joints'][0]
        self.assertEqual(row['c_magnitude_deg'], (2474-2037)*360/4096)
        self.assertIsNone(row['c_deg'])

    def test_direction_array_is_nullable_strict_and_copied(self):
        valid = [-1,1]+[None]*12
        self.assertEqual(checked_directions(valid), valid)
        self.assertIsNot(checked_directions(valid), valid)
        for invalid in [None, valid[:-1], list(range(14)), [True]*14, [-1.]*14, ['-1']*14]:
            with self.assertRaises(ValueError):
                checked_directions(invalid)


if __name__ == '__main__':
    unittest.main()
