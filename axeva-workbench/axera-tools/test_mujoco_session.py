"""Integrated workbench regression; requires the optional MuJoCo environment."""
import importlib.util
import math
import tempfile
import time
import unittest
from unittest.mock import patch

from calibration import FACES
from model import DEFAULT_MODEL, Model, SUGGESTED_IDS
from session import Session


@unittest.skipUnless(importlib.util.find_spec('mujoco'), 'MuJoCo is optional on the AX')
class MujocoWorkflow(unittest.TestCase):
    def test_calibrate_verify_export_and_recapture(self):
        from mujoco_backend import SERVO_SIGN, SERVO_ZERO
        with tempfile.TemporaryDirectory() as directory:
            session = Session(Model(DEFAULT_MODEL), directory, mujoco_enabled=True)
            session.connect(dict(mode='mujoco', device_label='fixture'))
            self.addCleanup(session.disconnect)

            def capture(kind, **values):
                session.capture(dict(kind=kind, **values))
                deadline = time.monotonic()+8
                while session.job['state'] == 'running' and time.monotonic() < deadline:
                    time.sleep(.02)
                self.assertEqual(session.job['state'], 'done', session.job)

            # Use the same route handlers' session entry points and real sample clock.
            capture('gyro')
            for face in FACES:
                capture('face', face=face)
            for heading in (0, 180):
                for angles in ([0, 0], [20, 0], [0, 20]):
                    capture('mount', heading=heading, rpy_deg=angles, reference_confirmed=True)
            session.solve_mount()
            capture('verify', rpy_deg=[-14, 7], reference_confirmed=True)
            self.assertTrue(session.export()['captures']['verification'][-1]['result']['passed'])

            ids = list(SUGGESTED_IDS)
            def snapshot(slot, angle):
                return session.snapshot_servos(dict(ids=ids, pose=slot, angles_rad=[angle]*14))

            snapshot('B', .25)
            snapshot('A', 0.)
            mapping = session.solve_servo_zero(dict(ids=ids, reference_confirmed=True))
            self.assertEqual([j['sign'] for j in mapping['mapping']], SERVO_SIGN)
            self.assertEqual([j['zero'] for j in mapping['mapping']], SERVO_ZERO)
            self.assertTrue(snapshot('C', .12)['verification']['passed'])
            self.assertTrue(session.export()['profile']['quality']['servo_calibration']['holdout']['passed'])
            def endpoint(joint, side, angle):
                return session.capture_servo_endpoint(dict(joint=joint, endpoint=side,
                                                          angle_rad=angle, port='/dev/ttyS1'))

            for row in mapping['mapping']:
                endpoint(row['joint'], 'min', -.20)
                with self.assertRaises(ValueError):
                    session.export_servo_ranges()
                with self.assertRaises(ValueError):
                    endpoint(row['joint'], 'max', -.20)
                endpoint(row['joint'], 'max', .31)
            ranges = session.export_servo_ranges()
            self.assertTrue(ranges['simulated'])
            firmware = session.export_robot_calibration()
            self.assertEqual(firmware['intended_use'], 'offline_test_only')
            self.assertEqual(firmware['imu']['accel_matrix'], session.profile['accel_matrix'])
            self.assertEqual([j['offset_bytes'] for j in firmware['joints']], [[0, 0]]*14)
            self.assertEqual([j['policy_goal_range_rad'] for j in firmware['joints']],
                             [j['valid_range_rad'] for j in ranges['joints']])
            original = session.backend.snapshot_pose
            def changed_frame(*args):
                snap = original(*args)
                snap['offset_bytes'][0] = [1, 0]
                return snap
            with patch.object(session.backend, 'snapshot_pose', side_effect=changed_frame):
                with self.assertRaisesRegex(ValueError, '偏移'):
                    endpoint(mapping['mapping'][0]['joint'], 'max', .30)
            self.assertEqual(ranges, session.export_servo_ranges())
            self.assertEqual([j['id'] for j in ranges['joints']], ids)
            for row in ranges['joints']:
                self.assertAlmostEqual(row['range_rad'][0], -.20, delta=math.pi/4096)
                self.assertAlmostEqual(row['range_rad'][1], .31, delta=math.pi/4096)
                lo, hi = row['endpoint_counts']
                self.assertGreater((hi-lo)*row['sign'], 0)
            read = session.backend.snapshot_pose
            def faulty(*args):
                snap = read(*args)
                snap['positions'][0] += 80
                return snap
            with patch.object(session.backend, 'snapshot_pose', side_effect=faulty):
                self.assertFalse(snapshot('C', .12)['verification']['passed'])
            with self.assertRaises(ValueError):
                session.export_servo_ranges()
            snapshot('A', .02)
            self.assertNotIn('servo_calibration', session.state()['profile']['quality'])
            self.assertNotIn('C', session.state()['servo_poses'])
