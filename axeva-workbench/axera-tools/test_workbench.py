"""Numerical, protocol, rejection, HTTP and live demo integration tests. No hardware."""
import copy
import json
import math
from pathlib import Path
import random
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from unittest.mock import patch

from cad_preview import plate_stl, read_assembly
from calibration import (FACES, G, corrected, empty_profile, fit_accel, fit_mount,
                         statistics_for, validate_profile, verify_static)
from math3d import angle, axis_angle, conj, fit_rotation, norm, rotate, rpy
from model import AXEVA_ROOT, HOME, Model, NAMES, PROJECT_ROOT
from mujoco_adapter import qmi_sample, sample_from_kinematics
from server import DEFAULT_MODEL, handler
from session import Session
from transport import Demo, Worker
from worker import ProbeWorker, sample_from_event, servo_from_result


def samples_for(direction, n=100, offset=0):
    demo = Demo({})
    demo.set_pose(direction)
    result = []
    for i in range(n):
        sample = demo.sample()
        sample.update(host_time=offset+i*.02, seq=i+1, wall_time=1700000000+i*.02)
        result.append(sample)
    return result


def completed_accel():
    faces = {face: statistics_for(samples_for([x/G for x in value])) for face, value in FACES.items()}
    matrix, offset, quality = fit_accel(faces)
    p = empty_profile()
    p.update(accel_matrix=matrix, accel_offset=offset, device_label='test-unit', demo=True)
    p['calibrated']['accel'] = True
    p['quality']['accel'] = quality
    return p


class CalibrationTests(unittest.TestCase):
    def test_mujoco_kinematics_adapter_emits_qmi_units_and_raw_counts(self):
        sample = qmi_sample([G, 0., -G], [math.pi/2, 0., 0.],
                            [1., 0., 0., 0.], 0x1000001, 1.25)
        self.assertEqual(sample['timestamp_count'], 1)
        self.assertEqual(sample['raw_acceleration'], [4096, 0, -4096])
        self.assertEqual(sample['raw_angular_velocity'], [1440, 0, 0])
        self.assertEqual(sample['frame'], 'sensor')
        static = sample_from_kinematics(
            rpy(math.pi/2, 0.), [0., 0., 0.], [0., 0., 0.],
            [0., 0., -G], 10, 2.)
        self.assertAlmostEqual(static['acceleration_m_s2'][1], G, delta=.003)
        self.assertAlmostEqual(norm(static['acceleration_m_s2']), G, delta=.003)

    def test_static_holdout_checks_mount_direction_not_only_gravity_magnitude(self):
        demo = Demo({})
        roll, pitch = math.radians(12), math.radians(-10)
        expected_direction = rotate(conj(rpy(roll, pitch)), [0., 0., 1.])
        sensor_direction = rotate(conj(demo.mount), expected_direction)
        samples = samples_for(sensor_direction)
        profile = completed_accel()
        profile['calibrated'].update(gyro=True, mount=True)
        profile['gyro_bias_rad_s'] = [.012, -.008, .006]
        profile['sensor_to_body_wxyz'] = demo.mount
        expected = [G*x for x in expected_direction]
        good = verify_static(samples, profile, expected)
        self.assertTrue(good['passed'], good)
        profile['sensor_to_body_wxyz'] = [1., 0., 0., 0.]
        bad = verify_static(samples, profile, expected)
        self.assertLess(bad['mean_gravity_error_m_s2'], .2)
        self.assertGreater(bad['gravity_direction_error_deg'], 2.)
        self.assertFalse(bad['passed'])

    def test_six_faces_recover_bias_and_scale_on_unseen_directions(self):
        p = completed_accel()
        for axis, scale, bias in zip(range(3), [1.02, .98, 1.01], [.18, -.12, .09]):
            self.assertAlmostEqual(p['accel_matrix'][axis][axis], scale, delta=.002)
            self.assertAlmostEqual(p['accel_offset'][axis], -bias*scale, delta=.005)
        sample = samples_for([.6, 0., .8])[0]
        result = corrected(sample, p)
        self.assertAlmostEqual(math.sqrt(sum(x*x for x in result['acceleration_m_s2'])), G, delta=.06)

    def test_mount_recovers_large_sensor_rotation_on_held_out_pose(self):
        q = rpy(.5, -.7, 1.2)
        pairs = [(rotate(conj(q), v), v) for v in ([0, 0, 1], [.5, 0, 1], [0, .5, 1], [-.3, -.3, 1])]
        found, residuals = fit_rotation(pairs)
        test = [.21, -.4, .87]
        self.assertLess(angle(rotate(found, rotate(conj(q), test)), test), 1e-7)
        self.assertLess(max(residuals), 1e-4)

    def test_mount_uses_both_headings_and_requires_observability(self):
        p = completed_accel()
        demo = Demo({})
        captures = []
        for heading in (0, 180):
            for roll, pitch in ((0., 0.), (.4, 0.), (0., -.4), (-.3, .2)):
                expected = rotate(conj(rpy(roll, pitch)), [0, 0, 1])
                raw = rotate(conj(demo.mount), expected)
                stats = statistics_for(samples_for(raw))
                captures.append(dict(heading=heading, mean=stats['mean'], expected=expected))
        q, quality = fit_mount(captures, p)
        self.assertLess(quality['mean_residual_deg'], .1)
        test = [.3, .1, .95]
        self.assertLess(angle(rotate(q, rotate(conj(demo.mount), test)), test), .002)
        with self.assertRaisesRegex(ValueError, '各至少'):
            fit_mount(captures[:4], p)
        with self.assertRaisesRegex(ValueError, '过于接近'):
            fit_rotation([([0, 0, 1], [0, 0, 1])]*4)
        repeated = [([0, 0, 1], [0, 0, 1]), ([0, 0, 1], [0, 0, 1]),
                    ([1, 0, 0], [1, 0, 0])]
        with self.assertRaisesRegex(ValueError, '三个不同'):
            fit_rotation(repeated)

    def test_static_capture_rejects_frozen_stale_moving_and_saturation(self):
        original = samples_for([0, 0, 1])
        statistics_for(original)
        cases = []
        frozen = copy.deepcopy(original)
        for s in frozen:
            s['raw_acceleration'], s['raw_angular_velocity'] = [0, 0, 4096], [0, 0, 0]
        cases.append((frozen, '完全固定'))
        stale = copy.deepcopy(original)
        stale[1]['timestamp_count'] = stale[0]['timestamp_count']
        cases.append((stale, '重复'))
        saturation = copy.deepcopy(original)
        saturation[0]['raw_acceleration'][0] = 32767
        cases.append((saturation, '量程'))
        moving = copy.deepcopy(original)
        for i, s in enumerate(moving):
            s['angular_velocity_rad_s'][0] = .1 if i % 2 else -.1
        cases.append((moving, '振动'))
        for data, message in cases:
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                statistics_for(data)

    def test_counter_rollover_is_accepted(self):
        samples = samples_for([0, 0, 1])
        for i, sample in enumerate(samples):
            sample['timestamp_count'] = ((1 << 24)-50+2*i) % (1 << 24)
        statistics_for(samples)

    def test_import_rejects_nonfinite_bad_quaternion_and_wrong_sensor(self):
        valid = completed_accel()
        validate_profile(valid)
        cases = [('sensor', 'LSM6DSV'), ('gyro_bias_rad_s', [float('nan'), 0, 0]),
                 ('sensor_to_body_wxyz', [0, 0, 0, 0]), ('demo', None)]
        for key, value in cases:
            p = copy.deepcopy(valid)
            p[key] = value
            with self.subTest(key=key), self.assertRaises((ValueError, TypeError)):
                validate_profile(p)

    def test_inactive_profile_coefficients_are_not_applied(self):
        sample = samples_for([0, 0, 1])[0]
        p = completed_accel()
        p['gyro_bias_rad_s'] = [.1, .1, .1]
        p['calibrated'] = dict(accel=False, gyro=False, mount=False)
        self.assertEqual(corrected(sample, p)['acceleration_m_s2'], sample['acceleration_m_s2'])
        self.assertEqual(corrected(sample, p)['angular_velocity_rad_s'], sample['angular_velocity_rad_s'])
        with self.assertRaisesRegex(ValueError, '安装方向未标定'):
            corrected(sample, p, body=True)


class CadPreviewTests(unittest.TestCase):
    def test_pcb_drill_is_open_through_both_faces(self):
        data = plate_stl((0., 0., 12., 10.), [(4., 5., 2.)], 0., 1.6)
        areas = {0.: 0., 1.6: 0.}
        for face in struct.iter_unpack('<12fH', data[84:]):
            a, b, c = face[3:6], face[6:9], face[9:12]
            if a[2] == b[2] == c[2]:
                area = ((b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0]))/2
                areas[round(a[2], 1)] += area
        # Each drill has a regular 64-sided cross-section.
        expected = 120. - 32*4*math.sin(math.tau/64)
        self.assertAlmostEqual(areas[0.], -expected, places=5)
        self.assertAlmostEqual(areas[1.6], expected, places=5)

    @unittest.skipUnless(DEFAULT_MODEL.is_file(), 'Axeva submodule not initialized')
    def test_assembly_uses_cad_placements_and_source_units(self):
        cad = AXEVA_ROOT/'cad'
        assembly = json.loads((cad/'fusion/assembly_manifest.json').read_bytes())
        view, assets = read_assembly(cad)
        printed = [p for p in assembly['instances'] if p['body'] != 'unplaced']
        visuals = [v for v in view['visuals'] if v['mesh'].startswith('part_')]
        self.assertEqual(len(visuals), len(printed))
        self.assertEqual(set(assets), {v['mesh'] for v in view['visuals']})
        for vis, part in zip(visuals, printed):
            key = f"part_{part['part_id']:02d}"
            self.assertEqual(vis['mesh'], key)
            self.assertEqual(view['meshes'][key]['scale'], [.001]*3)
            for i, row in enumerate(part['transform'][:3]):
                self.assertAlmostEqual(vis['pos'][i], row[3]/1000)
                for j, axis in enumerate(((1, 0, 0), (0, 1, 0), (0, 0, 1))):
                    self.assertAlmostEqual(rotate(vis['quat'], axis)[i], row[j], places=5)
        self.assertEqual(view['meshes']['np_f970']['scale'], [1.]*3)
        self.assertFalse(any('stand' in v['body'].lower() for v in view['visuals']))


@unittest.skipUnless(DEFAULT_MODEL.is_file(), 'Axeva submodule not initialized')
class ModelTests(unittest.TestCase):
    def test_joint_order_and_flat_sole_specific_force(self):
        model = Model(DEFAULT_MODEL)
        self.assertEqual(model.order, NAMES)
        self.assertEqual(model.info()['policy_default_rad'], HOME)
        self.assertEqual(model.info()['suggested_ids'],
                         (10, 11, 12, 13, 14, 30, 31, 32, 33, 20, 21, 22, 23, 24))
        standing = [0 if i in (1, 10) else value for i, value in enumerate(HOME)]
        force, disagreement = model.expected(standing)
        self.assertLess(disagreement, 1e-5)
        self.assertLess(angle(force, [0, 0, 1]), 1e-6)
        with self.assertRaisesRegex(ValueError, '双脚'):
            model.expected(HOME)

    def test_servo_mapping_recovers_zero_and_sign_from_two_external_poses(self):
        model = Model(DEFAULT_MODEL)
        ids = list(model.info()['suggested_ids'])
        zeros = [1600+index*31 for index in range(14)]
        signs = [1 if index % 2 else -1 for index in range(14)]
        angles_a = [0.] * 14
        angles_b = [.25] * 14
        positions_a = list(zeros)
        positions_b = [zero+sign*round(angle*4096/(2*math.pi))
                       for zero, sign, angle in zip(zeros, signs, angles_b)]
        result = model.calibrate_servo_mapping(
            ids,
            [dict(angles_rad=angles_a, positions=positions_a),
             dict(angles_rad=angles_b, positions=positions_b)],
            True)
        self.assertEqual([item['id'] for item in result['mapping']], ids)
        self.assertEqual([item['zero'] for item in result['mapping']], zeros)
        self.assertEqual([item['sign'] for item in result['mapping']], signs)
        self.assertLessEqual(max(item['residual_counts'] for item in result['mapping']), 1)
        with self.assertRaisesRegex(ValueError, '外部'):
            model.calibrate_servo_mapping(
                ids, [dict(angles_rad=angles_a, positions=positions_a),
                      dict(angles_rad=angles_b, positions=positions_b)], False)

    def test_servo_mapping_rejects_policy_default_outside_encoder_turn(self):
        model = Model(DEFAULT_MODEL)
        ids = list(model.info()['suggested_ids'])
        zeros = [100] * 14
        zeros[1] = 30
        angles_a = [0.] * 14
        angles_b = [.25] * 14
        positions_b = [zero+round(angle*4096/(2*math.pi))
                       for zero, angle in zip(zeros, angles_b)]
        with self.assertRaisesRegex(ValueError, '训练默认角映射到'):
            model.calibrate_servo_mapping(
                ids, [dict(angles_rad=angles_a, positions=zeros),
                      dict(angles_rad=angles_b, positions=positions_b)], True)


class ProtocolTests(unittest.TestCase):
    def test_ssh_worker_uses_cross_platform_pipe_readers(self):
        helper = """
import json, sys
for line in sys.stdin:
    request = json.loads(line)
    if request['action'] == 'connect':
        assert request['binary_dir'] == '/root/axeva_fw/bin'
        result = dict(who_am_i=5, revision=46)
    elif request['action'] == 'sample':
        result = dict(timestamp_count=2, temperature_c=25.,
                      raw_acceleration=[0, 0, 4096], raw_angular_velocity=[0, 0, 0],
                      acceleration_m_s2=[0., 0., 9.80665],
                      angular_velocity_rad_s=[0., 0., 0.])
    elif request['action'] == 'snapshot':
        result = dict(positions=[2048]*14, torque=[0]*14, mouth_torque=0)
    else:
        result = True
    print(json.dumps({'result': result}), flush=True)
"""
        real_popen = subprocess.Popen
        commands = []
        def launch(_command, **kwargs):
            commands.append(_command)
            return real_popen([sys.executable, '-u', '-c', helper], **kwargs)
        worker = Worker(dict(mode='ssh', host='ax-test', bus='/dev/i2c-0',
                             address=0x6a, probe_dir='/root/axeva_fw/bin'))
        with patch('transport.shutil.which', return_value='ssh'), patch(
                'transport.subprocess.Popen', side_effect=launch):
            identity = worker.open()
            self.addCleanup(worker.close)
            sample = worker.sample()
            snapshot = worker.snapshot('/dev/ttyS1', list(range(10, 15))+[30, 31, 32, 33]+list(range(20, 25)))
        self.assertEqual(identity['who_am_i'], 5)
        self.assertEqual(sample['timestamp_count'], 2)
        self.assertEqual(snapshot['positions'], [2048]*14)
        self.assertIn('BatchMode=yes', commands[0])
        self.assertIn('ax-test', commands[0])

    def test_rust_imu_event_is_preserved_and_validated(self):
        event = dict(event='sample', sample=dict(
            timestamp_count=17, temperature_c=26.5,
            raw_acceleration=[10, -20, 4096], raw_angular_velocity=[1, -2, 3],
            acceleration_m_s2=[.0239, -.0479, 9.80665],
            angular_velocity_rad_s=[.00109, -.00218, .00327]))
        sample = sample_from_event(event)
        self.assertEqual(sample['timestamp_count'], 17)
        self.assertEqual(sample['raw_acceleration'], [10, -20, 4096])
        self.assertEqual(sample['frame'], 'sensor')
        self.assertEqual(sample['source'], 'hardware')
        self.assertIsNone(sample['orientation_wxyz'])
        with self.assertRaisesRegex(ValueError, 'unexpected event'):
            sample_from_event(dict(event='complete'))
        with self.assertRaisesRegex(ValueError, 'missing temperature_c'):
            sample_from_event(dict(event='sample', sample={'timestamp_count': 1}))

    def test_servo_probe_snapshot_parsing_accepts_read_only_torque_off_data(self):
        import subprocess
        from unittest.mock import patch
        worker = ProbeWorker()
        worker.binary_dir = Path('/remote/bin')
        result = dict(id=10, ping_status=0, read_status=0, position_raw=2033,
                      inspect=[dict(address='0x28', bytes=[0]), dict(address='0x1F', bytes=[234, 135])])
        completed = subprocess.CompletedProcess([], 0, json.dumps(result), '')
        with patch('worker.os.access', return_value=True), patch(
                'worker.Path.is_file', return_value=True), patch(
                'worker.subprocess.run', return_value=completed) as run:
            servo = worker._read_servo(10, '/dev/ttyS1')
        self.assertEqual(servo['position'], 2033)
        self.assertEqual(servo['offset_bytes'], [234, 135])
        self.assertIn('--read-position', run.call_args.args[0])
        self.assertIn('--inspect', run.call_args.args[0])
        self.assertFalse(any(option in run.call_args.args[0]
                             for option in ('--nudge-steps', '--hold-current', '--release')))

    def test_servo_probe_snapshot_parser_rejects_torque_on(self):
        with self.assertRaisesRegex(ValueError, 'torque is enabled'):
            servo_from_result(10, dict(
                id=10, ping_status=0, read_status=0, position_raw=2033,
                inspect=[dict(address='0x28', bytes=[1])]))


class SessionTests(unittest.TestCase):
    def setUp(self):
        root = PROJECT_ROOT/'tmp'
        root.mkdir(exist_ok=True)
        self.temp = tempfile.TemporaryDirectory(dir=root)
        self.session = Session(Model(DEFAULT_MODEL) if DEFAULT_MODEL.is_file() else None,
                               self.temp.name, demo_enabled=True)
        self.addCleanup(self.temp.cleanup)
        self.addCleanup(self.session.disconnect)

    def wait_job(self):
        deadline = time.monotonic()+8
        while time.monotonic() < deadline:
            job = self.session.state()['job']
            if job and job['state'] != 'running':
                self.assertEqual(job['state'], 'done', job)
                return
            time.sleep(.04)
        self.fail('job timeout')

    def test_mount_reference_truth_uses_specific_force_si_units(self):
        upright, _ = self.session._mount_reference(dict(
            reference='manual', heading=0, rpy_deg=[0., 0.], reference_confirmed=True))
        self.assertAlmostEqual(norm(upright), G, places=10)
        self.assertAlmostEqual(upright[0], 0., places=10)
        self.assertAlmostEqual(upright[1], 0., places=10)
        self.assertAlmostEqual(upright[2], G, places=10)
        tilted, _ = self.session._mount_reference(dict(
            reference='manual', heading=180, rpy_deg=[25., -15.], reference_confirmed=True))
        self.assertAlmostEqual(norm(tilted), G, places=10)

    def test_live_demo_capture_save_disconnect_and_profile_roundtrip(self):
        self.session.connect(dict(mode='demo', device_label='demo-test', metadata={
            'robot_id': 'duck-01', 'imu_id': 'qmi-board-02', 'mounting_revision': 'mount-v3',
            'payload_mass_kg': 1.25, 'condition_label': 'battery-forward'}))
        self.session.capture(dict(kind='gyro'))
        self.wait_job()
        state = self.session.state()
        self.assertTrue(state['profile']['calibrated']['gyro'])
        self.assertGreater(state['diagnostics']['effective_hz'], 40)
        self.assertEqual(len(list(Path(self.temp.name).glob('survey-*.json'))), 1)
        csv = self.session.csv()
        self.assertIn('corrected_wx_rad_s', csv)
        self.assertIn('raw_wx_counts', csv)
        self.assertIn('gyro_bias,stationary,calibration,sensor', csv)
        survey = self.session.export()
        capture = survey['captures']['gyro']
        self.assertEqual(capture['label']['truth']['angular_velocity_rad_s'], [0., 0., 0.])
        self.assertEqual(capture['label']['reference_quality'], 'stationarity_assumed')
        self.assertEqual(survey['metadata']['payload_mass_kg'], 1.25)
        self.assertEqual(capture['seq_end']-capture['seq_start']+1, len(capture['samples']))
        p = state['profile']
        self.session.disconnect()
        self.session.import_profile(p)
        self.assertEqual(self.session.profile, p)
        with self.assertRaisesRegex(ValueError, '另一设备'):
            self.session.connect(dict(mode='demo', device_label='another-device'))

    def test_demo_requires_explicit_development_enablement(self):
        session = Session(None, self.temp.name)
        with self.assertRaisesRegex(ValueError, '--demo'):
            session.connect(dict(mode='demo', device_label='demo-test'))

    def test_servo_snapshot_and_mapping_solver_keep_rust_read_provenance(self):
        ids = list(self.session.model.info()['suggested_ids'])
        zeros = [1600+index*31 for index in range(14)]
        signs = [1 if index % 2 else -1 for index in range(14)]
        second = [zero+sign*round(.25*4096/(2*math.pi))
                  for zero, sign in zip(zeros, signs)]
        third = [zero+sign*round(.12*4096/math.tau) for zero, sign in zip(zeros, signs)]
        snapshots = iter([zeros, second, third, [zeros[0]+100, *zeros[1:]], second])
        class Backend:
            def snapshot(self, port, servo_ids):
                self_outer.assertEqual(port, '/dev/ttyS1')
                self_outer.assertEqual(servo_ids, ids)
                return dict(positions=next(snapshots), torque=[0]*14, ids=servo_ids, port=port,
                            offset_bytes=[[sid, 128] for sid in servo_ids],
                            mouth_torque=0, probe='servo-probe')
        self_outer = self
        self.session.backend = Backend()
        self.session.connected = True
        self.session.config = dict(mode='ssh')
        self.session.profile.update(device_label='ax-test', demo=False)
        self.session.snapshot_servos(dict(ids=ids, port='/dev/ttyS1', angles_rad=[0.]*14))
        self.session.snapshot_servos(dict(ids=ids, port='/dev/ttyS1', angles_rad=[.25]*14))
        result = self.session.solve_servo_zero(dict(ids=ids, reference_confirmed=True))
        self.assertEqual([item['zero'] for item in result['mapping']], zeros)
        self.assertEqual(self.session.profile['quality']['servo_calibration']['source'], 'ssh')
        self.assertEqual(self.session.export()['captures']['servo_calibration'], result)
        self.session.snapshot_servos(dict(ids=ids, port='/dev/ttyS1', pose='C', angles_rad=[.12]*14))
        req = dict(joint=result['mapping'][0]['joint'], port='/dev/ttyS1')
        self.session.capture_servo_endpoint(dict(req, endpoint='min'))
        captured = self.session.capture_servo_endpoint(dict(req, endpoint='max'))
        self.assertAlmostEqual(captured['range_rad'][0], -100*math.tau/4096)
        self.assertAlmostEqual(captured['range_rad'][1], .25, delta=math.pi/4096)

    def test_http_origin_guards_and_static_assets(self):
        server = ThreadingHTTPServer(('127.0.0.1', 0), handler(self.session))
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        base = f'http://127.0.0.1:{server.server_port}'
        for path in ('/', '/app.js', '/model-view.js', '/style.css', '/NOTICE', '/api/state'):
            with urlopen(base+path, timeout=2) as response:
                self.assertEqual(response.status, 200)
        with tempfile.TemporaryDirectory() as directory, patch('server.ARCHIVE_DIR', Path(directory)):
            for route, filename in (('encoder', 'axeva-encoder-ranges.json'), ('imu', 'axera-tools-imu-profile.json')):
                url = base+'/api/archive/'+route
                with self.assertRaises(HTTPError) as error:
                    urlopen(url, timeout=2)
                self.assertEqual(error.exception.code, 404)
                payload = json.dumps({'file': filename}).encode()
                (Path(directory)/filename).write_bytes(payload)
                with urlopen(url, timeout=2) as response:
                    self.assertEqual(response.headers.get_filename(), filename)
                    self.assertEqual(response.read(), payload)
        request = Request(base+'/api/new', data=b'{}', headers={'Content-Type': 'application/json'}, method='POST')
        with self.assertRaises(HTTPError) as error:
            urlopen(request, timeout=2)
        self.assertEqual(error.exception.code, 403)
        request.add_header('Origin', base)
        with urlopen(request, timeout=2) as response:
            self.assertEqual(response.status, 200)
        with urlopen(base+'/api/export/profile', timeout=2) as response:
            self.assertIn('attachment', response.headers['Content-Disposition'])
        if self.session.model:
            mesh = next(iter(self.session.model.assets))
            with urlopen(base+'/api/mesh/'+mesh, timeout=2) as response:
                self.assertGreater(len(response.read()), 84)
        with self.assertRaises(HTTPError):
            urlopen(base+'/api/mesh/not-an-allowed-file', timeout=2)


if __name__ == '__main__':
    unittest.main()
