"""Exercise hand-posed calibration without operating a UART."""
import io
import json
import math
import os
from pathlib import Path
import queue
import tempfile
import time
import unittest
from unittest.mock import MagicMock, patch

from model import DEFAULT_MODEL, Model
from session import Session
from worker import HOLD_IDS, ProbeWorker, servo_from_result


def feedback(count, scan):
    return dict(event='holding', round_complete=True, elapsed_ms=scan*250, round=scan,
                servos=[dict(id=sid, position_raw=count, target_raw=count+2, fault=0, torque=1)
                        for sid in HOLD_IDS])


class PoseHoldTests(unittest.TestCase):
    def setUp(self):
        self.worker = ProbeWorker(servo_calibration=True)
        self.worker.binary_dir = Path('/board/bin')
        self.hold = self.worker.hold
        self.port = '/dev/ttyS1'
        self.offsets = [[0, 0] for _ in HOLD_IDS]

    def fixed_hold(self):
        self.hold.status.update(phase='preparing', run_id='r', supports_axis_release=True, released_ids=[])
        self.hold.child = MagicMock()
        self.hold.child.poll.return_value = None
        read_fd, write_fd = os.pipe()
        self.hold.child.stdin = os.fdopen(write_fd, 'w')
        reader = os.fdopen(read_fd, 'r')
        self.addCleanup(reader.close)
        self.addCleanup(self.hold.child.stdin.close)
        for scan in (1, 2):
            self.hold._round(feedback(1000, scan), self.port, self.offsets)
        return reader

    def test_single_axis_release_keeps_other_targets_and_invalidates_old_round(self):
        reader = self.fixed_hold()
        self.assertEqual(self.hold.measure('r')['torque'], [1]*14)
        state = self.hold.release_axis(11, 'r')
        self.assertEqual(reader.readline(), 'R11\n')
        self.assertEqual(state['phase'], 'partial_releasing')
        self.assertEqual(state['released_ids'], [])
        self.hold.release_axis(11, 'r')  # Retries must not enqueue a second command.
        with self.assertRaises(ValueError):
            self.hold.release_axis(10, 'r')
        self.hold._round(feedback(1000, 3), self.port, self.offsets)
        for capture in [self.hold.freeze, self.hold.measure]:
            with self.assertRaises(ValueError):
                capture('r')
        for bad_ack in [dict(id=11, torque_off_confirmed=False), dict(id=10, torque_off_confirmed=True)]:
            with self.assertRaises(ValueError):
                self.hold._axis_released(bad_ack)
        self.hold._axis_released(dict(id=11, torque_off_confirmed=True))
        self.assertEqual(self.hold.state()['released_ids'], [11])
        self.hold.release_axis(11, 'r')  # Already confirmed.
        for scan, raw in [(4, 0x8010), (5, 0x8002), (6, 0x8003)]:
            event = feedback(1000, scan)
            event['servos'].pop(1)
            event['free_servos'] = [dict(id=11, position_raw=raw, position_signed=-(raw & 32767),
                                         torque=0, fault=0)]
            self.hold._round(event, self.port, self.offsets)
            self.assertFalse(self.hold.state()['ready'])
            self.assertEqual(self.hold.state()['measure_ready'], scan == 6)
        measured = self.hold.measure('r')
        self.assertEqual(measured['positions_raw'][1], 0x8003)
        self.assertEqual(measured['positions'][1], -3)
        self.assertEqual(measured['torque'], [int(sid != 11) for sid in HOLD_IDS])
        self.assertEqual(measured['ids'], HOLD_IDS)
        self.assertEqual(measured['offset_bytes'], self.offsets)
        with self.assertRaises(ValueError):
            self.hold.freeze('r')
        event['free_servos'][0]['torque'] = 1
        with self.assertRaises(ValueError):
            self.hold._round(event, self.port, self.offsets)
        event['free_servos'][0]['torque'] = 0
        event['servos'][0]['fault'] = 2
        with self.assertRaises(ValueError):
            self.hold._round(event, self.port, self.offsets)
        self.hold.release_axis(10, 'r')
        self.assertEqual(reader.readline(), 'R10\n')
        self.assertEqual(self.hold.release()['phase'], 'releasing')
        self.hold.child.terminate.assert_called_once()
        self.hold._axis_released(dict(id=10, torque_off_confirmed=True))
        self.assertEqual(self.hold.state()['phase'], 'releasing')
        with self.assertRaises(ValueError):
            self.hold.release_axis(12, 'r')

    def test_old_probe_stale_run_invalid_id_and_delayed_feedback_never_issue_command(self):
        self.fixed_hold()
        self.hold.status['supports_axis_release'] = False
        with self.assertRaisesRegex(ValueError, '不支持'):
            self.hold.release_axis(11, 'r')
        self.hold.status['supports_axis_release'] = True
        for sid, token in [(11, 'old'), (True, 'r'), (34, 'r'), ('11', 'r')]:
            with self.assertRaises(ValueError):
                self.hold.release_axis(sid, token)
        self.hold.last_round -= 3
        with self.assertRaises(ValueError):
            self.hold.release_axis(11, 'r')
        with self.assertRaises(ValueError):
            self.hold.measure('r')
        self.assertIsNone(self.hold.state().get('pending_release_id'))
        self.hold.child.terminate.assert_not_called()

    def release_for_rehold(self, reader, sid, command='R'):
        self.hold.release_axis(sid, 'r')
        self.assertEqual(reader.readline(), f'{command}{sid}\n')
        self.hold._axis_released(dict(id=sid, torque_off_confirmed=True))
        return self.hold.state()['release_tokens'][str(sid)]

    def mixed_recall_fixture(self):
        reader = self.fixed_hold()
        self.hold.status.update(supports_axis_rehold=True, supports_live_recall=True)
        self.release_for_rehold(reader, 11)
        self.offsets[1] = [0x12, 0x34]
        for scan in (3, 4):
            event = feedback(1000, scan)
            row = event['servos'].pop(1)
            event['free_servos'] = [dict(row, torque=0, position_signed=-15, position_raw=0x800f)]
            self.hold._round(event, self.port, self.offsets)
        self.worker.latest = dict(acceleration_m_s2=[0, 0, 9.81], angular_velocity_rad_s=[0, 0, 0])
        self.worker.last_imu_time = time.monotonic()
        req = dict(confirmed=True, pose='B', sample_id='sample-B', target_source='three_pose',
                   positions=[4400, -15]+[1200]*12, offset_bytes=self.offsets, ids=HOLD_IDS,
                   port=self.port, run_id='r', release_tokens=self.hold.state()['release_tokens'])
        return reader, req

    def test_live_recall_masks_stale_rounds_and_waits_for_two_new_target_scans(self):
        reader, req = self.mixed_recall_fixture()
        state = self.hold.recall_live(req)
        self.assertEqual(state['phase'], 'recall_preparing')
        self.assertEqual(state['target_sample_id'], 'sample-B')
        expected = [4400, 0x800f] + [1200]*12
        stream = reader.readline()
        words = expected+[0, 0x3412]+[0]*12
        self.assertEqual(stream, 'P'+''.join(f'{word:04x}' for word in words)+'\n')
        self.assertIsNone(self.hold.recall_reference)
        self.hold._round(feedback(1000, 5), self.port, self.offsets)
        self.assertEqual(self.hold.state()['phase'], 'recall_preparing')
        with self.assertRaises(ValueError):
            self.hold.recall_live(req)
        for bad in [dict(rearmed_ids=[]), dict(positions_raw=[1000]*14)]:
            ack = dict(event='recall_started', rearmed_ids=[11], positions_raw=expected)
            with self.assertRaises(ValueError):
                self.hold._live_recall_event(dict(ack, **bad))
        self.hold._live_recall_event(ack)
        self.assertEqual(self.hold.state()['phase'], 'returning')
        self.assertEqual(self.hold.state()['released_ids'], [])
        self.assertEqual(self.hold.state()['release_tokens'], {})
        self.hold._round(feedback(1000, 6), self.port, self.offsets)
        with self.assertRaises(ValueError):
            self.hold.freeze('r')
        self.hold._live_recall_event(dict(event='recall_arrived', positions_raw=expected))
        for scan in (7, 8):
            event = feedback(0, scan)
            for row, target in zip(event['servos'], expected):
                row.update(target_raw=target, position_raw=target+6)
            self.hold._round(event, self.port, self.offsets)
            self.assertEqual(self.hold.state()['phase'], 'holding' if scan == 8 else 'recall_settling')
        self.assertEqual(self.hold.freeze('r')['positions'][:2], [4406,-21])

    def test_full_hold_can_chain_targets_without_toggling_torque(self):
        reader = self.fixed_hold()
        self.hold.status.update(supports_live_recall=True, supports_full_hold_recall=True, release_tokens={})
        self.hold._round(feedback(1000, 3), self.port, self.offsets)
        for pose, target in [('A', 4500), ('B', -17), ('C', 2222)]:
            token = self.hold.state()['hold_token']
            request = dict(confirmed=True, pose=pose, sample_id='sample-'+pose, target_source='three_pose',
                           positions=[target]*14, offset_bytes=self.offsets, ids=HOLD_IDS, port=self.port,
                           run_id='r', release_tokens={}, hold_token=token)
            self.assertEqual(self.hold.recall_live(request)['phase'], 'recall_preparing')
            goal = target if target >= 0 else 0x8000 | -target
            self.assertEqual(reader.readline(), 'P'+f'{goal:04x}'*14+'0000'*14+'\n')
            self.hold._live_recall_event(dict(event='recall_started', positions_raw=[goal]*14, rearmed_ids=[]))
            self.hold._live_recall_event(dict(event='recall_arrived', positions_raw=[goal]*14))
            for scan in (4, 5):
                sample = feedback(goal, scan)
                for row in sample['servos']:
                    row['target_raw'] = goal
                self.hold._round(sample, self.port, self.offsets)
                if scan == 4:
                    with self.assertRaises(ValueError):
                        self.hold.recall_live(request)
            self.assertEqual(self.hold.freeze('r')['torque'], [1]*14)
            self.assertNotEqual(self.hold.state()['hold_token'], token)
            with self.assertRaises(ValueError):
                self.hold.recall_live(request)
        self.hold.child.terminate.assert_not_called()

    def test_live_recall_rejects_stale_geometry_and_tokens_before_writing(self):
        reader, req = self.mixed_recall_fixture()
        for bad in [dict(ids=[True]+HOLD_IDS[1:]), dict(ids=list(map(float, HOLD_IDS))), dict(port='/dev/ttyS3'),
                    dict(confirmed=1), dict(release_tokens={}), dict(release_tokens={'11':'old'}),
                    dict(sample_id=''), dict(run_id='other'), dict(offset_bytes=[[0,0]]*14),
                    dict(target_source='wrong'), dict(positions=[32768]*14)]:
            with self.assertRaises(ValueError):
                self.hold.recall_live(dict(req, **bad))
        self.hold.status['supports_live_recall'] = False
        with self.assertRaises(ValueError):
            self.hold.recall_live(req)
        self.hold.status['supports_live_recall'] = True
        self.assertEqual(self.hold.state()['phase'], 'partial')
        self.worker.last_imu_time = time.monotonic()
        self.release_for_rehold(reader, 12)
        token = self.hold.state()['release_tokens']['12']
        self.hold.rehold_axis(12, 'r', token, True)
        self.assertEqual(reader.readline(), 'H12\n')
        self.hold._axis_rehold_result(dict(event='axis_reheld', id=12, torque_on_confirmed=True, position_raw=1000))
        self.assertEqual(self.hold.state()['released_ids'], [11])
        self.assertNotEqual(self.hold.state()['release_tokens'], req['release_tokens'])

    def test_normal_recall_checks_freshness_and_releases_on_tilt(self):
        self.worker.servo_calibration = False
        self.addCleanup(self.hold.stop.set)
        _, req = self.mixed_recall_fixture()
        req['positions'] = [1200]*14
        self.worker.last_imu_time -= 2
        with self.assertRaisesRegex(ValueError, 'IMU'):
            self.hold.recall_live(req)
        self.worker.last_imu_time = time.monotonic()
        self.hold.recall_live(req)
        self.hold.check_recall_imu(dict(acceleration_m_s2=[9.81, 0, 0], angular_velocity_rad_s=[0,0,0]))
        self.assertEqual(self.hold.state()['phase'], 'releasing')
        self.hold.child.terminate.assert_called_once()
        expected = [1200]*14
        self.hold._live_recall_event(dict(event='recall_started', positions_raw=expected, rearmed_ids=[11]))
        self.assertEqual(self.hold.state()['phase'], 'releasing')

    def test_rehold_rejects_stale_confirmations_and_requires_new_scans(self):
        reader = self.fixed_hold()
        self.hold.status.update(supports_axis_rehold=True, target_pose='A')
        first = self.release_for_rehold(reader, 11)
        old_status = self.hold.state()
        for sid, run, token, confirmed in [(11, 'old', first, True), (11, 'r', first, False),
                                           (11, 'r', '', True), (10, 'r', first, True)]:
            with self.assertRaises(ValueError):
                self.hold.rehold_axis(sid, run, token, confirmed)
        self.hold.status['supports_axis_rehold'] = False
        with self.assertRaisesRegex(ValueError, '不支持'):
            self.hold.rehold_axis(11, 'r', first, True)
        self.hold.status['supports_axis_rehold'] = True
        self.assertEqual(self.hold.rehold_axis(11, 'r', first, True)['phase'], 'partial_reholding')
        self.assertEqual(reader.readline(), 'H11\n')
        self.assertEqual(self.hold.rehold_axis(11, 'r', first, True)['pending_rehold_id'], 11)
        with self.assertRaises(ValueError):
            self.hold.release_axis(12, 'r')
        with self.assertRaises(ValueError):
            self.hold.measure('r')
        self.hold._axis_rehold_result(dict(event='axis_rehold_rejected', id=11, reason='outside range'))
        rejected = self.hold.state()
        self.assertEqual(rejected['phase'], 'partial')
        self.assertIn('outside range', rejected['rehold_error'])
        second = rejected['release_tokens']['11']
        self.assertNotEqual(second, first)
        self.assertEqual(old_status['release_tokens']['11'], first)
        with self.assertRaises(ValueError):
            self.hold.rehold_axis(11, 'r', first, True)
        self.hold.rehold_axis(11, 'r', second, True)
        self.assertEqual(reader.readline(), 'H11\n')
        for bad in [dict(id=10), dict(torque_on_confirmed=False), dict(position_raw=0x10000)]:
            ack = dict(event='axis_reheld', id=11, position_raw=1200, torque_on_confirmed=True)
            with self.assertRaises(ValueError):
                self.hold._axis_rehold_result(dict(ack, **bad))
        self.hold._axis_rehold_result(ack)
        self.assertNotIn('target_pose', self.hold.state())
        self.assertFalse(self.hold.state()['ready'])
        self.assertEqual(self.hold.state()['released_ids'], [])
        self.assertEqual(self.hold.state()['release_tokens'], {})
        self.assertEqual(self.hold.state()['last_reheld'], dict(id=11, position_raw=1200))
        for scan in (3, 4):
            event = feedback(1000, scan)
            event['servos'][1].update(position_raw=1200, target_raw=1200)
            self.hold._round(event, self.port, self.offsets)
            self.assertEqual(self.hold.state()['ready'], scan == 4)
        self.assertEqual(self.hold.freeze('r')['positions'][1], 1200)
        self.release_for_rehold(reader, 11)
        with self.assertRaises(ValueError):
            self.hold.rehold_axis(11, 'r', second, True)

    def test_all_free_session_supports_rehold_and_full_release_preempts_pending_command(self):
        reader = self.fixed_hold()
        self.hold.status['supports_axis_rehold'] = True
        for sid in HOLD_IDS:
            token = self.release_for_rehold(reader, sid, 'F' if sid == HOLD_IDS[-1] else 'R')
        self.assertEqual(self.hold.state()['phase'], 'partial')
        self.assertEqual(self.hold.state()['released_ids'], HOLD_IDS)
        for scan in (3, 4):
            event = feedback(1000, scan)
            event['free_servos'] = [dict(row, position_signed=1000, torque=0) for row in event['servos']]
            event['servos'] = []
            self.hold._round(event, self.port, self.offsets)
        self.assertEqual(self.hold.measure('r')['torque'], [0]*14)
        self.hold.rehold_axis(sid, 'r', token, True)
        self.assertEqual(reader.readline(), f'H{sid}\n')
        self.assertEqual(self.hold.release()['phase'], 'releasing')
        self.hold.child.terminate.assert_called_once()
        self.hold._axis_rehold_result(dict(event='axis_reheld', id=sid, position_raw=1000,
                                           torque_on_confirmed=True))
        self.assertEqual(self.hold.state()['phase'], 'releasing')
        with self.assertRaises(ValueError):
            self.hold.measure('r')

    def test_rehold_api_requires_target_token_confirmation_and_idle_operation(self):
        with tempfile.TemporaryDirectory() as root:
            session = Session(Model(DEFAULT_MODEL), root)
            session.backend = MagicMock()
            session.config = dict(mode='ssh')
            session.connected = True
            req = dict(id=11, run_id='r', confirmed=True, release_token='u')
            for invalid in [dict(confirmed=1), dict(release_token=None), dict(id=None), dict(run_id='')]:
                with self.assertRaises(ValueError):
                    session.control_pose_hold('rehold', dict(req, **invalid))
            with session.operation:
                with self.assertRaises(ValueError):
                    session.control_pose_hold('rehold', req)
            session.backend.request.assert_not_called()
            session.control_pose_hold('rehold', req)
            session.backend.request.assert_called_once_with('hold-rehold-axis', **req)

    def test_thread_consumes_confirmed_single_release_and_terminal_cleanup(self):
        stream = queue.Queue()
        child = MagicMock()
        child.stdout.__iter__.side_effect = lambda: iter(stream.get, None)
        child.poll.return_value = None
        read_fd, write_fd = os.pipe()
        child.stdin = os.fdopen(write_fd, 'w')
        with os.fdopen(read_fd, 'r') as reader, patch('worker.servo_bus_lock'), \
                patch('worker.subprocess.Popen', return_value=child), \
                patch.object(self.worker, '_read_servo', return_value=dict(offset_bytes=[0, 0])):
            run_id = self.hold.start(self.port, HOLD_IDS)['run_id']
            try:
                stream.put(json.dumps(dict(event='captured', supports_axis_release=True)))
                stream.put(json.dumps(feedback(1000, 1)))
                stream.put(json.dumps(feedback(1000, 2)))
                def wait_until(check):
                    deadline = time.monotonic()+2
                    while time.monotonic() < deadline:
                        if check(self.hold.state()):
                            return
                        time.sleep(.005)
                    self.fail(f'feedback timeout: {self.hold.state()}')
                wait_until(lambda s: s['phase'] == 'holding' and s['ready'])
                self.hold.release_axis(10, run_id)
                self.assertEqual(reader.readline(), 'R10\n')
                stream.put(json.dumps(dict(event='axis_released', id=10, torque_off_confirmed=True)))
                for scan in (3, 4):
                    event = feedback(1000, scan)
                    released = event['servos'].pop(0)
                    event['free_servos'] = [dict(released, torque=0, position_signed=1000)]
                    stream.put(json.dumps(event))
                wait_until(lambda s: s['phase'] == 'partial' and s['measure_ready'])
                self.assertEqual(self.hold.measure(run_id)['torque'], [0] + [1]*13)
                self.assertEqual(self.hold.release()['phase'], 'releasing')
                child.terminate.assert_called_once()
                stream.put(json.dumps(dict(event='released', torque_off_confirmed=True)))
            finally:
                stream.put(None)
                self.hold.thread.join(2)
            self.assertEqual(self.hold.state()['phase'], 'released')

    def test_release_api_routes_by_id_and_remains_available_during_capture(self):
        with tempfile.TemporaryDirectory() as root:
            session = Session(Model(DEFAULT_MODEL), root)
            session.backend = MagicMock()
            session.config = dict(mode='ssh')
            session.connected = True
            with session.operation:
                session.control_pose_hold('release', dict(id=11, run_id='r'))
                session.backend.request.assert_called_once_with('hold-release-axis', id=11, run_id='r')
                session.backend.request.reset_mock()
                for req in [dict(id=''), dict(id=11), dict(id=34, run_id='r'), dict(id=True, run_id='r')]:
                    with self.assertRaises(ValueError):
                        session.control_pose_hold('release', req)
                session.backend.request.assert_not_called()
                session.control_pose_hold('release', {})
                session.backend.request.assert_called_once_with('hold-release')
            self.fixed_hold()
            bad = self.hold.freeze('r')
            bad['torque'] = [0] + [1]*13
            session.backend.request.return_value = bad
            with self.assertRaisesRegex(ValueError, '全部保持'):
                session.control_pose_hold('freeze', dict(pose='A', run_id='r'))
            self.assertFalse(session.captures.get('hold_drafts'))

    def test_signed_unpowered_snapshot_is_opt_in_and_preserves_original_wire(self):
        def fixture(sid, port, read_position=True, *, allow_signed=False):
            raw = 0x8002 if sid == 11 else 2050
            result = dict(id=sid, ping_status=0, read_status=0, position_raw=raw,
                          inspect=[dict(address='0x28', bytes=[0]), dict(address='0x1F', bytes=[0, 0])])
            return servo_from_result(sid, result, read_position, allow_signed=allow_signed)
        req = dict(ids=HOLD_IDS, port=self.port)
        with patch('worker.servo_bus_lock'), patch.object(self.worker, '_read_servo', side_effect=fixture):
            with self.assertRaisesRegex(ValueError, 'outside'):
                self.worker.snapshot(req)
            snapshot = self.worker.snapshot(dict(req, allow_signed=True))
        self.assertEqual(snapshot['positions_raw'][1], 0x8002)
        self.assertEqual(snapshot['positions'][1], -2)
        self.assertEqual(snapshot['torque'], [0]*14)
        self.assertEqual(snapshot['mouth_torque'], 0)

    def test_powered_round_crosses_signed_zero_and_recall_encodes_once(self):
        self.hold.status.update(run_id='r', phase='preparing')
        for scan, raw in enumerate([0x803c, 0x803c], 1):
            self.hold._round(feedback(raw, scan), self.port, self.offsets)
        saved = self.hold.freeze('r')
        self.assertEqual(saved['positions'], [-60]*14)
        self.assertEqual(saved['positions_raw'], [0x803c]*14)
        self.worker.latest = dict(acceleration_m_s2=[0, 0, 9.81], angular_velocity_rad_s=[0, 0, 0])
        self.worker.last_imu_time = time.monotonic()
        child = MagicMock()
        child.stdout = io.StringIO('{"event":"released","torque_off_confirmed":true}\n')
        with patch('worker.servo_bus_lock'), patch('worker.subprocess.Popen', return_value=child) as spawn, \
                patch.object(self.worker, '_read_servo', return_value=dict(offset_bytes=[0, 0])) as read:
            self.hold.start(self.port, HOLD_IDS, pose='A', positions=saved['positions'], offset_bytes=self.offsets)
            self.hold.thread.join(2)
            self.assertEqual(spawn.call_args.args[0][-2:], ['--hold-recall-positions', ','.join(['32828']*14)])
            self.assertTrue(read.call_args_list[0].kwargs['allow_signed'])

    def test_process_uses_native_hold_and_requires_release_readback(self):
        for confirmed in (True, False):
            child = MagicMock()
            events = [feedback(2045, 1), feedback(2045, 2),
                      dict(event='released', torque_off_confirmed=confirmed)]
            child.stdout = io.StringIO(''.join(json.dumps(row)+'\n' for row in events))
            with patch('worker.servo_bus_lock'), patch('worker.subprocess.Popen', return_value=child) as spawn, \
                    patch.object(self.worker, '_read_servo', return_value=dict(offset_bytes=[0, 0])) as read:
                self.hold.start(self.port, HOLD_IDS)
                self.hold.thread.join(2)
                self.assertEqual(read.call_args_list[-1].args, (34, self.port))
                self.assertEqual(spawn.call_args.args[0][-5:],
                                 ['--hold-current', ','.join(map(str, HOLD_IDS)), '--hold-supervised', '--hold-encoder-review', '--hold-calibration-multiturn'])
                self.assertEqual(self.hold.state()['phase'], 'released' if confirmed else 'unconfirmed')
                with self.assertRaises(ValueError):
                    self.hold.freeze(self.hold.status['run_id'])

    def test_dedicated_calibration_binary_is_selected_when_installed(self):
        with tempfile.TemporaryDirectory() as folder:
            self.worker.binary_dir = Path(folder)
            dedicated = Path(folder)/'workbench'/'servo-probe'
            dedicated.parent.mkdir()
            dedicated.touch()
            child = MagicMock()
            child.stdout = io.StringIO('')
            with patch('worker.servo_bus_lock'), patch('worker.subprocess.Popen', return_value=child) as spawn, \
                    patch.object(self.worker, '_read_servo', return_value=dict(offset_bytes=[0, 0])):
                self.hold.start(self.port, HOLD_IDS)
                self.hold.thread.join(2)
                self.assertEqual(spawn.call_args.args[0][0], str(dedicated))

    def test_freeze_needs_two_fresh_stable_complete_valid_rounds(self):
        self.hold.status.update(run_id='first', phase='preparing')
        for i, count in enumerate([2048, 2058, 2059], 1):
            self.hold._round(feedback(count, i), self.port, self.offsets)
            self.assertEqual(self.hold.state()['ready'], i == 3)
        sample = self.hold.freeze('first')
        self.assertEqual(sample['positions'], [2059]*14)
        with self.assertRaises(ValueError):
            self.hold.freeze('other')
        self.hold.last_round -= 3
        with self.assertRaises(ValueError):
            self.hold.freeze('first')
        self.hold._round(dict(feedback(2059, 4), round_complete=False), self.port, self.offsets)
        self.assertFalse(self.hold.state()['ready'])
        event = feedback(2059, 5)
        event['servos'][-1]['fault'] = 2
        with self.assertRaises(ValueError):
            self.hold._round(event, self.port, self.offsets)

    def test_review_requires_two_wholly_new_stable_rounds_before_freezing(self):
        self.hold.status.update(run_id='r', phase='preparing')
        for i in (1, 2):
            self.hold._round(feedback(2048, i), self.port, self.offsets)
        self.hold.freeze('r')
        self.hold._review(dict(event='encoder_review_started', id=14))
        with self.assertRaises(ValueError):
            self.hold.freeze('r')
        self.hold._review(dict(event='encoder_review_recovered', id=14, review_index=1))
        for scan in (3, 4, 5):
            self.hold._round(feedback(2048, scan), self.port, self.offsets)
            self.assertEqual(self.hold.state()['ready'], scan==5)
        self.assertEqual(self.hold.state()['reviews'], 1)
        self.assertEqual(self.hold.freeze('r')['round'], 5)
        self.hold._review(dict(event='encoder_review_rejected', id=14))
        self.assertEqual(self.hold.state()['phase'], 'releasing')
        with self.assertRaises(ValueError):
            self.hold.freeze('r')

    def test_recall_uses_selected_frozen_or_paired_sample_and_keeps_records(self):
        with tempfile.TemporaryDirectory() as root:
            s = Session(Model(DEFAULT_MODEL), root)
            s.connected = True
            s.backend = MagicMock()
            s.config = dict(host='board', mode='ssh', device_label='test')
            for pose, count in [('A', 1900), ('B', 2111)]:
                self.hold.status.update(run_id=pose, phase='preparing')
                for scan in (1, 2, 3):
                    self.hold._round(feedback(count, scan), self.port, self.offsets)
                s.backend.request.return_value = self.hold.freeze(pose)
                token = s.control_pose_hold('freeze', dict(pose=pose, run_id=pose))['sample_id']
                if pose == 'A':
                    s.snapshot_servos(dict(pose=pose, ids=HOLD_IDS, angles_rad=[0.]*14, hold_sample_id=token))
                request = dict(pose=pose, supported=True, sample_id=token)
                original = json.dumps(s.captures)
                for invalid in [dict(sample_id='stale'), dict(supported=False), dict(pose='C'), dict(port='/dev/ttyS2')]:
                    with self.assertRaises(ValueError):
                        s.control_pose_hold('recall', dict(request, **invalid))
                s.control_pose_hold('recall', request)
                s.backend.request.assert_called_with('hold-recall', port=self.port, ids=HOLD_IDS, pose=pose,
                                                     positions=[count]*14, offset_bytes=self.offsets)
                s.control_pose_hold('recall', dict(request, run_id='held', hold_token='fresh',
                                                   release_tokens={}, rearm_released=False))
                s.backend.request.assert_called_with('hold-recall-live', port=self.port, ids=HOLD_IDS, pose=pose,
                                                     positions=[count]*14, offset_bytes=self.offsets, hold_token='fresh',
                                                     run_id='held', release_tokens={}, confirmed=True,
                                                     sample_id=token, target_source='legacy')
                self.assertEqual(json.dumps(s.captures), original)
            self.assertEqual(set(s.state()['recall_targets']), {'A', 'B'})
            s.config['host'] = 'other-board'
            self.assertEqual(s.state()['recall_targets'], {})

    def test_imu_absent_on_connect_keeps_calibration_rpc_alive(self):
        with tempfile.TemporaryDirectory() as folder:
            servo = Path(folder)/'servo-probe'
            servo.touch(mode=0o700)
            config = dict(binary_dir=folder)
            with self.assertRaisesRegex(ValueError, 'imu-probe'):
                ProbeWorker().connect(config)
            self.assertIsNone(self.worker.connect(config))
            self.assertTrue(self.worker.connected)
            with patch.object(self.hold, 'heartbeat') as pulse:
                status = self.worker.sample()
                pulse.assert_called_once()
            self.assertIn('imu-probe', status['imu_error'])
            self.assertNotIn('timestamp_count', status)
            self.worker.close()
            self.assertFalse(self.worker.connected)

    def test_calibration_imu_stream_recovers_after_timeout(self):
        self.worker.imu = MagicMock()
        sample = dict(timestamp_count=17, temperature_c=20., raw_acceleration=[0]*3,
                      raw_angular_velocity=[0]*3, acceleration_m_s2=[0., 0., 9.8],
                      angular_velocity_rad_s=[0.]*3)
        def events():
            yield TimeoutError('paused')
            self.assertEqual(self.worker.stream_error, 'paused')
            yield dict(event='sample', sample=sample, elapsed_us=3000)
            self.assertEqual(self.worker.stream_error, '')
            self.assertEqual(self.worker.latest['timestamp_count'], 17)
            yield ConnectionError('sensor offline')
        with patch.object(self.worker, '_read_imu_event', side_effect=events()):
            self.worker._stream()
        self.assertEqual(self.worker.stream_error, 'sensor offline')
        self.assertFalse(self.hold.stop.is_set())

    def test_imu_outage_preserves_servo_status_and_only_records_real_samples(self):
        with tempfile.TemporaryDirectory() as folder:
            session = Session(None, folder, servo_calibration=True)
            session.connected = True
            session.config = dict(mode='ssh')
            session.backend = MagicMock()
            def sample():
                yield dict(imu_error='I2C offline', pose_hold=dict(phase='partial'))
                self.assertTrue(session.connected)
                self.assertEqual(session.pose_hold['phase'], 'partial')
                self.assertEqual(session.imu_error, 'I2C offline')
                self.assertEqual(session.sequence, 0)
                with self.assertRaisesRegex(ValueError, 'I2C'):
                    session.capture(dict(kind='gyro'))
                yield dict(timestamp_count=1, acceleration_m_s2=[0, 0, 9.8], angular_velocity_rad_s=[0]*3,
                           raw_acceleration=[0]*3, raw_angular_velocity=[0]*3, temperature_c=20,
                           pose_hold=dict(phase='holding'))
                self.assertEqual(session.sequence, 1)
                self.assertEqual(session.imu_error, '')
                raise ConnectionError('control link lost')
            session.backend.sample.side_effect = sample()
            session._sample_loop()
            self.assertFalse(session.connected)
            self.assertEqual(session.error, 'control link lost')
            session.backend.close.assert_called_once()

    def test_default_worker_enforces_imu_and_uses_single_turn_probe(self):
        worker = ProbeWorker()
        worker.binary_dir = self.worker.binary_dir
        self.assertFalse(worker.servo_calibration)
        worker.latest = dict(acceleration_m_s2=[0, 0, 9.81], angular_velocity_rad_s=[1, 0, 0])
        with patch('worker.servo_bus_lock'), patch.object(worker, '_read_servo', return_value=dict(offset_bytes=[0, 0])) as read, \
                patch('worker.subprocess.Popen') as spawn:
            for gyro, should_start in ((1., False), (0., True)):
                worker.latest['angular_velocity_rad_s'][0] = gyro
                worker.last_imu_time = time.monotonic()
                spawn.return_value.stdout = io.StringIO('')
                worker.hold.start(self.port, HOLD_IDS, pose='B', positions=[1200]*14, offset_bytes=self.offsets)
                worker.hold.thread.join(2)
                if should_start:
                    self.assertNotIn('--hold-calibration-multiturn', spawn.call_args.args[0])
                else:
                    spawn.assert_not_called()
                    self.assertIn('IMU', worker.hold.state()['error'])
            self.assertFalse(read.call_args_list[0].kwargs['allow_signed'])

    def test_calibration_recall_and_manual_adjustments_ignore_chassis_motion(self):
        self.addCleanup(self.hold.stop.set)
        _, request = self.mixed_recall_fixture()
        self.worker.latest = dict(acceleration_m_s2=[16., 0., 0.], angular_velocity_rad_s=[1.2, 0., 0.])
        self.worker.last_imu_time = 0.
        self.hold.recall_live(request)
        for phase in ('recall_preparing', 'returning', 'holding', 'partial'):
            self.hold.status['phase'] = phase
            self.hold.check_recall_imu(self.worker.latest)
            self.assertEqual(self.hold.state()['phase'], phase)
        self.hold.child.terminate.assert_not_called()

    def test_recall_rejects_offset_change_before_launch(self):
        with patch('worker.servo_bus_lock'), patch('worker.subprocess.Popen') as spawn, \
                patch.object(self.worker, '_read_servo', return_value=dict(offset_bytes=[1, 0])):
            self.hold.start(self.port, HOLD_IDS, pose='A', positions=[1900]*14, offset_bytes=self.offsets)
            self.hold.thread.join(2)
            spawn.assert_not_called()
            self.assertIn('偏移', self.hold.state()['error'])

    def test_feedback_remains_available_after_sixty_seconds(self):
        self.hold.status.update(run_id='same', phase='preparing')
        for scan in [239, 240, 241, 7200]:
            self.hold._round(feedback(2048, scan), self.port, self.offsets)
        sample = self.hold.freeze('same')
        self.assertEqual(sample['elapsed_ms'], 1800000)
        self.assertEqual(self.hold.state()['phase'], 'holding')

    def test_release_during_preflight_does_not_launch_probe(self):
        def cancel(*args, **kwargs):
            self.hold.release()
            return dict(offset_bytes=[0, 0])
        with patch('worker.servo_bus_lock'), patch('worker.subprocess.Popen') as spawn, \
                patch.object(self.worker, '_read_servo', side_effect=cancel):
            self.hold.start(self.port, HOLD_IDS)
            self.hold.thread.join(2)
            spawn.assert_not_called()
            self.assertEqual(self.hold.state()['phase'], 'cancelled')

    def test_release_signals_only_owned_process_and_waits_for_confirmation(self):
        self.hold.child = MagicMock()
        self.hold.child.poll.return_value = None
        self.hold.status = dict(phase='holding', ready=True, run_id='r')
        self.assertEqual(self.hold.release()['phase'], 'releasing')
        self.hold.child.terminate.assert_called_once()
        with self.assertRaises(ValueError):
            self.hold.freeze('r')

    def test_frozen_feedback_can_be_paired_after_release_and_verified(self):
        with tempfile.TemporaryDirectory() as root:
            session = Session(Model(DEFAULT_MODEL), root)
            session.connected = True
            session.config = dict(host='board', mode='ssh', device_label='test')
            session.profile.update(device_label='test')
            session.backend = MagicMock()
            with self.assertRaises(ValueError):
                session.control_pose_hold('start', {})
            for pose, angle in [('A', 0), ('B', .25), ('C', .12)]:
                count = 2048 + round(angle*4096/math.tau)
                self.hold.status.update(run_id=pose, phase='preparing')
                self.hold._round(feedback(count, 1), self.port, self.offsets)
                self.hold._round(feedback(count, 2), self.port, self.offsets)
                session.backend.request.return_value = self.hold.freeze(pose)
                frozen = session.control_pose_hold('freeze', dict(run_id=pose, pose=pose))
                session.pose_hold = dict(phase='released')
                req = dict(pose=pose, ids=HOLD_IDS, angles_rad=[angle]*14)
                with self.assertRaises(ValueError):
                    session.snapshot_servos(dict(req, hold_sample_id='stale'))
                paired = session.snapshot_servos(dict(req, hold_sample_id=frozen['sample_id']))
                self.assertEqual(paired['snapshot']['positions'], [count]*14)
                self.assertEqual(paired['source'], 'servo-probe/holding')
                if pose == 'B':
                    result = session.solve_servo_zero(dict(ids=HOLD_IDS, reference_confirmed=True))
                    self.assertEqual([j['zero'] for j in result['mapping']], [2048]*14)
            self.assertTrue(paired['verification']['passed'])
            session.backend.snapshot.assert_not_called()
