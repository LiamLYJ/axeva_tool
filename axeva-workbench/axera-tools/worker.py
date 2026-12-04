#!/usr/bin/env python3
"""Memory-only RPC bridge to the AX Linux IMU and servo probe binaries."""
import argparse
import json
import math
import os
from pathlib import Path
import select
import subprocess
import sys
import threading
import time
import uuid
from contextlib import contextmanager

SAMPLE_LIMIT = 1_000_000_000
SAMPLE_HZ = 50
HOLD_IDS = [10, 11, 12, 13, 14, 30, 31, 32, 33, 20, 21, 22, 23, 24]


def signed_position(raw):
    """HD-1910 position feedback uses bit 15 for the sign."""
    if type(raw) is not int or not 0 <= raw <= 0xffff:
        raise ValueError('舵机反馈缺少有效的 16 位位置')
    return -(raw & 0x7fff) if raw & 0x8000 else raw


def recall_words(positions):
    if (not isinstance(positions, list) or len(positions) != len(HOLD_IDS)
            or any(type(p) is not int or not -32767 <= p <= 32767 for p in positions)):
        raise ValueError('目标姿态缺少完整编码器记录')
    return [(0x8000 | -p) if p < 0 else p for p in positions]


@contextmanager
def servo_bus_lock():
    import fcntl
    path = Path('/root/axeva_fw/tmp/standing/stand.lock')
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a+') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError('舵机串口正由保持或站立程序使用') from error
        yield lock


class PoseHold:
    """One supervised board-side current-position hold, independent of UI polling."""
    def __init__(self, worker):
        self.worker = worker
        self.lock = threading.RLock()
        self.thread = self.child = None
        self.stop = threading.Event()
        self.status = dict(phase='idle')
        self.latest = None
        self.last_round = 0.
        self.last_pulse = None
        self.recall_reference = None
        self.live_recall_stage = self.live_recall_words = None
        self.skip_review_round = False

    def start(self, port, ids, *, pose=None, positions=None, offset_bytes=None):
        with self.lock:
            if self.thread and self.thread.is_alive():
                raise ValueError('已有保持操作进行中')
            if ids != HOLD_IDS or not isinstance(port, str) or not port.startswith('/dev/') or not port.isprintable():
                raise ValueError('需要模型顺序的 14 个关节 ID 和有效串口')
            if pose is not None and (pose not in ('A', 'B', 'C')
                    or not isinstance(offset_bytes, list) or len(offset_bytes) != len(ids)):
                raise ValueError('目标姿态缺少完整编码器记录')
            if pose is not None:
                recall_words(positions)
            self.status = dict(phase='preparing', run_id=uuid.uuid4().hex, reviews=0,
                               supports_axis_release=False, supports_axis_rehold=False, released_ids=[],
                               supports_live_recall=False, supports_full_hold_recall=False, hold_token=None,
                               release_tokens={}, pending_release_id=None, pending_rehold_id=None,
                               ready=False, measure_ready=False)
            self.recall_reference = None
            self.live_recall_stage = self.live_recall_words = None
            if pose is not None:
                self.status['target_pose'] = pose
            self.skip_review_round = False
            self.latest = None
            self.stop.clear()
            self.last_pulse = None
            self.thread = threading.Thread(target=self._run, args=(port, positions, offset_bytes), daemon=True)
            self.thread.start()
            return self.status.copy()

    def release(self):
        with self.lock:
            self.stop.set()
            if self.status['phase'] in ('preparing', 'returning', 'holding', 'partial_releasing',
                                        'partial_reholding', 'partial', 'reviewing', 'releasing',
                                        'recall_preparing', 'recall_settling'):
                self.status.update(phase='releasing', ready=False, measure_ready=False)
                self.latest = None
                if self.child and self.child.poll() is None:
                    self.child.terminate()  # servo-probe handles SIGTERM and confirms release
            return self.status.copy()

    def _check_axis_run(self, sid, run_id):
        if type(sid) is not int or sid not in HOLD_IDS:
            raise ValueError('请选择模型中的一个舵机 ID')
        if not run_id or self.status.get('run_id') != run_id or self.stop.is_set():
            raise ValueError('保持任务已变更，请刷新状态')

    def _send_control(self, command, **pending):
        # Caller owns self.lock, shared with the heartbeat writer and stdout reader.
        if not self.child or self.child.poll() is not None or self.child.stdin.closed:
            raise ValueError('板端保持进程已退出')
        pipe = self.child.stdin
        if not select.select([], [pipe], [], 0)[1]:
            raise ValueError('板端保持命令通道忙，请重试')
        self.latest = None
        self.status.update(**pending, hold_token=None, ready=False, measure_ready=False, rehold_error='')
        try:
            pipe.write(command+'\n')
            pipe.flush()
        except OSError:
            self.release()
            raise
        return self.state()

    def release_axis(self, sid, run_id):
        with self.lock:
            self._check_axis_run(sid, run_id)
            if not self.status.get('supports_axis_release'):
                raise ValueError('本次保持使用的板端探针不支持单轴卸力')
            phase = self.state()['phase']
            if phase not in ('holding', 'partial', 'partial_releasing'):
                raise ValueError('请在保持状态下选择单轴卸力')
            if sid in self.status['released_ids'] or sid == self.status.get('pending_release_id'):
                return self.state()
            if self.status.get('pending_release_id') is not None:
                raise ValueError('请等待当前单轴卸力确认')
            keep_supervised = self.status.get('supports_axis_rehold') and len(self.status['released_ids']) == len(HOLD_IDS)-1
            command = 'F' if keep_supervised else 'R'
            return self._send_control(f'{command}{sid}', phase='partial_releasing', pending_release_id=sid)

    def rehold_axis(self, sid, run_id, release_token, confirmed):
        with self.lock:
            self._check_axis_run(sid, run_id)
            if not self.status.get('supports_axis_rehold'):
                raise ValueError('本次保持使用的板端探针不支持单轴重新保持')
            if confirmed is not True:
                raise ValueError('请确认在手调后的当前位置重新给选中轴加力')
            if (sid not in self.status['released_ids'] or not release_token
                    or self.status.get('release_tokens', {}).get(str(sid)) != release_token):
                raise ValueError('所选轴的卸力状态已变更，请重新选择并确认')
            phase = self.state()['phase']
            if phase == 'partial_reholding' and self.status.get('pending_rehold_id') == sid:
                return self.state()
            if phase != 'partial' or self.status.get('pending_release_id') is not None:
                raise ValueError('请等待当前卸力、重新保持或反馈检查完成')
            return self._send_control(f'H{sid}', phase='partial_reholding', pending_rehold_id=sid)

    def _recall_imu_baseline(self):
        if self.worker.servo_calibration:
            return None
        sample = self.worker.latest
        if (not sample or self.worker.stream_error or time.monotonic() - self.worker.last_imu_time > .5
                or not 8 <= math.hypot(*sample['acceleration_m_s2']) <= 12
                or math.hypot(*sample['angular_velocity_rad_s']) > .2):
            raise ValueError('回位前请固定机身并等待新鲜、静止的 IMU 反馈')
        return (sample['acceleration_m_s2'], sample['angular_velocity_rad_s'])

    def recall_live(self, request):
        # Take the stream and hold locks in the same order as _stream / sample.
        with self.worker.condition, self.lock:
            state = self.state()
            if (request.get('confirmed') is not True or not state.get('run_id')
                    or request.get('run_id') != state['run_id'] or self.stop.is_set()
                    or not state.get('supports_live_recall')):
                raise ValueError('请重新确认本次保持支持将全部关节回到选定姿态')
            released = state.get('released_ids', [])
            tokens = state.get('release_tokens', {})
            if (not state.get('measure_ready') or set(tokens) != {str(sid) for sid in released}
                    or request.get('release_tokens') != tokens):
                raise ValueError('关节保持状态或反馈已变更，请等待稳定后重新确认')
            if released:
                if state['phase'] != 'partial' or request.get('hold_token') is not None:
                    raise ValueError('卸力状态已变更，请重新确认')
            elif (state['phase'] != 'holding' or not state.get('ready') or not state.get('hold_token')
                    or not state.get('supports_full_hold_recall') or request.get('hold_token') != state['hold_token']):
                raise ValueError('整机保持姿态已变更，请重新确认')
            pose, source, sample_id = (request.get(key) for key in ('pose', 'target_source', 'sample_id'))
            if (pose not in ('A', 'B', 'C') or source not in ('legacy', 'three_pose')
                    or not isinstance(sample_id, str) or not sample_id):
                raise ValueError('请选择已保存的目标姿态')
            offsets = request.get('offset_bytes')
            if (request.get('ids') != HOLD_IDS or any(type(sid) is not int for sid in request['ids'])
                    or request.get('port') != self.latest['port']
                    or offsets != self.latest['offset_bytes'] or not isinstance(offsets, list)
                    or len(offsets) != len(HOLD_IDS) or any(not isinstance(row, list) or len(row) != 2
                        or any(type(b) is not int or not 0 <= b <= 255 for b in row) for row in offsets)):
                raise ValueError('目标姿态的串口、ID 顺序或偏移寄存器和当前保持不一致')
            goals = recall_words(request.get('positions'))
            frame = 'P'+''.join(f'{word:04x}' for word in goals+[lo | (hi << 8) for lo, hi in offsets])
            previous = self.recall_reference
            self.recall_reference = self._recall_imu_baseline()
            try:
                self._send_control(frame, phase='recall_preparing', target_pose=pose,
                                   target_source=source, target_sample_id=sample_id)
            except Exception:
                self.recall_reference = previous
                raise
            self.live_recall_stage, self.live_recall_words = 'preparing', goals
            self.status.pop('recall_feedback', None)
            return self.state()

    def _live_recall_event(self, event):
        with self.lock:
            started = event['event'] == 'recall_started'
            expected = 'preparing' if started else 'returning'
            if (self.live_recall_stage != expected or event.get('positions_raw') != self.live_recall_words
                    or any(type(word) is not int for word in event['positions_raw'])):
                raise ValueError('板端回位确认与本次目标不一致')
            if started:
                rearmed = event.get('rearmed_ids')
                if (not isinstance(rearmed, list) or any(type(sid) is not int for sid in rearmed)
                        or sorted(rearmed) != sorted(self.status['released_ids'])):
                    raise ValueError('板端回位加力确认与当前卸力轴不一致')
                self.status.update(release_tokens={}, released_ids=[])
            self.live_recall_stage = 'returning' if started else 'settling'
            self.latest = None
            phase = 'returning' if started else 'recall_settling'
            self.status.update(phase='releasing' if self.stop.is_set() else phase,
                               ready=False, measure_ready=False)

    def _axis_released(self, event):
        with self.lock:
            sid = event.get('id')
            if (type(sid) is not int or sid != self.status.get('pending_release_id')
                    or event.get('torque_off_confirmed') is not True):
                raise ValueError('单轴卸力回读与请求不一致')
            released = [*self.status['released_ids'], sid]
            supports_rehold = self.status.get('supports_axis_rehold')
            ending = self.stop.is_set() or (len(released) == len(HOLD_IDS) and not supports_rehold)
            if supports_rehold:
                tokens = self.status.get('release_tokens', {}).copy()
                tokens[str(sid)] = uuid.uuid4().hex
                self.status['release_tokens'] = tokens
            self.latest = None
            self.status.update(phase='releasing' if ending else 'partial', released_ids=released,
                               pending_release_id=None, ready=False, measure_ready=False)

    def _axis_rehold_result(self, event):
        with self.lock:
            sid = event.get('id')
            if (type(sid) is not int or sid != self.status.get('pending_rehold_id')
                    or sid not in self.status['released_ids']):
                raise ValueError('单轴重新保持回读与请求不一致')
            tokens = self.status['release_tokens'].copy()
            if event['event'] == 'axis_reheld':
                position = event.get('position_raw')
                if (event.get('torque_on_confirmed') is not True or type(position) is not int
                        or not 0 <= position <= 0xffff):
                    raise ValueError('单轴重新保持缺少有效的位置或扭矩确认')
                self.status['released_ids'] = [i for i in self.status['released_ids'] if i != sid]
                # Invalidate confirmations from before this change, even if later the same set is free again.
                tokens = {str(i): uuid.uuid4().hex for i in self.status['released_ids']}
                self.status.pop('target_pose', None)
                self.status.pop('target_source', None)
                self.status.pop('target_sample_id', None)
                self.status['last_reheld'] = dict(id=sid, position_raw=position)
            else:
                reason = event.get('reason')
                if not isinstance(reason, str) or not reason.strip():
                    raise ValueError('板端未提供单轴重新保持拒绝原因')
                self.status['rehold_error'] = f'ID {sid} 仍处于卸力状态：{reason}'
                # Delayed retries of the rejected confirmation cannot energize the axis.
                tokens[str(sid)] = uuid.uuid4().hex
            self.latest = None
            phase = 'partial' if self.status['released_ids'] else 'holding'
            self.status.update(phase='releasing' if self.stop.is_set() else phase,
                               release_tokens=tokens, pending_rehold_id=None, ready=False, measure_ready=False)

    def _run(self, port, positions, saved_offsets):
        phase, error = 'failed', ''
        try:
            with servo_bus_lock() as lock:
                offsets = []
                for sid in HOLD_IDS:
                    if self.stop.is_set():
                        break
                    offsets.append(self.worker._read_servo(sid, port, allow_signed=self.worker.servo_calibration)['offset_bytes'])
                if not self.stop.is_set():
                    self.worker._read_servo(34, port, read_position=False)
                with self.lock:
                    if self.stop.is_set():
                        phase = 'cancelled'
                        return
                    probe = self.worker.binary_dir/'workbench'/'servo-probe'
                    if not probe.is_file():
                        probe = self.worker.binary_dir/'servo-probe'
                    cmd = [str(probe), '--port', port,
                           '--timeout-ms', '100', '--hold-current', ','.join(map(str, HOLD_IDS)),
                           '--hold-supervised', '--hold-encoder-review']
                    if self.worker.servo_calibration:
                        cmd.append('--hold-calibration-multiturn')
                    if positions is None:
                        self.recall_reference = self._recall_imu_baseline()
                    else:
                        if offsets != saved_offsets:
                            raise ValueError('舵机偏移寄存器与目标姿态不一致，请重新采集')
                        self.recall_reference = self._recall_imu_baseline()
                        words = recall_words(positions)
                        cmd += ['--hold-recall-positions', ','.join(map(str, words))]
                    self.child = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                                  stderr=subprocess.STDOUT, text=True, pass_fds=(lock.fileno(),))
                child = self.child
                confirmed, diagnostic, hold_error, restore_error = False, '', '', ''
                try:
                    for line in child.stdout:
                        try:
                            event = json.loads(line)
                        except ValueError:
                            diagnostic = line.strip()[-500:]
                            continue
                        if ((positions is not None or self.live_recall_stage in ('returning', 'settling'))
                                and event.get('event') in ('returning', 'holding')
                                and event.get('round_complete')):
                            # Preserve the last complete tracking sample after a stop for diagnosis.
                            with self.lock:
                                self.status['recall_feedback'] = dict(round=event['round'],
                                    elapsed_ms=event['elapsed_ms'], servos=event['servos'])
                        if event.get('event') == 'captured':
                            with self.lock:
                                self.status['supports_axis_release'] = event.get('supports_axis_release') is True
                                self.status['supports_axis_rehold'] = event.get('supports_axis_rehold') is True
                                self.status['supports_live_recall'] = event.get('supports_live_recall') is True
                                self.status['supports_full_hold_recall'] = self.status['supports_live_recall']
                        elif event.get('event') in ('recall_started', 'recall_arrived'):
                            self._live_recall_event(event)
                        elif event.get('event') == 'axis_released':
                            self._axis_released(event)
                        elif event.get('event') in ('axis_reheld', 'axis_rehold_rejected'):
                            self._axis_rehold_result(event)
                        elif event.get('event') == 'holding':
                            self._round(event, port, offsets)
                        elif event.get('event') == 'returning':
                            with self.lock:
                                if not self.stop.is_set() and self.live_recall_stage != 'preparing':
                                    self.latest = None
                                    self.status.update(phase='returning', ready=False, measure_ready=False,
                                                       elapsed_ms=event['elapsed_ms'])
                        elif event.get('event') in ('encoder_review_started', 'encoder_review_recovered',
                                                    'encoder_review_rejected'):
                            self._review(event)
                        elif event.get('event') == 'calibration_restore_failed':
                            restore_error = event['error']
                        elif event.get('event') == 'released':
                            confirmed = event.get('torque_off_confirmed') is True
                            hold_error = event.get('hold_error') or event.get('release_error') or ''
                            with self.lock:
                                self.latest = None
                                self.status.update(phase='releasing', ready=False, measure_ready=False)
                finally:
                    if child.poll() is None and (self.stop.is_set() or sys.exc_info()[0]):
                        with self.lock:
                            self.latest = None
                            self.status.update(phase='releasing', ready=False, measure_ready=False)
                        child.terminate()
                    child.wait()
                    with self.lock:
                        child.stdin.close()
                    child.stdout.close()
                if confirmed:
                    phase = 'released'
                    error = restore_error or (hold_error if not self.stop.is_set() else '')
                else:
                    phase = 'unconfirmed'
                    error = restore_error or hold_error or diagnostic or '未收到板端卸力确认'
        except Exception as exc:
            phase = 'unconfirmed' if self.child is not None else 'failed'
            error = str(exc)
        finally:
            with self.lock:
                self.child = self.latest = None
                self.recall_reference = None
                self.live_recall_stage = self.live_recall_words = None
                self.status.update(phase=phase, error=self.status.get('imu_error') or error, ready=False,
                                   measure_ready=False, pending_release_id=None, pending_rehold_id=None,
                                   release_tokens={})

    def _review(self, event):
        with self.lock:
            self.latest = None
            self.skip_review_round = True
            self.status.update(hold_token=None, ready=False, measure_ready=False, last_review_id=event['id'])
            if event['event'] == 'encoder_review_recovered':
                self.status['reviews'] = event['review_index']
            if self.stop.is_set() or event['event'] == 'encoder_review_rejected':
                self.status['phase'] = 'releasing'
            else:
                self.status['phase'] = 'reviewing'

    def _round(self, event, port, offsets):
        with self.lock:
            if (self.stop.is_set() or self.skip_review_round or not event['round_complete']
                    or self.live_recall_stage in ('preparing', 'returning')):
                self.skip_review_round = False
                self.latest = None
                self.status.update(ready=False, measure_ready=False)
                return
            held_rows, free_rows = event['servos'], event.get('free_servos', [])
            released = self.status.get('released_ids', [])
            if ([r['id'] for r in held_rows] != [sid for sid in HOLD_IDS if sid not in released]
                    or [r['id'] for r in free_rows] != [sid for sid in HOLD_IDS if sid in released]
                    or any(r['torque'] != 1 or r['fault'] != 0 or type(r['position_raw']) is not int
                           or not 0 <= r['position_raw'] <= 0xffff for r in held_rows)
                    or any(r['torque'] != 0 or r['fault'] != 0
                           or r['position_signed'] != signed_position(r['position_raw']) for r in free_rows)):
                raise ValueError('保持反馈缺少有效的 14 轴位置或扭矩确认')
            if self.status.get('pending_release_id') is not None or self.status.get('pending_rehold_id') is not None:
                return  # Queued scan predates the torque change acknowledgement.
            by_id = {r['id']: r for r in held_rows + free_rows}
            rows = [by_id[sid] for sid in HOLD_IDS]
            now = time.monotonic()
            raw = [r['position_raw'] for r in rows]
            positions = [signed_position(p) for p in raw]
            if (self.live_recall_stage == 'settling'
                    and [r.get('target_raw') for r in rows] != self.live_recall_words):
                raise ValueError('板端到位后的目标回读与保存姿态不一致')
            ready = (self.latest is not None and now-self.last_round < 2
                     and all(abs(a-b) <= 4 for a, b in zip(positions, self.latest['positions'])))
            self.latest = dict(source='servo-probe/partial' if released else 'servo-probe/holding',
                               ids=HOLD_IDS, port=port, positions_raw=raw,
                               run_id=self.status['run_id'], elapsed_ms=event['elapsed_ms'],
                               round=event['round'], time=time.time(), positions=positions,
                               offset_bytes=offsets, torque=[r['torque'] for r in rows],
                               mouth_torque=0, servos=rows)
            self.last_round = now
            phase = 'partial' if released else 'holding'
            if self.live_recall_stage == 'settling':
                if ready:
                    self.live_recall_stage = self.live_recall_words = None
                else:
                    phase = 'recall_settling'
            if ready and not released and self.status.get('supports_full_hold_recall') and not self.status.get('hold_token'):
                self.status['hold_token'] = uuid.uuid4().hex
            self.status.update(phase=phase, ready=ready and not released,
                               measure_ready=ready, elapsed_ms=event['elapsed_ms'])

    def check_recall_imu(self, sample):
        with self.lock:
            if self.recall_reference is None or self.stop.is_set():
                return
            ref, bias = self.recall_reference
            accel, gyro = sample['acceleration_m_s2'], sample['angular_velocity_rad_s']
            magnitude = math.hypot(*accel)
            # Existing supported pose-pair envelope, with this stream as the single IMU owner.
            if (not 8 <= magnitude <= 12 or math.dist(gyro, bias) > .6 or
                    sum(a*b for a, b in zip(accel, ref)) < magnitude*math.hypot(*ref)*math.cos(math.radians(8))):
                self.status['imu_error'] = '机身倾斜或晃动超限，已请求卸力'
                self.release()

    def heartbeat(self):
        # Only fresh requests from the workbench sampling loop renew the board hold.
        with self.lock:
            now = time.monotonic()
            if (not self.child or self.stop.is_set() or self.child.stdin.closed
                    or self.child.poll() is not None
                    or (self.last_pulse is not None and now-self.last_pulse < .25)):
                return
            pipe = self.child.stdin
            if select.select([], [pipe], [], 0)[1]:
                try:
                    pipe.write('.')
                    pipe.flush()
                    self.last_pulse = now
                except BrokenPipeError:
                    pass  # The probe's release event or exit reports the final state.

    def state(self):
        with self.lock:
            status = self.status.copy()
            if status['phase'] in ('holding', 'partial'):
                age = time.monotonic()-self.last_round
                if age >= 2:
                    status.update(phase='awaiting', ready=False, measure_ready=False)
            return status

    def freeze(self, run_id):
        with self.lock:
            state = self.state()
            if state.get('run_id') != run_id or state['phase'] != 'holding' or not state['ready']:
                raise ValueError('请在 14 轴保持稳定后记录反馈')
            return self.latest.copy()

    def measure(self, run_id):
        with self.lock:
            state = self.state()
            if (not run_id or state.get('run_id') != run_id or state['phase'] not in ('holding', 'partial')
                    or not state.get('measure_ready')):
                raise ValueError('请等待 14 轴位置和扭矩反馈稳定后再采集')
            return self.latest.copy()


def sample_from_event(event):
    if not isinstance(event, dict) or event.get('event') != 'sample':
        raise ValueError('imu-probe returned an unexpected event')
    sample = event.get('sample')
    if not isinstance(sample, dict):
        raise ValueError('imu-probe sample is missing')
    for key in ('timestamp_count', 'temperature_c', 'raw_acceleration',
                'raw_angular_velocity', 'acceleration_m_s2', 'angular_velocity_rad_s'):
        if key not in sample:
            raise ValueError(f'imu-probe sample is missing {key}')
    if (type(sample['timestamp_count']) is not int
            or not 0 <= sample['timestamp_count'] < 1 << 24
            or not isinstance(sample['temperature_c'], (int, float))
            or not math.isfinite(sample['temperature_c'])):
        raise ValueError('imu-probe sample metadata is invalid')
    for key in ('raw_acceleration', 'raw_angular_velocity'):
        values = sample[key]
        if (not isinstance(values, list) or len(values) != 3
                or any(type(value) is not int or not -32768 <= value <= 32767
                       for value in values)):
            raise ValueError(f'imu-probe {key} is invalid')
    for key in ('acceleration_m_s2', 'angular_velocity_rad_s'):
        values = sample[key]
        if (not isinstance(values, list) or len(values) != 3
                or any(type(value) not in (int, float) or not math.isfinite(value)
                       for value in values)):
            raise ValueError(f'imu-probe {key} is invalid')
    return dict(sample, orientation_wxyz=None, frame='sensor', source='hardware')


def inspect_value(result, address):
    rows = result.get('inspect')
    if not isinstance(rows, list):
        raise ValueError('servo-probe inspect data is missing')
    for row in rows:
        if row.get('address') == f'0x{address:02X}':
            return row.get('bytes')
    raise ValueError(f'servo-probe did not inspect register 0x{address:02X}')


def servo_from_result(servo_id, result, read_position=True, *, allow_signed=False):
    if result.get('id') != servo_id or result.get('ping_status') != 0:
        raise ValueError(f'servo-probe ID {servo_id} did not confirm its device')
    torque = inspect_value(result, 0x28)
    if not isinstance(torque, list) or len(torque) != 1 or torque[0] != 0:
        raise ValueError(f'HD-1910 ID {servo_id} torque is enabled; no command was sent')
    if not read_position:
        return dict(id=servo_id, torque=torque[0], result=result)
    if result.get('read_status') != 0:
        raise ValueError(f'servo-probe ID {servo_id} position read failed')
    position = result.get('position_raw')
    if allow_signed:
        position = signed_position(position)
    elif type(position) is not int or not 0 <= position <= 4095:
        raise ValueError(f'HD-1910 ID {servo_id} position is outside 0..4095')
    offset = inspect_value(result, 0x1F)
    if (not isinstance(offset, list) or len(offset) != 2
            or any(type(v) is not int or not 0 <= v <= 255 for v in offset)):
        raise ValueError(f'HD-1910 ID {servo_id} invalid position offset')
    return dict(id=servo_id, torque=torque[0], position=position, offset_bytes=offset, result=result)


class ProbeWorker:
    def __init__(self, *, servo_calibration=False):
        self.servo_calibration = servo_calibration
        self.binary_dir = None
        self.connected = False
        self.imu = None
        self.condition = threading.Condition()
        self.latest = None
        self.last_imu_time = 0.
        self.stream_error = ''
        self.hold = PoseHold(self)

    def _read_imu_event(self, timeout):
        child = self.imu
        if child is None or child.poll() is not None:
            detail = ''
            if child is not None:
                detail = child.stderr.read().decode(errors='replace').strip()[-1000:]
            raise ConnectionError('imu-probe stopped' + (f': {detail}' if detail else ''))
        ready = select.select([child.stdout], [], [], timeout)[0]
        if not ready:
            raise TimeoutError('imu-probe sample timeout')
        line = child.stdout.readline(65537)
        if not line:
            detail = child.stderr.read().decode(errors='replace').strip()[-1000:]
            raise ConnectionError('imu-probe closed its output' + (f': {detail}' if detail else ''))
        if len(line) > 65536 or not line.endswith(b'\n'):
            raise ValueError('imu-probe output exceeded the line limit')
        try:
            event = json.loads(line)
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise ValueError('imu-probe returned invalid JSON') from error
        if not isinstance(event, dict):
            raise ValueError('imu-probe event must be a JSON object')
        return event

    def connect(self, request):
        if self.connected:
            raise ValueError('probe worker is already connected')
        bus = request.get('bus', '/dev/i2c-0')
        address = request.get('address', 0x6a)
        binary_dir = request.get('binary_dir', '/root/axeva_fw/bin')
        if not isinstance(bus, str) or not bus.startswith('/dev/i2c-'):
            raise ValueError('I2C path must name a Linux /dev/i2c-* device')
        if type(address) is not int or address not in (0x6a, 0x6b):
            raise ValueError('QMI8658A address must be 0x6a or 0x6b')
        if (not isinstance(binary_dir, str) or not binary_dir.startswith('/')
                or any(ord(character) < 32 for character in binary_dir)):
            raise ValueError('Rust probe directory must be an absolute Linux path')
        self.binary_dir = Path(binary_dir)
        imu_probe = self.binary_dir/'imu-probe'
        self.stream_error = ''
        self.latest = None
        try:
            if not imu_probe.is_file() or not os.access(imu_probe, os.X_OK):
                raise ValueError(f'missing executable {imu_probe}')
            self.imu = subprocess.Popen(
                [str(imu_probe), '--bus', bus, '--address', hex(address),
                 '--samples', str(SAMPLE_LIMIT), '--hz', str(SAMPLE_HZ)],
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
            event = self._read_imu_event(2. if self.servo_calibration else 12.)
            if event.get('event') != 'identity' or event.get('who_am_i') != 5:
                raise ValueError('imu-probe did not confirm QMI8658A WHO_AM_I 0x05')
            identity = dict(who_am_i=event['who_am_i'], revision=event['revision'],
                            bus=event.get('bus', bus), address=event.get('address', address),
                            rust_probe=str(imu_probe))
        except (OSError, ValueError, KeyError) as error:
            self._close_imu()
            if not self.servo_calibration:
                raise
            servo_probe = self.binary_dir/'servo-probe'
            if not servo_probe.is_file() or not os.access(servo_probe, os.X_OK):
                raise ValueError(f'missing executable {servo_probe}') from error
            self.stream_error = str(error)
            identity = None
        self.connected = True
        if self.imu is not None:
            threading.Thread(target=self._stream, daemon=True).start()
        return identity

    def _stream(self):
        # Drain the independent probe even during a long UART scan.
        try:
            while self.imu is not None:
                try:
                    event = self._read_imu_event(2.)
                    sample = sample_from_event(event)
                    sample['probe_elapsed_us'] = event['elapsed_us']
                except (TimeoutError, KeyError, ValueError) as error:
                    if not self.servo_calibration:
                        raise
                    with self.condition:
                        self.stream_error = str(error)
                        self.condition.notify_all()
                    continue
                with self.condition:
                    self.stream_error = ''
                    self.latest = sample
                    self.last_imu_time = time.monotonic()
                    self.hold.check_recall_imu(sample)
                    self.condition.notify_all()
        except Exception as error:
            with self.condition:
                self.stream_error = str(error)
                with self.hold.lock:
                    if self.hold.recall_reference is not None:
                        self.hold.status['imu_error'] = f'IMU 反馈中断，已请求卸力：{error}'
                        self.hold.release()
                self.condition.notify_all()

    def sample(self):
        with self.condition:
            previous = self.latest
            # A host poll renews the UART watchdog during calibration even if I2C is silent.
            timeout = .2 if self.servo_calibration else 2.
            fresh = self.condition.wait_for(lambda: self.latest is not previous or self.stream_error, timeout)
            if not fresh or self.stream_error:
                if not self.servo_calibration:
                    if self.stream_error:
                        raise ValueError(self.stream_error)
                    raise TimeoutError('imu-probe fresh sample timeout')
                reply = dict(imu_error=self.stream_error or 'IMU 暂无新样本')
            else:
                reply = dict(self.latest)
            self.hold.heartbeat()
            return dict(reply, pose_hold=self.hold.state())

    def _read_servo(self, servo_id, port, read_position=True, *, allow_signed=False):
        probe = self.binary_dir/'servo-probe'
        if not probe.is_file() or not os.access(probe, os.X_OK):
            raise ValueError(f'missing executable {probe}; install the AX Rust probes first')
        command = [str(probe), '--port', port, '--id', str(servo_id),
                   '--timeout-ms', '100', '--inspect']
        if read_position:
            command.append('--read-position')
        try:
            completed = subprocess.run(command, capture_output=True, text=True,
                                       timeout=8., check=False)
        except subprocess.TimeoutExpired as error:
            raise TimeoutError(f'servo-probe ID {servo_id} timed out') from error
        if completed.returncode:
            message = completed.stderr.strip() or f'servo-probe ID {servo_id} failed'
            raise RuntimeError(message[-1000:])
        try:
            result = json.loads(completed.stdout)
        except json.JSONDecodeError as error:
            raise ValueError(f'servo-probe ID {servo_id} returned invalid JSON') from error
        return servo_from_result(servo_id, result, read_position, allow_signed=allow_signed)

    def snapshot(self, request):
        ids = request.get('ids')
        port = request.get('port', '/dev/ttyS1')
        if (not isinstance(port, str) or not port.startswith('/dev/')
                or any(ord(character) < 32 for character in port)):
            raise ValueError('servo UART must name a Linux /dev/ device')
        if (not isinstance(ids, list) or len(ids) != 14 or len(set(ids)) != 14
                or any(type(servo_id) is not int or not 0 <= servo_id <= 253
                       or servo_id == 34 for servo_id in ids)):
            raise ValueError('snapshot requires 14 distinct modeled HD-1910 IDs')
        started = time.monotonic()
        allow_signed = request.get('allow_signed') is True
        with servo_bus_lock():
            servos = [self._read_servo(servo_id, port, allow_signed=allow_signed) for servo_id in ids]
            mouth = self._read_servo(34, port, read_position=False)
        snapshot = dict(positions=[servo['position'] for servo in servos],
                    offset_bytes=[servo['offset_bytes'] for servo in servos],
                    torque=[servo['torque'] for servo in servos],
                    mouth_torque=mouth['torque'], ids=ids, port=port,
                    duration_s=time.monotonic()-started, probe='servo-probe',
                    reads=[servo['result'] for servo in servos], mouth_read=mouth['result'])
        if allow_signed:
            snapshot['positions_raw'] = [servo['result']['position_raw'] for servo in servos]
        return snapshot

    def close(self):
        self.hold.release()
        if self.hold.thread:
            self.hold.thread.join()
        self.connected = False
        self._close_imu()

    def _close_imu(self):
        child, self.imu = self.imu, None
        if child is None:
            return
        try:
            child.terminate()
            child.wait(timeout=2.)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait(timeout=2.)
        finally:
            child.stdout.close()
            child.stderr.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--servo-calibration', action='store_true')
    worker = ProbeWorker(servo_calibration=parser.parse_args().servo_calibration)
    try:
        for line in sys.stdin:
            try:
                request = json.loads(line)
                action = request.get('action')
                if action == 'connect':
                    result = worker.connect(request)
                elif action == 'sample':
                    result = worker.sample()
                elif action == 'snapshot' and worker.connected:
                    result = worker.snapshot(request)
                elif action == 'hold-start' and worker.connected:
                    result = worker.hold.start(request['port'], request['ids'])
                elif action == 'hold-recall' and worker.connected:
                    result = worker.hold.start(request['port'], request['ids'], pose=request['pose'],
                                               positions=request['positions'], offset_bytes=request['offset_bytes'])
                elif action == 'hold-recall-live' and worker.connected:
                    result = worker.hold.recall_live(request)
                elif action == 'hold-release':
                    result = worker.hold.release()
                elif action == 'hold-release-axis':
                    result = worker.hold.release_axis(request.get('id'), request.get('run_id'))
                elif action == 'hold-rehold-axis':
                    result = worker.hold.rehold_axis(request.get('id'), request.get('run_id'),
                                                     request.get('release_token'), request.get('confirmed'))
                elif action == 'hold-measure':
                    result = worker.hold.measure(request.get('run_id'))
                elif action == 'hold-freeze':
                    result = worker.hold.freeze(request['run_id'])
                elif action == 'close':
                    print(json.dumps({'result': True}), flush=True)
                    break
                else:
                    raise ValueError('unknown action or device is not connected')
                print(json.dumps({'result': result}, allow_nan=False), flush=True)
            except Exception as error:
                print(json.dumps({'error': str(error)}, ensure_ascii=False), flush=True)
    finally:
        worker.close()


if __name__ == '__main__':
    main()
