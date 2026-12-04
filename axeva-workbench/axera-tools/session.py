"""Workbench session: fresh sampling, transactional captures, calibration and audit files."""
from collections import deque
import copy
import csv
import io
import json
import math
from pathlib import Path
import threading
import sys
import time
import uuid

import three_pose

from calibration import (FACES, G, corrected, empty_profile, fit_accel, fit_mount,
                         statistics_for, validate_profile, vector, verify_static)
from math3d import angle, conj, norm, rotate, rpy, unit
from model import NAMES, SUGGESTED_IDS
from transport import Demo, Worker


def snapshot_offsets(snapshot):
    offsets = snapshot.get('offset_bytes')
    if (not isinstance(offsets, list) or len(offsets) != len(NAMES)
            or any(not isinstance(pair, list) or len(pair) != 2
                   or any(type(x) is not int or not 0 <= x <= 255 for x in pair)
                   for pair in offsets)):
        raise ValueError('缺少有效的舵机偏移寄存器回读，请使用新版工具重新采集 A/B')
    return offsets


def check_offsets(snapshot, mapping):
    if snapshot_offsets(snapshot) != [j.get('offset_bytes') for j in mapping]:
        raise ValueError('舵机偏移寄存器与零位标定记录不符，请重新采集 A/B')


def session_metadata(value):
    if value is None:
        value = {}
    if not isinstance(value, dict):
        raise ValueError('会话标签必须是 JSON object')
    result = {}
    for key, label, limit in (
            ('robot_id', '机器人标识', 80),
            ('imu_id', 'IMU 标识', 80),
            ('mounting_revision', '安装版本', 80),
            ('condition_label', '工况标签', 120)):
        item = value.get(key, '')
        if not isinstance(item, str) or len(item.strip()) > limit:
            raise ValueError(f'{label}格式无效，最多 {limit} 字')
        result[key] = item.strip()
    mass = value.get('payload_mass_kg')
    if mass in ('', None):
        result['payload_mass_kg'] = None
    elif type(mass) in (int, float) and math.isfinite(mass) and 0 <= mass <= 1000:
        result['payload_mass_kg'] = float(mass)
    else:
        raise ValueError('负载质量须为 0–1000 kg 的有限数值')
    return result


class Session:
    def __init__(self, model, out_dir, demo_enabled=False, mujoco_enabled=False, *, servo_calibration=False):
        self.model, self.out_dir = model, Path(out_dir)
        self.servo_calibration = servo_calibration
        self.demo_enabled = demo_enabled
        self.mujoco_enabled = mujoco_enabled
        self.lock = threading.RLock()
        self.condition = threading.Condition(self.lock)
        self.operation = threading.Lock()
        self.backend = None
        self.thread = None
        self.stop = threading.Event()
        self.connected = False
        self.imu_error = ''
        self.error = ''
        self.config = None
        self.identity = None
        self.pose_hold = dict(phase='idle')
        self.history = deque(maxlen=3000)
        self.recording = deque(maxlen=50000)
        self.sequence = 0
        self.profile = empty_profile()
        self.metadata = session_metadata({})
        self.captures = dict(gyro=None, faces={}, mount=[], verification=[],
                             servo_snapshots=[], servo_calibration=None)
        self.job = None
        self.session_id = uuid.uuid4().hex
        self.started = time.time()
        self.connected_at = None

    def connect(self, config):
        if not self.operation.acquire(blocking=False):
            raise ValueError('操作进行中')
        try:
            with self.lock:
                if self.connected or (self.thread and self.thread.is_alive()):
                    raise ValueError('请先断开当前连接')
                mode = config.get('mode')
                if mode == 'mujoco' and not self.mujoco_enabled:
                    raise ValueError('请使用 --mujoco 启动 MuJoCo 数据源')
                if mode not in ('demo', 'local', 'ssh', 'mujoco'):
                    raise ValueError('请选择 MuJoCo、演示、本机 Linux 或 SSH')
                if mode == 'demo' and not self.demo_enabled:
                    raise ValueError('演示模式默认关闭；开发时用 --demo 启动工作台')
                label = config.get('device_label', '').strip()
                if not 1 <= len(label) <= 80:
                    raise ValueError('请填写设备标识，用于区分不同机器人的参数')
                config = dict(mode=mode, host=config.get('host', ''),
                              bus=config.get('bus', '/dev/i2c-0'),
                              address=config.get('address', 0x6a), device_label=label,
                              probe_dir=config.get('probe_dir', '/root/axeva_fw/bin'),
                              metadata=session_metadata(config.get('metadata')))
                if config['address'] not in (0x6a, 0x6b) or not isinstance(config['bus'], str):
                    raise ValueError('无效 I²C 配置')
                if (not isinstance(config['probe_dir'], str)
                        or not config['probe_dir'].startswith('/')
                        or any(ord(character) < 32 for character in config['probe_dir'])):
                    raise ValueError('Rust probe 目录必须是有效的绝对路径')
                simulated = mode in ('demo', 'mujoco')
                if self.profile['device_label']:
                    if label != self.profile['device_label'] or simulated != self.profile['demo']:
                        raise ValueError('已有记录属于另一设备/来源，请先导出，再点“新建会话”')
                self.error = ''
            if mode == 'mujoco':
                if self.model is None:
                    raise ValueError('未加载 Axeva MJCF 模型')
                from mujoco_backend import MujocoImu
                backend = MujocoImu(self.model.path)
            else:
                backend = Demo(config) if mode == 'demo' else Worker(config, servo_calibration=self.servo_calibration)
            try:
                identity = backend.open()
            except BaseException:
                backend.close()
                raise
            with self.lock:
                self.backend, self.config, self.identity = backend, config, identity
                self.metadata = config['metadata']
                self.profile['device_label'], self.profile['demo'] = label, simulated
                self.history.clear()
                self.connected = True
                self.connected_at = time.monotonic()
                self.pose_hold = dict(phase='idle')
                self.imu_error = 'IMU 暂不可用' if identity is None else ''
                self.stop = threading.Event()
                self.thread = threading.Thread(target=self._sample_loop, daemon=True)
                self.thread.start()
        finally:
            self.operation.release()

    def _sample_loop(self):
        deadline = time.monotonic()
        previous = None
        servo_only_ok = self.servo_calibration and self.config['mode'] in ('local', 'ssh')
        try:
            while not self.stop.is_set():
                sample = self.backend.sample()
                if servo_only_ok and sample.get('imu_error'):
                    with self.condition:
                        self.imu_error = sample['imu_error']
                        self.pose_hold = sample['pose_hold']
                        self.condition.notify_all()
                    self.stop.wait(.05)
                    continue
                for key in ('acceleration_m_s2', 'angular_velocity_rad_s'):
                    vector(sample[key])
                for key in ('raw_acceleration', 'raw_angular_velocity'):
                    if any(type(x) is not int or not -32768 <= x <= 32767 for x in vector(sample[key])):
                        raise ValueError('原始六轴数据格式无效')
                count = sample['timestamp_count']
                if type(count) is not int or not 0 <= count < 1 << 24:
                    raise ValueError('传感器计数无效')
                if previous is not None and not 0 < (count-previous) % (1 << 24) < 1 << 23:
                    if not servo_only_ok:
                        raise ValueError('重复或逆序的传感器计数，停止采样')
                    previous = count
                    with self.condition:
                        self.imu_error = '重复或逆序的 IMU 计数，等待下一有效样本'
                        self.pose_hold = sample['pose_hold']
                        self.condition.notify_all()
                    continue
                if not math.isfinite(sample['temperature_c']):
                    raise ValueError('温度值无效')
                previous = count
                with self.condition:
                    self.imu_error = ''
                    self.sequence += 1
                    hold = sample.pop('pose_hold', None)
                    if hold is not None:
                        self.pose_hold = hold
                    sample.update(host_time=time.monotonic(), wall_time=time.time(), seq=self.sequence)
                    self.history.append(sample)
                    self.recording.append(sample)
                    self.condition.notify_all()
                deadline += .02
                now = time.monotonic()
                if now > deadline:
                    deadline = now
                self.stop.wait(max(0., deadline-now))
        except Exception as error:
            with self.condition:
                self.error = str(error)
                self.connected = False
                self.condition.notify_all()
        finally:
            self.backend.close()
            with self.condition:
                self.connected = False
                self.condition.notify_all()

    def disconnect(self):
        self.stop.set()
        thread = self.thread
        if thread:
            thread.join(timeout=10.)
            if thread.is_alive():
                raise ValueError('仍在等待设备助手结束，请稍后再试')
        with self.lock:
            self.connected = False

    def new(self):
        if not self.operation.acquire(False):
            raise ValueError('请等待采集完成')
        try:
            if self.connected:
                raise ValueError('请先断开连接')
            with self.lock:
                self.profile = empty_profile()
                self.metadata = session_metadata({})
                self.captures = dict(gyro=None, faces={}, mount=[], verification=[],
                                     servo_snapshots=[], servo_calibration=None)
                self.history.clear()
                self.recording.clear()
                self.session_id, self.started = uuid.uuid4().hex, time.time()
                self.config, self.identity, self.job, self.error = None, None, None, ''
                self.connected_at = None
        finally:
            self.operation.release()

    def samples(self, number=100):
        with self.condition:
            start = self.sequence
            deadline = time.monotonic()+7.
            while True:
                if not self.connected or self.stop.is_set():
                    raise ValueError('采集期间连接断开')
                if self.imu_error:
                    raise ValueError(self.imu_error)
                result = [s for s in self.history if s['seq'] > start]
                if len(result) >= number:
                    return copy.deepcopy(result[:number])
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise ValueError('采集超时，未收到足够的新鲜样本')
                self.condition.wait(min(.25, remaining))

    def capture(self, request):
        if not self.operation.acquire(False):
            raise ValueError('已有采集进行中')
        try:
            with self.lock:
                if not self.connected:
                    raise ValueError('请先连接设备')
                if self.imu_error:
                    raise ValueError(self.imu_error)
                kind = request.get('kind')
                if kind not in ('gyro', 'face', 'mount', 'verify'):
                    raise ValueError('无效采集类型')
                if kind == 'face' and request.get('face') not in FACES:
                    raise ValueError('请选择六面之一')
                self.job = dict(state='running', kind=kind, started=time.time(), error='')
            threading.Thread(target=self._capture_job, args=(copy.deepcopy(request),), daemon=True).start()
        except BaseException:
            self.operation.release()
            raise

    def _mount_reference(self, request):
        if request.get('kind') == 'mount' and request.get('heading') not in (0, 180):
            raise ValueError('朝向须为 0° 或 180°')
        source = request.get('reference', 'manual')
        if source == 'manual':
            angles = vector(request.get('rpy_deg'), 2)
            if any(abs(v) > 80 for v in angles):
                raise ValueError('参考横滚/俯仰请保持在 ±80° 内')
            if request.get('reference_confirmed') is not True:
                raise ValueError('请确认参考角来自夹具/量角工具，不是 IMU 自己的读数')
            direction = rotate(conj(rpy(*[math.radians(x) for x in angles])), [0., 0., 1.])
            return [G*x for x in direction], dict(rpy_deg=angles)
        if source == 'angles':
            if not self.model:
                raise ValueError('未加载 Axeva 模型')
            expected, diff = self.model.expected(vector(request.get('joint_angles_rad'), 14))
            if request.get('reference_confirmed') is not True:
                raise ValueError('请确认双脚同时贴平，输入的是已完成零位和方向校正的关节角')
            return [G*x for x in expected], dict(feet_disagreement_deg=diff,
                                                joints=request['joint_angles_rad'])
        if source != 'servos' or not self.model:
            raise ValueError('无效参考方式或模型缺失')
        calibration = self.profile['quality'].get('servo_calibration') or {}
        if not (calibration.get('holdout', {}).get('passed')
                and calibration.get('device_label') == self.profile['device_label']
                and calibration.get('model_sha256') == self.model.sha256
                and calibration.get('simulated') == (self.config['mode'] == 'mujoco')
                and calibration.get('port') == request.get('servo_port', '/dev/ttyS1')):
            raise ValueError('请先在同一设备、模型及串口完成舵机标定并通过 C 验证')
        mapping = calibration['mapping']
        if not isinstance(mapping, list) or len(mapping) != 14 or request.get('reference_confirmed') is not True:
            raise ValueError('需要通过平台舵机零位与方向标定生成并确认 14 关节映射')
        for name, item in zip(NAMES, mapping):
            if (not isinstance(item, dict) or item.get('joint') != name or type(item.get('id')) is not int
                    or not 0 <= item['id'] <= 253 or item['id'] == 34
                    or type(item.get('zero')) is not int or not 0 <= item['zero'] <= 4095
                    or type(item.get('sign')) is not int or item['sign'] not in (-1, 1)):
                raise ValueError('映射必须按 MJCF 顺序填写 joint、id、zero 和 sign(±1)，不含嘴部')
        ids = [item['id'] for item in mapping]
        if len(set(ids)) != 14:
            raise ValueError('舵机 ID 不能重复')
        port = request.get('servo_port', '/dev/ttyS1')
        if self.config['mode'] == 'mujoco':
            virtual_angles = vector(request.get('joint_angles_rad'), 14)
            snapshot = self.backend.snapshot_pose(port, ids, virtual_angles)
        elif self.config['mode'] in ('ssh', 'local'):
            snapshot = self.backend.snapshot(port, ids)
        else:
            raise ValueError('舵机参考只允许 MuJoCo、SSH 或本机 Linux 数据源')
        if snapshot.get('mouth_torque') != 0:
            raise ValueError('HD-1910 嘴部 ID 34 扭矩开启；姿态参考已拒绝')
        check_offsets(snapshot, mapping)
        angles = [(position-item['zero'])*item['sign']*2*math.pi/4096
                  for position, item in zip(snapshot['positions'], mapping)]
        expected, diff = self.model.expected(angles)
        return [G*x for x in expected], dict(feet_disagreement_deg=diff, joints=angles,
                              snapshot=snapshot, mapping=mapping, port=port, ids=ids)

    def snapshot_servos(self, request):
        if not self.operation.acquire(False):
            raise ValueError('已有采集进行中')
        try:
            return self._servo_snapshot(request)
        finally:
            self.operation.release()

    def _recall_target(self, pose):
        if not self.model or not self.config or self.config['mode'] not in ('local', 'ssh'):
            return None
        poses = self.captures.get('three_pose', {}).get('poses', {})
        if poses:
            sample = poses.get(pose)
            identity = sample['identity'] if sample else {}
            if ((identity.get('mode'), identity.get('host'), identity.get('device_label'), identity.get('model_sha256')) !=
                    (self.config['mode'], self.config['host'], self.config['device_label'], self.model.sha256)):
                return None
            return dict(sample_id=sample['sample_id'], snapshot=sample['feedback'])
        saved = self.captures.get('hold_drafts', {}).get(pose)
        if not saved:
            paired = next((row for row in self.captures['servo_snapshots'] if row['pose'] == pose), {})
            saved = dict(paired.get('recall_identity', {}), snapshot=paired.get('snapshot'))
        if (not saved.get('sample_id') or
                (saved.get('mode'), saved.get('host'), saved.get('device'), saved.get('model')) !=
                (self.config['mode'], self.config['host'], self.config['device_label'], self.model.sha256)):
            return None
        return saved

    def _recall_pose(self, backend, request, ids, port):
        pose = request.get('pose')
        with self.lock:
            saved = self._recall_target(pose) if pose in ('A', 'B', 'C') else None
            if not saved or saved['sample_id'] != request.get('sample_id'):
                raise ValueError('目标姿态已更新或缺少本机实测反馈，请重新选择')
            snapshot = saved['snapshot']
            if (request.get('supported') is not True or snapshot['port'] != port
                    or snapshot['ids'] != ids or snapshot.get('mouth_torque') != 0):
                raise ValueError('请确认机身支撑、舵机串口和目标姿态')
            positions = snapshot['positions']
            if (not isinstance(positions, list) or len(positions) != len(ids) or
                    any(type(p) is not int or not -32767 <= p <= 32767 for p in positions)):
                raise ValueError('目标姿态的编码器计数无效')
            target = dict(port=port, ids=ids, pose=pose, positions=positions,
                          offset_bytes=snapshot_offsets(snapshot))
            has_three_poses = bool(self.captures.get('three_pose', {}).get('poses'))

        if not any(k in request for k in ('run_id', 'rearm_released', 'release_tokens', 'hold_token')):
            return backend.request('hold-recall', **target)
        run_id, tokens = request.get('run_id'), request.get('release_tokens')
        if (not isinstance(run_id, str) or not run_id or not isinstance(tokens, dict)
                or request.get('rearm_released') is not bool(tokens) or not set(tokens) <= {str(i) for i in ids}
                or any(not isinstance(v, str) or not v for v in tokens.values())):
            raise ValueError('请核对本轮保持和卸力状态，并确认 14 轴回位')
        if not tokens:
            token = request.get('hold_token')
            if not isinstance(token, str) or not token:
                raise ValueError('请重新确认当前整机保持姿态')
            target['hold_token'] = token
        elif 'hold_token' in request:
            raise ValueError('卸力状态已变更，请重新确认')
        # The UART owner rechecks these tokens against live feedback under its hold lock.
        return backend.request('hold-recall-live', **target, run_id=run_id, release_tokens=tokens,
                               confirmed=True, sample_id=saved['sample_id'],
                               target_source='three_pose' if has_three_poses else 'legacy')

    def control_pose_hold(self, action, request):
        # Release must stay available during other work, including a capture.
        with self.lock:
            if not self.connected or self.config['mode'] not in ('ssh', 'local') or not self.model:
                raise ValueError('整机原位保持需要已连接的实机和关节模型')
            backend = self.backend
        if action in ('release', 'rehold'):
            sid = request.get('id')
            if action == 'release' and sid is None:
                return backend.request('hold-release')
            if type(sid) is not int or sid not in self.model.info()['suggested_ids']:
                raise ValueError('请选择模型中的一个舵机 ID')
            run_id = request.get('run_id')
            if not isinstance(run_id, str) or not run_id:
                raise ValueError('请选择当前保持任务中的舵机')
            if action == 'release':
                return backend.request('hold-release-axis', id=sid, run_id=run_id)
            if request.get('confirmed') is not True or not isinstance(request.get('release_token'), str) or not request['release_token']:
                raise ValueError('请确认在手调后的当前位置重新给选中轴加力')
        if not self.operation.acquire(False):
            raise ValueError('请等待当前采集完成')
        try:
            if action == 'rehold':
                return backend.request('hold-rehold-axis', id=sid, run_id=run_id,
                                       release_token=request['release_token'], confirmed=True)
            ids = list(self.model.info()['suggested_ids'])
            port = request.get('port', '/dev/ttyS1')
            if action == 'start':
                if request.get('supported') is not True:
                    raise ValueError('请先支撑机身并确认可以给 14 个关节加力')
                return backend.request('hold-start', port=port, ids=ids)
            pose = request.get('pose')
            if action == 'recall':
                return self._recall_pose(backend, request, ids, port)
            if action != 'freeze' or pose not in ('A', 'B', 'C'):
                raise ValueError('请选择 A、B 或 C 保存反馈')
            if pose == 'C' and not self.profile['quality'].get('servo_calibration'):
                raise ValueError('请先用 A、B 求解，再记录独立姿态 C')
            snapshot = backend.request('hold-freeze', run_id=request.get('run_id'))
            if snapshot['ids'] != ids or snapshot['port'] != port:
                raise ValueError('保持反馈的串口或 ID 与当前模型不一致')
            if snapshot.get('torque') != [1]*len(ids) or snapshot.get('mouth_torque') != 0:
                raise ValueError('此姿态记录需要 14 轴全部保持和嘴部卸力确认')
            snapshot_offsets(snapshot)
            with self.lock:
                if backend is not self.backend or not self.connected:
                    raise ValueError('采集期间连接断开')
                sample_id = uuid.uuid4().hex
                draft = dict(sample_id=sample_id, snapshot=snapshot, device=self.config['device_label'],
                             host=self.config['host'], mode=self.config['mode'], model=self.model.sha256)
                self.captures.setdefault('hold_drafts', {})[pose] = draft
                self.save()
            return dict(sample_id=sample_id, positions=snapshot['positions'])
        finally:
            self.operation.release()

    def _servo_snapshot(self, request):
        with self.lock:
            if not self.connected or self.config['mode'] not in ('ssh', 'local', 'mujoco'):
                raise ValueError('请先连接 MuJoCo、SSH 或本机 Linux 数据源')
            if self.model is None:
                raise ValueError('未加载 Axeva MJCF 模型')
            ids = request.get('ids')
            port = request.get('port', '/dev/ttyS1')
            angles = vector(request.get('angles_rad'), 14)
            expected_ids = list(self.model.info()['suggested_ids'])
            if ids != expected_ids:
                raise ValueError('ID 列表必须按 MJCF actuator 顺序填写')
            if not isinstance(port, str) or not port.startswith('/dev/'):
                raise ValueError('UART 路径必须是 AX Linux /dev/ 设备')
            for name, value in zip(NAMES, angles):
                lo, hi = self.model.limits[name]
                if not lo <= value <= hi:
                    raise ValueError(f'{name} 参考角超出 MJCF 关节范围')
            mode, backend = self.config['mode'], self.backend
            slot = request.get('pose')
            if slot is None:
                slot = 'B' if self.captures['servo_snapshots'] else 'A'
            if slot not in ('A', 'B', 'C'):
                raise ValueError('姿态请选择 A、B 或 C')
            calibration = self.profile['quality'].get('servo_calibration')
            if slot == 'C' and not calibration:
                raise ValueError('请先用 A、B 求解，再采集独立验证姿态 C')
            if slot == 'C' and (calibration.get('model_sha256') != self.model.sha256
                                or calibration.get('port') != port
                                or calibration.get('simulated') != (mode == 'mujoco')):
                raise ValueError('模型、串口或数据来源与标定记录不一致')
        sample_id = request.get('hold_sample_id')
        if sample_id is not None:
            draft = self.captures.get('hold_drafts', {}).get(slot)
            if (not draft or draft['sample_id'] != sample_id or mode not in ('local', 'ssh')
                    or (draft['mode'], draft['host'], draft['device'], draft['model']) !=
                    (mode, self.config['host'], self.config['device_label'], self.model.sha256)):
                raise ValueError('记录已更新或属于其他设备，请重新核对姿态')
            snapshot = draft['snapshot']
            if (snapshot['port'] != port or snapshot['ids'] != ids
                    or snapshot['torque'] != [1]*14 or snapshot['mouth_torque'] != 0):
                raise ValueError('保持反馈与当前串口或舵机状态不匹配')
            source = snapshot['source']
        else:
            snapshot = (backend.snapshot_pose(port, ids, angles) if mode == 'mujoco'
                        else backend.snapshot(port, ids))
            if snapshot.get('mouth_torque') != 0 or snapshot.get('torque') != [0]*14:
                raise ValueError('必须确认 14 个关节舵机及嘴部 ID 34 全部卸力')
            source = 'mujoco' if mode == 'mujoco' else 'rust-servo-probe-read-only'
        result = dict(time=snapshot.get('time', time.time()), port=port, ids=ids, angles_rad=angles,
                      pose=slot, snapshot=snapshot, source=source)
        with self.lock:
            if not self.connected or self.stop.is_set():
                raise ValueError('采集期间连接断开')
            if mode in ('local', 'ssh') and self.config.get('device_label') and 'host' in self.config:
                result['recall_identity'] = dict(sample_id=sample_id or uuid.uuid4().hex,
                    mode=mode, host=self.config['host'], device=self.config['device_label'], model=self.model.sha256)
            if slot == 'C':
                check_offsets(snapshot, calibration['mapping'])
                errors = []
                for joint, count, expected in zip(calibration['mapping'], snapshot['positions'], angles):
                    if min(abs(expected-q) for q in joint['reference_angles_rad']) < math.radians(1):
                        raise ValueError(f"{joint['joint']} 的验证角与 A、B 均需相差至少 1°")
                    actual = joint['sign']*(count-joint['zero'])*math.tau/4096
                    errors.append(math.degrees(actual-expected))
                result['verification'] = dict(errors_deg=errors, limit_deg=2.,
                                              passed=max(map(abs, errors)) <= 2.)
                calibration['holdout'] = result['verification']
            else:
                self.profile['quality'].pop('servo_calibration', None)
                self.captures['servo_calibration'] = None
            if slot != 'C' or not result['verification']['passed']:
                mount = self.captures['mount']
                if (any(c['reference_kind'] == 'servos' for c in mount)
                        or self.profile['quality'].get('mount', {}).get('used_servo_reference')):
                    self.captures['mount'] = [c for c in mount if c['reference_kind'] != 'servos']
                    self.captures['verification'] = []
                    self.profile['calibrated']['mount'] = False
                    self.profile['sensor_to_body_wxyz'] = [1., 0., 0., 0.]
                    self.profile['quality'].pop('mount', None)
            self.captures['servo_snapshots'] = [
                c for c in self.captures['servo_snapshots'] if c['pose'] not in (slot, 'C')]
            self.captures['servo_snapshots'].append(result)
            if 'hold_drafts' in self.captures:
                self.captures['hold_drafts'].pop(slot, None)
                if slot in ('A', 'B'):
                    self.captures['hold_drafts'].pop('C', None)
            self.save()
        return result

    def _three_pose_slots(self, request):
        section = self.captures.get('three_pose', {})
        poses = section.get('poses', {})
        if request.get('sample_ids') != {k: p['sample_id'] for k, p in poses.items()}:
            raise ValueError('三姿态记录已更新，请刷新后核对再操作')
        return poses

    def _save_three_pose(self, poses, result=None):
        # Publish only a complete update, and roll back the in-memory view if disk I/O fails.
        with self.lock:
            previous = self.captures.get('three_pose')
            self.captures['three_pose'] = dict(poses=poses, result=result)
            try:
                self.save()
            except Exception:
                if previous is None:
                    del self.captures['three_pose']
                else:
                    self.captures['three_pose'] = previous
                raise

    def capture_three_pose(self, request):
        if not self.operation.acquire(False):
            raise ValueError('请等待当前操作结束')
        try:
            with self.lock:
                poses = self._three_pose_slots(request)
                slot, port, run_id = request.get('pose'), request.get('port', '/dev/ttyS1'), request.get('run_id')
                if slot not in ('A', 'B', 'C') or (slot != 'A' and 'A' not in poses):
                    raise ValueError('请先采集零位 A，再采集 B 或 C')
                if 'is_endpoint' in request and (slot != 'B' or type(request['is_endpoint']) is not bool):
                    raise ValueError('is_endpoint 仅用于 B，须为布尔值')
                if not self.connected or self.config['mode'] not in ('ssh', 'local') or not self.model:
                    raise ValueError('请先连接实机并加载关节模型')
                if not isinstance(port, str) or not port.startswith('/dev/'):
                    raise ValueError('请选择有效的 UART 设备')
                if run_id is not None and (not isinstance(run_id, str) or not run_id):
                    raise ValueError('保持批次无效，请刷新')
                backend = self.backend
                ids = list(self.model.info()['suggested_ids'])
                identity = dict(device_label=self.config['device_label'], mode=self.config['mode'],
                                host=self.config['host'], port=port, model_sha256=self.model.sha256)
                if slot != 'A' and poses['A']['identity'] != identity:
                    raise ValueError('设备、模型或串口与姿态 A 不一致')
            if run_id:
                fb = backend.request('hold-measure', run_id=run_id)
            else:
                first = backend.request('snapshot', port=port, ids=ids, allow_signed=True)
                three_pose.validate_feedback(first, ids, port, None)
                fb = backend.request('snapshot', port=port, ids=ids, allow_signed=True)
            three_pose.validate_feedback(fb, ids, port, run_id)
            offsets = snapshot_offsets(fb)
            if not run_id and (snapshot_offsets(first) != offsets or
                    any(abs(a-b) > 4 for a, b in zip(first['positions'], fb['positions']))):
                raise ValueError('两轮全卸力读数不稳定，请扶稳机器人后重采')
            if slot != 'A' and offsets != poses['A']['feedback']['offset_bytes']:
                raise ValueError('舵机偏移寄存器与姿态 A 不一致，请重新核对')
            sample = dict(sample_id=uuid.uuid4().hex, time=time.time(), identity=identity,
                          counts=fb['positions'], feedback=fb,
                          angles_deg=([0]*len(ids) if slot == 'A' else [None]*len(ids)))
            if slot == 'B':
                sample['is_endpoint'] = request.get('is_endpoint', True)
            with self.lock:
                if backend is not self.backend or self.stop.is_set() or not self.connected:
                    raise ValueError('采集期间连接断开')
                self._save_three_pose({**({} if slot == 'A' else poses), slot: sample})
            return dict(sample_id=sample['sample_id'], counts=sample['counts'])
        finally:
            self.operation.release()

    def update_three_pose(self, request, solve=False):
        if not self.operation.acquire(False):
            raise ValueError('请等待当前操作结束')
        try:
            with self.lock:
                poses = self._three_pose_slots(request)
                if solve:
                    result = three_pose.solve(poses)
                    self._save_three_pose(poses, result)
                    return result
                slot = request.get('pose')
                if slot not in ('B', 'C') or slot not in poses:
                    raise ValueError('请先采集相应的 B 或 C 编码器反馈')
                angles = three_pose.checked_angles(request.get('angles_deg'))
                # Do not overwrite edits to the same captured column from another tab.
                if 'previous_angles_deg' in request and request['previous_angles_deg'] != poses[slot]['angles_deg']:
                    raise ValueError('这一列的角度已更新，请刷新后重新核对')
                self._save_three_pose({**poses, slot: dict(poses[slot], angles_deg=angles)})
                return dict(pose=slot, angles_deg=angles)
        finally:
            self.operation.release()

    def save_three_pose_directions(self, request):
        if not self.operation.acquire(False):
            raise ValueError('请等待当前操作结束')
        try:
            with self.lock:
                poses = self._three_pose_slots(request)
                slot = request.get('pose', 'B')
                if slot not in ('B', 'C') or slot not in poses:
                    raise ValueError('请先采集相应的 B 或 C 姿态')
                capture = poses[slot]
                previous_angles = request.get('previous_angles_deg')
                if slot == 'B' and 'previous_angles_deg' not in request:
                    previous_angles = request.get('previous_b_angles_deg')
                if ('previous_directions' not in request or request['previous_directions'] != capture.get('directions')
                        or ('directions' not in capture and previous_angles != capture['angles_deg'])):
                    raise ValueError(f'{slot} 的方向或参考角已在其他页面更新，请刷新后核对')
                directions = three_pose.checked_directions(request.get('directions'), slot)
                updated = {**poses, slot: dict(capture, directions=directions)}
                self._save_three_pose(updated, self.captures['three_pose'].get('result'))
                return dict(directions=directions)
        finally:
            self.operation.release()

    def export_three_pose_encoder(self):
        with self.lock:
            poses = self.captures.get('three_pose', {}).get('poses', {})
            if 'A' not in poses or 'B' not in poses:
                raise ValueError('请先采集 A 和 B')
            return copy.deepcopy(dict(three_pose.encoder_result(poses), session_id=self.session_id,
                                      poses=three_pose.poses_for_export(poses)))

    def export_three_pose(self):
        with self.lock:
            section = self.captures.get('three_pose', {})
            if not section.get('result'):
                raise ValueError('请先计算三姿态标定结果')
            return copy.deepcopy(dict(section['result'], session_id=self.session_id,
                                      poses=three_pose.poses_for_export(section['poses'])))

    def _range_mapping(self):
        cal = self.profile['quality'].get('servo_calibration') or {}
        if (not self.model or cal.get('holdout', {}).get('passed') is not True
                or cal.get('device_label') != self.profile['device_label']
                or cal.get('simulated') is not self.profile['demo']
                or cal.get('model_sha256') != self.model.sha256):
            raise ValueError('请先完成同一设备和模型的 A/B 标定及 C 验证')
        rows = cal.get('mapping')
        if not isinstance(rows, list) or len(rows) != len(NAMES):
            raise ValueError('关节映射不完整')
        for row, name, sid in zip(rows, NAMES, SUGGESTED_IDS):
            if (not isinstance(row, dict) or row.get('joint') != name or row.get('id') != sid
                    or type(row.get('zero')) is not int or not 0 <= row['zero'] <= 4095
                    or type(row.get('sign')) is not int or row['sign'] not in (-1, 1)):
                raise ValueError('关节名称、ID、零位或方向无效')
        return cal

    @staticmethod
    def _joint_range(row, endpoints):
        angles = {}
        for side, point in endpoints.items():
            count = point.get('count') if isinstance(point, dict) else None
            if side not in ('min', 'max') or type(count) is not int or not 0 <= count <= 4095:
                raise ValueError('端点编码器计数无效')
            angles[side] = row['sign'] * (count - row['zero']) * math.tau / 4096
        if len(angles) < 2:
            return None
        if angles['min'] >= angles['max']:
            raise ValueError('下限必须小于上限，请核对模型方向及计数回绕；本次未保存')
        return [angles['min'], angles['max']]

    def capture_servo_endpoint(self, request):
        if not self.operation.acquire(False):
            raise ValueError('已有采集进行中')
        try:
            with self.lock:
                cal = self._range_mapping()
                mode = self.config['mode'] if self.connected else None
                port = request.get('port')
                if (mode not in ('local', 'ssh', 'mujoco') or port != cal.get('port')
                        or (mode == 'mujoco') != cal['simulated']):
                    raise ValueError('请连接标定时使用的设备、数据源和 UART')
                side, name = request.get('endpoint'), request.get('joint')
                if name not in NAMES or side not in ('min', 'max'):
                    raise ValueError('关节或端点无效')
                index = NAMES.index(name)
                row, backend = cal['mapping'][index], self.backend
            ids = list(SUGGESTED_IDS)
            if mode == 'mujoco':
                angle = vector([request.get('angle_rad')], 1)[0]
                lo, hi = self.model.limits[name]
                if not lo <= angle <= hi:
                    raise ValueError('仿真端点角度超出模型关节范围')
                pose = [r['reference_angle_rad'] for r in cal['mapping']]
                pose[index] = angle
                snapshot = backend.snapshot_pose(port, ids, pose)
            else:
                snapshot = backend.snapshot(port, ids)
            if (snapshot.get('ids') != ids or (mode != 'mujoco' and snapshot.get('port') != port)
                    or snapshot.get('torque') != [0]*14 or snapshot.get('mouth_torque') != 0
                    or len(snapshot.get('positions', [])) != 14):
                raise ValueError('舵机回读不完整或仍带扭矩')
            point = dict(count=snapshot['positions'][index], time=time.time())
            check_offsets(snapshot, cal['mapping'])
            with self.lock:
                if not self.connected or self.stop.is_set():
                    raise ValueError('采集期间连接断开')
                endpoints = dict(row.get('endpoints', {}))
                endpoints[side] = point
                limits = self._joint_range(row, endpoints)
                row['endpoints'] = endpoints
                row['range_rad'] = limits
                self.save()
                return dict(joint=name, endpoint=side, count=point['count'], range_rad=limits)
        finally:
            self.operation.release()

    def export_servo_ranges(self):
        with self.lock:
            cal = self._range_mapping()
            joints = []
            for row in cal['mapping']:
                points = row.get('endpoints') or {}
                limits = self._joint_range(row, points)
                if limits is None:
                    raise ValueError(f"{row['joint']} 尚未采齐两个端点")
                model_limits = self.model.limits[row['joint']]
                valid = [max(limits[0], model_limits[0]), min(limits[1], model_limits[1])]
                if valid[0] >= valid[1]:
                    raise ValueError(f"{row['joint']} 实测范围与 MJCF 无有效交集")
                joints.append(dict(joint=row['joint'], id=row['id'], zero_count=row['zero'],
                                   sign=row['sign'], range_rad=limits,
                                   valid_range_rad=valid, offset_bytes=row.get('offset_bytes'),
                                   endpoint_counts=[points[k]['count'] for k in ('min', 'max')]))
            return dict(schema='axeva_tool.servo_ranges', schema_version=1, units='rad',
                        counts_per_turn=4096, device_label=cal['device_label'], port=cal['port'],
                        source=cal['source'], simulated=cal['simulated'],
                        model_sha256=self.model.sha256, joints=joints)

    def export_robot_calibration(self):
        with self.lock:
            ranges = self.export_servo_ranges()
            joints = ranges['joints']
            snapshot_offsets(dict(offset_bytes=[j['offset_bytes'] for j in joints]))
            p = self.profile
            checks = self.captures['verification']
            if not all(p['calibrated'].values()) or not checks or not checks[-1]['result']['passed']:
                raise ValueError('请完成 IMU 标定并通过独立姿态验证')
            return dict(schema_version=1, status='calibrated', simulated=ranges['simulated'],
                        intended_use='offline_test_only' if ranges['simulated'] else 'supported_board_control',
                        device_label=ranges['device_label'], model_sha256=ranges['model_sha256'],
                        joint_zero_reference=dict(method='two_external_poses', signs_measured=True),
                        imu=dict(body_from_sensor_wxyz=p['sensor_to_body_wxyz'],
                                 gyro_bias_sensor_rad_s=p['gyro_bias_rad_s'],
                                 accel_matrix=p['accel_matrix'], accel_offset=p['accel_offset']),
                        joints=[dict(id=j['id'], name=j['joint'], zero_count=j['zero_count'],
                                     sign=j['sign'], safe_range_rad=j['range_rad'],
                                     simulation_range_rad=self.model.limits[j['joint']],
                                     policy_goal_range_rad=j['valid_range_rad'],
                                     offset_bytes=j['offset_bytes']) for j in joints])

    def solve_servo_zero(self, request):
        if not self.operation.acquire(False):
            raise ValueError('已有采集进行中')
        try:
            return self._solve_servo_zero(request)
        finally:
            self.operation.release()

    def _solve_servo_zero(self, request):
        with self.lock:
            if not self.connected or self.config['mode'] not in ('ssh', 'local', 'mujoco'):
                raise ValueError('请先连接 MuJoCo、SSH 或本机 Linux 数据源')
            if self.model is None:
                raise ValueError('未加载 Axeva MJCF 模型')
            ids = request.get('ids')
            if ids != list(self.model.info()['suggested_ids']):
                raise ValueError('ID 列表不符合当前 MJCF actuator 顺序')
            if any(k in self.captures.get('hold_drafts', {}) for k in ('A', 'B')):
                raise ValueError('请先填写已记录的 A/B 姿态实测角度')
            poses = {c['pose']: c for c in self.captures['servo_snapshots']}
            measurements = [poses[k] for k in ('A', 'B') if k in poses]
            if len(measurements) != 2:
                raise ValueError('先完成两次外部参考姿态的舵机位置采集')
            if any(capture['ids'] != ids for capture in measurements):
                raise ValueError('两次姿态采集的舵机 ID 顺序不一致，请重新采集')
            mode = self.config['mode']
            sources = ('mujoco',) if mode == 'mujoco' else ('rust-servo-probe-read-only', 'servo-probe/holding')
            if any(capture['snapshot'].get('source', capture['source']) not in sources
                   for capture in measurements):
                raise ValueError('两次姿态采集的数据来源与当前连接不匹配')
            if measurements[0]['port'] != measurements[1]['port']:
                raise ValueError('两次姿态必须使用同一串口')
        raw_measurements = [dict(angles_rad=capture['angles_rad'],
                                 positions=capture['snapshot']['positions'])
                            for capture in measurements]
        offsets = snapshot_offsets(measurements[0]['snapshot'])
        if offsets != snapshot_offsets(measurements[1]['snapshot']):
            raise ValueError('A/B 的舵机偏移寄存器不一致，请重新采集')
        result = self.model.calibrate_servo_mapping(
            ids, raw_measurements, request.get('reference_confirmed') is True)
        for row, offset in zip(result['mapping'], offsets):
            row['offset_bytes'] = offset
        result.update(dict(source=self.config['mode'], simulated=self.config['mode'] == 'mujoco',
                           port=measurements[0]['port'],
                           device_label=self.profile['device_label']))
        with self.lock:
            self.captures['servo_snapshots'] = measurements
            self.profile['quality']['servo_calibration'] = result
            self.captures['servo_calibration'] = result
            self.save()
        return result

    def _capture_job(self, request):
        try:
            kind = request['kind']
            expected, reference = (self._mount_reference(request)
                                   if kind in ('mount', 'verify') else (None, None))
            is_mujoco = self.config['mode'] == 'mujoco'
            if is_mujoco:
                if request.get('reference') in ('angles', 'servos'):
                    actual_joints = vector(request.get('joint_angles_rad'), 14)
                    self.backend.set_joint_pose(actual_joints)
                    self.backend.align_supported_pose()
                else:
                    self.backend.set_pose(face=request.get('face') if kind == 'face' else None,
                                          angles=request.get('rpy_deg', (0., 0.)),
                                          heading=request.get('heading', 0))
            samples = self.samples()
            stats = statistics_for(samples)
            capture = dict(**stats, time=time.time(), capture_id=uuid.uuid4().hex,
                           seq_start=samples[0]['seq'], seq_end=samples[-1]['seq'], samples=samples)
            if reference and 'snapshot' in reference:
                after = (self.backend.snapshot_pose(reference['port'], reference['ids'],
                                                    request['joint_angles_rad'])
                         if is_mujoco else
                         self.backend.snapshot(reference['port'], reference['ids']))
                if any(abs(a-b) > 8 for a, b in zip(after['positions'], reference['snapshot']['positions'])):
                    raise ValueError('采集前后关节位置变化超过 8 计数，请扶稳后重试')
                reference['after'] = after
            with self.lock:
                profile = copy.deepcopy(self.profile)
                if kind == 'gyro':
                    capture['label'] = dict(task='gyro_bias', pose='stationary', split='calibration',
                                            frame='sensor', reference_quality='stationarity_assumed',
                                            truth=dict(angular_velocity_rad_s=[0., 0., 0.]))
                    profile['gyro_bias_rad_s'] = stats['mean']['angular_velocity_rad_s']
                    profile['calibrated']['gyro'] = True
                    profile['quality']['gyro'] = {k: v for k, v in stats.items() if k != 'mean'}
                    self.captures['gyro'] = capture
                elif kind == 'face':
                    face = request['face']
                    if math.degrees(angle(stats['mean']['acceleration_m_s2'], FACES[face])) > 15:
                        raise ValueError(f'当前不是 {face} 朝上，请按传感器坐标摆放')
                    capture['label'] = dict(task='accelerometer_six_face', pose=face.upper(),
                                            split='calibration', frame='sensor',
                                            reference_quality='nominal_axis_alignment',
                                            truth=dict(specific_force_m_s2=FACES[face]))
                    faces = dict(self.captures['faces'], **{face: capture})
                    if len(faces) == 6:
                        matrix, offset, quality = fit_accel(faces)
                        profile['accel_matrix'], profile['accel_offset'] = matrix, offset
                        profile['quality']['accel'], profile['calibrated']['accel'] = quality, True
                    else:
                        profile['calibrated']['accel'] = False
                    # Any face replacement invalidates mounting and verification.
                    profile['calibrated']['mount'] = False
                    profile['sensor_to_body_wxyz'] = [1., 0., 0., 0.]
                    profile['quality'].pop('mount', None)
                    self.captures['mount'], self.captures['verification'] = [], []
                    self.captures['faces'] = faces
                elif kind == 'mount':
                    if not profile['calibrated']['accel']:
                        raise ValueError('先完成六面标定，再采集安装姿态')
                    capture.update(expected=expected, reference=reference, heading=request['heading'],
                                   reference_kind=request.get('reference', 'manual'))
                    capture['label'] = dict(task='sensor_to_body_mount', pose='static_tilt',
                                            split='calibration', frame='body',
                                            heading_deg=request['heading'],
                                            reference_kind=request.get('reference', 'manual'),
                                            truth=dict(specific_force_m_s2=expected))
                    self.captures['mount'].append(capture)
                    profile['calibrated']['mount'] = False
                else:
                    if not all(profile['calibrated'].values()):
                        raise ValueError('先完成零偏、六面和安装标定，再独立验证')
                    capture.update(expected=expected, reference=reference,
                                   reference_kind=request.get('reference', 'manual'))
                    capture['label'] = dict(task='static_calibration_holdout',
                                            pose='independent_tilt', split='holdout', frame='body',
                                            reference_quality='independent_inclinometer',
                                            truth=dict(angular_velocity_rad_s=[0., 0., 0.],
                                                       specific_force_m_s2=expected))
                    capture['result'] = verify_static(samples, profile, expected)
                    if is_mujoco:
                        capture['label']['reference_quality'] = 'mujoco_fixture_pose'
                        capture['result']['mujoco'] = dict(
                            injected_error=self.identity['injected_error'],
                            servo_encoder=self.identity['virtual_servo_encoder'])
                    self.captures['verification'].append(capture)
                if kind in ('gyro', 'mount'):
                    self.captures['verification'] = []
                self.profile = profile
                self.save()
                self.job = dict(state='done', kind=kind, error='')
        except Exception as error:
            with self.lock:
                self.job = dict(state='error', kind=request['kind'], error=str(error))
        finally:
            self.operation.release()

    def solve_mount(self):
        if not self.operation.acquire(False):
            raise ValueError('请等待采集完成')
        try:
            with self.lock:
                q, quality = fit_mount(self.captures['mount'], self.profile)
                quality['used_servo_reference'] = any(
                    c['reference_kind'] == 'servos' for c in self.captures['mount'])
                self.profile['sensor_to_body_wxyz'] = q
                self.profile['calibrated']['mount'] = True
                self.profile['quality']['mount'] = quality
                self.captures['verification'] = []
                self.save()
        finally:
            self.operation.release()

    def undo_mount(self):
        if not self.operation.acquire(False):
            raise ValueError('请等待采集完成')
        try:
            with self.lock:
                if self.captures['mount']:
                    self.captures['mount'].pop()
                self.profile['calibrated']['mount'] = False
                self.profile['quality'].pop('mount', None)
                self.captures['verification'] = []
                self.save()
        finally:
            self.operation.release()

    def import_profile(self, profile):
        if not self.operation.acquire(False):
            raise ValueError('请等待采集完成')
        try:
            with self.lock:
                if self.connected:
                    raise ValueError('请先断开，再导入参数')
                p = validate_profile(profile)
                if self.profile['device_label'] and (p['device_label'] != self.profile['device_label']
                                                     or p['demo'] != self.profile['demo']):
                    raise ValueError('设备标识或演示/实机来源不匹配，请先新建会话')
                self.profile = p
                self.metadata = session_metadata({})
                self.captures = dict(gyro=None, faces={}, mount=[], verification=[],
                                     servo_snapshots=[], servo_calibration=None)
                self.history.clear()
                self.recording.clear()
                self.config, self.identity, self.job = None, None, None
                self.session_id, self.started = uuid.uuid4().hex, time.time()
                self.save()
        finally:
            self.operation.release()

    def demo_pose(self, request):
        with self.lock:
            if self.operation.locked():
                raise ValueError('采集中不能切换演示姿态')
            if not self.connected or not isinstance(self.backend, Demo):
                raise ValueError('此操作仅用于演示模式')
            # Demo controls move the synthetic SENSOR; they never command hardware.
            if request.get('face'):
                if request['face'] not in FACES:
                    raise ValueError('无效演示朝向')
                self.backend.set_pose(unit(FACES[request['face']]),
                                      moving=request.get('moving') is True,
                                      freeze=request.get('freeze') is True)
            else:
                roll, pitch = vector(request.get('rpy_deg'), 2)
                body_up = rotate(conj(rpy(math.radians(roll), math.radians(pitch))), [0., 0., 1.])
                self.backend.set_pose(body_up, body=True,
                                      moving=request.get('moving') is True,
                                      freeze=request.get('freeze') is True)

    def export(self):
        with self.lock:
            return copy.deepcopy(dict(version=1, session_id=self.session_id, created_at=self.started,
                                      metadata=self.metadata,
                                      source=self.config, identity=self.identity, profile=self.profile,
                                      model=self.model.info() if self.model else None,
                                      captures=self.captures))

    def save(self):
        self.out_dir.mkdir(parents=True, exist_ok=True)
        path = self.out_dir / ('survey-'+self.session_id+'.json')
        temporary = path.with_suffix('.pending')
        temporary.write_text(json.dumps(self.export(), ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
        temporary.replace(path)

    def csv(self):
        with self.lock:
            samples, profile = list(self.recording), copy.deepcopy(self.profile)
            metadata = copy.deepcopy(self.metadata)
            captures = ([self.captures['gyro']] if self.captures['gyro'] else [])
            captures += list(self.captures['faces'].values())
            captures += list(self.captures['mount']) + list(self.captures['verification'])
            labels = {}
            for capture in captures:
                label = capture.get('label', {})
                for seq in range(capture.get('seq_start', 0), capture.get('seq_end', -1)+1):
                    labels[seq] = (capture.get('capture_id', ''), label)
        out = io.StringIO()
        writer = csv.writer(out)
        writer.writerow(['seq', 'wall_time_unix_s', 'host_monotonic_s', 'sample_count', 'temperature_c',
                         'metadata_json', 'capture_id', 'label_task', 'label_pose', 'label_split', 'label_frame',
                         'label_truth_json', 'label_context_json', *['raw_a'+x+'_counts' for x in 'xyz'],
                         *['raw_w'+x+'_counts' for x in 'xyz'], *['sensor_a'+x+'_m_s2' for x in 'xyz'],
                         *['sensor_w'+x+'_rad_s' for x in 'xyz'], *['corrected_a'+x+'_m_s2' for x in 'xyz'],
                         *['corrected_w'+x+'_rad_s' for x in 'xyz'], 'corrected_frame', 'demo'])
        for s in samples:
            c = corrected(s, profile, profile['calibrated']['mount'])
            capture_id, label = labels.get(s['seq'], ('', {}))
            writer.writerow([s['seq'], s['wall_time'], s['host_time'], s['timestamp_count'],
                             s['temperature_c'],
                             json.dumps(metadata, separators=(',', ':'), allow_nan=False),
                             capture_id, label.get('task', ''), label.get('pose', ''),
                             label.get('split', ''), label.get('frame', ''),
                             json.dumps(label.get('truth', {}), separators=(',', ':'), allow_nan=False),
                             json.dumps(label, separators=(',', ':'), allow_nan=False),
                             *s['raw_acceleration'], *s['raw_angular_velocity'], *s['acceleration_m_s2'],
                             *s['angular_velocity_rad_s'], *c['acceleration_m_s2'], *c['angular_velocity_rad_s'],
                             'body' if profile['calibrated']['mount'] else 'sensor', profile['demo']])
        return out.getvalue()

    def state(self, since=0):
        with self.lock:
            latest = copy.deepcopy(self.history[-1]) if self.history else None
            p = copy.deepcopy(self.profile)
            diagnostics = dict(age_s=None, effective_hz=0., constant_raw=False, warmup_s=0.)
            if latest:
                recent = list(self.history)[-100:]
                span = recent[-1]['host_time']-recent[0]['host_time']
                diagnostics.update(age_s=time.monotonic()-latest['host_time'],
                                   effective_hz=(len(recent)-1)/span if span else 0.,
                                   warmup_s=latest['host_time']-(self.connected_at or latest['host_time']),
                                   constant_raw=len(recent) >= 30 and len({
                                       (tuple(s['raw_acceleration']), tuple(s['raw_angular_velocity'])) for s in recent}) == 1)
            section = self.captures.get('three_pose', {})
            poses = section.get('poses', {})
            return dict(connected=self.connected, error=self.error, imu_error=self.imu_error if self.connected else '',
                        config=self.config, identity=self.identity,
                        metadata=self.metadata, demo_enabled=self.demo_enabled, servo_calibration=self.servo_calibration,
                        mujoco_enabled=self.mujoco_enabled, local_enabled=sys.platform.startswith('linux'),
                        servo_poses={c['pose']: dict(angles=c['angles_rad'], counts=c['snapshot']['positions'])
                                     for c in self.captures['servo_snapshots']},
                        recall_targets={slot: target['sample_id'] for slot in ('A', 'B', 'C')
                                        if (target := self._recall_target(slot))},
                        three_pose=dict(supports_direction_reference=True,
                                        poses={k: {f: v[f] for f in ('sample_id', 'counts', 'angles_deg', 'directions', 'is_endpoint')
                                                    if f in v} for k, v in poses.items()},
                                        result=copy.deepcopy(section.get('result')),
                                        encoder_result=three_pose.encoder_result(poses) if poses else None),
                        pose_hold=self.pose_hold.copy() if self.connected else dict(phase='offline'),
                        hold_drafts={slot: dict(sample_id=d['sample_id'], counts=d['snapshot']['positions'])
                                     for slot, d in self.captures.get('hold_drafts', {}).items()},
                        profile=p, latest=latest,
                        corrected=corrected(latest, p, p['calibrated']['mount']) if latest else None,
                        diagnostics=diagnostics, job=self.job,
                        chart=[dict(seq=s['seq'], time=s['host_time'],
                                    **corrected(s, p, p['calibrated']['mount']))
                               for s in self.history if s['seq'] > since][-300:],
                        faces={name: {k: v for k, v in c.items() if k != 'samples'}
                               for name, c in self.captures['faces'].items()},
                        mount=[{k: v for k, v in c.items() if k != 'samples'} for c in self.captures['mount']],
                        verification=[c['result'] for c in self.captures['verification']],
                        recorded_samples=len(self.recording), recording_limit=50000,
                        model=self.model.info() if self.model else None)
