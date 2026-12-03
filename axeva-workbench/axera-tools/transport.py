"""Explicit demo / local Linux / SSH transports. No shell=True or saved credentials."""
import json
import math
from pathlib import Path
from queue import Empty, Queue
import random
import shlex
import shutil
import subprocess
import sys
import threading
import time

from calibration import G
from math3d import conj, rotate, rpy


class Worker:
    def __init__(self, config, *, servo_calibration=False):
        self.servo_calibration = servo_calibration
        self.config, self.process, self.lock = config, None, threading.RLock()

    def open(self):
        path = Path(__file__).with_name('worker.py')
        flags = ['--servo-calibration'] if self.servo_calibration else []
        if self.config['mode'] == 'ssh':
            host = self.config['host']
            if isinstance(host, str):
                host = host.strip()
            if not isinstance(host, str) or not host or host.startswith('-') or any(c.isspace() for c in host):
                raise ValueError('SSH 目标必须是 host 别名或 user@host')
            ssh = shutil.which('ssh')
            if not ssh:
                raise ValueError('找不到 OpenSSH 客户端，请先确认终端可运行 ssh -V')
            command = [ssh, '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
                       '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=2',
                       '--', host, shlex.join(['python3', '-X', 'utf8', '-u',
                                               '-c', path.read_text(encoding='utf-8'), *flags])]
        else:
            if not sys.platform.startswith('linux'):
                raise ValueError('本机 i2c-dev 需要 Linux；电脑可使用 SSH 连接 AX')
            command = [sys.executable, '-u', str(path), *flags]
        process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE)
        self.process = process
        self.replies = Queue()
        self.diagnostic = bytearray()
        self.diagnostic_lock = threading.Lock()
        self.stdout_reader = threading.Thread(
            target=self._read_replies, args=(process.stdout,), daemon=True)
        self.stderr_reader = threading.Thread(
            target=self._read_diagnostics, args=(process.stderr,), daemon=True)
        self.stdout_reader.start()
        self.stderr_reader.start()
        try:
            return self.request('connect', bus=self.config['bus'], address=self.config['address'],
                                binary_dir=self.config['probe_dir'])
        except BaseException:
            self.close()
            raise

    def _read_replies(self, stream):
        try:
            while True:
                line = stream.readline(65537)
                self.replies.put(line)
                if not line or len(line) > 65536 or not line.endswith(b'\n'):
                    return
        except (OSError, ValueError):
            self.replies.put(b'')

    def _read_diagnostics(self, stream):
        try:
            while chunk := stream.read1(4096):
                with self.diagnostic_lock:
                    self.diagnostic.extend(chunk)
                    del self.diagnostic[:-4096]
        except (OSError, ValueError):
            pass

    def _diagnostic_text(self):
        with self.diagnostic_lock:
            return bytes(self.diagnostic).decode(errors='replace').strip()[-1000:]

    def request(self, action, **values):
        with self.lock:
            process = self.process
            if process is None:
                raise ConnectionError('设备助手未运行')
            if process.poll() is not None:
                raise ConnectionError('设备助手未运行：'+self._diagnostic_text())
            try:
                process.stdin.write((json.dumps(dict(action=action, **values))+'\n').encode())
                process.stdin.flush()
                timeout = 12. if action == 'connect' else 45. if action == 'snapshot' else 8.
                line = self.replies.get(timeout=timeout)
                if not line:
                    raise ConnectionError('设备助手已断开')
                if len(line) > 65536 or not line.endswith(b'\n'):
                    raise ConnectionError('设备助手返回了超长或不完整的响应')
                reply = json.loads(line)
                if not isinstance(reply, dict) or not ('error' in reply or 'result' in reply):
                    raise ValueError('设备助手响应格式无效')
            except (Empty, OSError, ValueError, ConnectionError) as error:
                self.close()
                detail = self._diagnostic_text()
                message = '设备助手超时' if isinstance(error, Empty) else str(error)
                raise ConnectionError(message + (f'：{detail}' if detail else '')) from error
            if 'error' in reply:
                raise ValueError(reply['error'])
            return reply['result']

    def sample(self):
        return self.request('sample')

    def snapshot(self, port, ids):
        return self.request('snapshot', port=port, ids=ids)

    def close(self):
        with self.lock:
            process, self.process = self.process, None
            if process is None:
                return
            # EOF closes the remote worker and releases its device descriptors.
            try:
                process.stdin.close()
                process.wait(timeout=1.)
            except (OSError, subprocess.TimeoutExpired):
                process.terminate()
                try:
                    process.wait(timeout=1.)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=1.)
            finally:
                self.stdout_reader.join(timeout=1.)
                self.stderr_reader.join(timeout=1.)
                process.stdout.close()
                process.stderr.close()


class Demo:
    def __init__(self, config):
        self.count, self.rng, self.started = 0, random.Random(8658), time.monotonic()
        self.pose = [0., 0., 1.]
        self.moving, self.freeze = False, False
        self.mount = rpy(math.radians(4.), math.radians(-7.), math.radians(12.))
        self.kind = 'sensor'

    def open(self):
        return dict(who_am_i=5, revision=0x7c, demo=True)

    def set_pose(self, vector, body=False, moving=False, freeze=False):
        self.pose, self.kind = list(vector), 'body' if body else 'sensor'
        self.moving, self.freeze = moving, freeze

    def sample(self):
        self.count = (self.count+2) % (1 << 24)
        a = rotate(conj(self.mount), self.pose) if self.kind == 'body' else self.pose
        vibration = .6*math.sin(self.count*.6) if self.moving else 0.
        noise = lambda sigma: 0. if self.freeze else self.rng.gauss(0., sigma)
        accel = [(x*G/scale)+bias+noise(.012)+vibration
                 for x, scale, bias in zip(a, [1.02, .98, 1.01], [.18, -.12, .09])]
        gyro = [bias+noise(.001)+vibration for bias in [.012, -.008, .006]]
        raw_a = [round(x*4096/G) for x in accel]
        raw_w = [round(math.degrees(x)*16) for x in gyro]
        return dict(timestamp_count=self.count, temperature_c=27.+.02*math.sin(self.count*.01),
                    raw_acceleration=raw_a, raw_angular_velocity=raw_w,
                    acceleration_m_s2=[x*G/4096 for x in raw_a],
                    angular_velocity_rad_s=[math.radians(x/16) for x in raw_w])

    def snapshot(self, port, ids):
        raise ValueError('演示模式请使用手动参考姿态；真实关节采集需要连接 AX')

    def close(self):
        pass
