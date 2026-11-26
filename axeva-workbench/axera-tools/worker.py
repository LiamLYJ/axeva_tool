#!/usr/bin/env python3
"""Memory-only RPC bridge to the AX Linux IMU and servo probe binaries."""
import json
import math
import os
from pathlib import Path
import select
import subprocess
import sys
import threading
import time

SAMPLE_LIMIT = 1_000_000_000
SAMPLE_HZ = 50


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


def servo_from_result(servo_id, result, read_position=True):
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
    if type(position) is not int or not 0 <= position <= 4095:
        raise ValueError(f'HD-1910 ID {servo_id} position is outside 0..4095')
    offset = inspect_value(result, 0x1F)
    if (not isinstance(offset, list) or len(offset) != 2
            or any(type(v) is not int or not 0 <= v <= 255 for v in offset)):
        raise ValueError(f'HD-1910 ID {servo_id} invalid position offset')
    return dict(id=servo_id, torque=torque[0], position=position, offset_bytes=offset, result=result)


class ProbeWorker:
    def __init__(self):
        self.binary_dir = None
        self.imu = None
        self.condition = threading.Condition()
        self.latest = None
        self.stream_error = ''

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
        if self.imu is not None:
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
        if not imu_probe.is_file() or not os.access(imu_probe, os.X_OK):
            raise ValueError(f'missing executable {imu_probe}; install the AX Rust probes first')
        self.imu = subprocess.Popen(
            [str(imu_probe), '--bus', bus, '--address', hex(address),
             '--samples', str(SAMPLE_LIMIT), '--hz', str(SAMPLE_HZ)],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            bufsize=0)
        try:
            event = self._read_imu_event(12.)
            if event.get('event') != 'identity' or event.get('who_am_i') != 5:
                raise ValueError('imu-probe did not confirm QMI8658A WHO_AM_I 0x05')
            threading.Thread(target=self._stream, daemon=True).start()
            return dict(who_am_i=event['who_am_i'], revision=event['revision'],
                        bus=event.get('bus', bus), address=event.get('address', address),
                        rust_probe=str(imu_probe))
        except BaseException:
            self.close()
            raise

    def _stream(self):
        # Drain the independent probe even during a long UART scan.
        try:
            while self.imu is not None:
                event = self._read_imu_event(2.)
                sample = sample_from_event(event)
                sample['probe_elapsed_us'] = event['elapsed_us']
                with self.condition:
                    self.latest = sample
                    self.condition.notify_all()
        except Exception as error:
            with self.condition:
                self.stream_error = str(error)
                self.condition.notify_all()

    def sample(self):
        with self.condition:
            previous = self.latest
            if not self.condition.wait_for(lambda: self.latest is not previous or self.stream_error, 2.):
                raise TimeoutError('imu-probe fresh sample timeout')
            if self.stream_error:
                raise ValueError(self.stream_error)
            return self.latest

    def _read_servo(self, servo_id, port, read_position=True):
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
        return servo_from_result(servo_id, result, read_position)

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
        import fcntl
        lock_dir = Path('/root/axeva_fw/tmp/standing')
        lock_dir.mkdir(parents=True, exist_ok=True)
        with (lock_dir/'stand.lock').open('a+') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            servos = [self._read_servo(servo_id, port) for servo_id in ids]
            mouth = self._read_servo(34, port, read_position=False)
        return dict(positions=[servo['position'] for servo in servos],
                    offset_bytes=[servo['offset_bytes'] for servo in servos],
                    torque=[servo['torque'] for servo in servos],
                    mouth_torque=mouth['torque'], ids=ids, port=port,
                    duration_s=time.monotonic()-started, probe='servo-probe',
                    reads=[servo['result'] for servo in servos], mouth_read=mouth['result'])

    def close(self):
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
    worker = ProbeWorker()
    try:
        for line in sys.stdin:
            try:
                request = json.loads(line)
                action = request.get('action')
                if action == 'connect':
                    result = worker.connect(request)
                elif action == 'sample':
                    result = worker.sample()
                elif action == 'snapshot' and worker.imu is not None:
                    result = worker.snapshot(request)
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
