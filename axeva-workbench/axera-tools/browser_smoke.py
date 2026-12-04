#!/usr/bin/env python3
"""Optional real-Chrome workflow smoke test, stdlib only; never connects hardware."""
import argparse
import base64
import hashlib
from http.server import ThreadingHTTPServer
import json
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import tempfile
import threading
import time
from urllib.parse import urlsplit

from model import DEFAULT_MODEL, PROJECT_ROOT, Model
from server import handler
from session import Session


class CDP:
    """Minimal RFC6455 client for Chrome's local DevTools socket."""
    def __init__(self, url):
        address = urlsplit(url)
        self.socket = socket.create_connection((address.hostname, address.port), timeout=70)
        key = base64.b64encode(os.urandom(16)).decode()
        request = (f'GET {address.path} HTTP/1.1\r\nHost: {address.netloc}\r\n'
                   f'Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n'
                   'Sec-WebSocket-Version: 13\r\n\r\n')
        self.socket.sendall(request.encode())
        response = bytearray()
        while not response.endswith(b'\r\n\r\n'):
            response.extend(self.socket.recv(1))
        expected = base64.b64encode(hashlib.sha1((key+'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest())
        if b' 101 ' not in response or expected not in response:
            raise RuntimeError('Chrome DevTools handshake failed')
        self.counter, self.session, self.errors = 0, None, []

    def read(self, length):
        out = bytearray()
        while len(out) < length:
            chunk = self.socket.recv(length-len(out))
            if not chunk:
                raise ConnectionError('Chrome disconnected')
            out.extend(chunk)
        return bytes(out)

    def send(self, payload, opcode=1):
        mask = os.urandom(4)
        size = len(payload)
        header = bytes([0x80 | opcode, 0x80 | min(size, 126)])
        if size >= 126:
            header += struct.pack('!H', size)
        self.socket.sendall(header+mask+bytes(value ^ mask[i % 4] for i, value in enumerate(payload)))

    def receive(self):
        fragments = bytearray()
        while True:
            first, second = self.read(2)
            size = second & 127
            if size == 126:
                size = struct.unpack('!H', self.read(2))[0]
            elif size == 127:
                size = struct.unpack('!Q', self.read(8))[0]
            mask = self.read(4) if second & 128 else None
            chunk = self.read(size)
            if mask:
                chunk = bytes(value ^ mask[i % 4] for i, value in enumerate(chunk))
            if first & 15 == 9:
                self.send(chunk, 10)
                continue
            if first & 15 == 8:
                raise ConnectionError('Chrome closed DevTools')
            if first & 15 in (0, 1):
                fragments.extend(chunk)
                if first & 128:
                    return json.loads(fragments)

    def call(self, method, params=None, attached=True):
        self.counter += 1
        message = dict(id=self.counter, method=method, params=params or {})
        if attached and self.session:
            message['sessionId'] = self.session
        self.send(json.dumps(message).encode())
        while True:
            reply = self.receive()
            if reply.get('method') == 'Runtime.exceptionThrown':
                self.errors.append(reply['params'])
            if reply.get('id') == self.counter:
                if 'error' in reply:
                    raise RuntimeError(reply['error'])
                return reply.get('result', {})


FLOW = r"""
(async () => {
  const wait = async (fn, label) => {
    const end = Date.now() + 10000;
    while (!fn()) {
      if (Date.now() > end) throw Error('Timeout: ' + label + ' / ' + document.getElementById('message').textContent);
      await new Promise(r => setTimeout(r, 50));
    }
  };
  const click = id => document.getElementById(id).click();
  const step = name => document.querySelector(`[data-step="${name}"]`).click();
  const capture = async (fn) => {
    fn();
    await wait(() => state?.job?.state === 'running', 'capture start');
    await wait(() => state?.job?.state !== 'running', 'capture end');
    if (state.job.state !== 'done') throw Error(state.job.error);
  };
  await wait(() => typeof state !== 'undefined' && state !== null, 'page load');
  step('records');
  await loadRepoArchive();
  if (repoEncoder) {
    const row = data => Array.from($('previewRows').rows).find(r => r.cells[0].firstChild?.textContent === 'ID ' + data.id);
    const joint = repoEncoder.joints.find(j => j.id === 33);
    if (row(joint)?.cells[1].textContent !== String(joint.zero_count) || $('repoEncoder').hidden) {
      throw Error('archived servo result missing');
    }
    for (const [id, expected] of [[11, [167, 4081, 453]], [12, [16, 3537, 105]], [13, [58, 353, 2859]]]) {
      const cells = row({id}).cells;
      if (!expected.every((value, i) => cells[i + 1].textContent === String(value))) throw Error('archived A/B/C phases');
    }
    const other = structuredClone(repoEncoder);
    other.joints.find(j => j.id === joint.id).zero_count++;
    const input = $('previewFile'), chosen = new DataTransfer();
    chosen.items.add(new File([JSON.stringify(other)], 'local-encoder.json', {type:'application/json'}));
    input.files = chosen.files;
    await input.onchange({target:input});
    if (row(joint).cells[1].textContent !== String(joint.zero_count+1) || state.connected) throw Error('preview isolation');
    click('restoreRepo');
    if (row(joint).cells[1].textContent !== String(joint.zero_count)) throw Error('archive restore');
  }
  step('connect');
  if (document.getElementById('mode').value !== (state.local_enabled ? 'local' : 'ssh')) throw Error('unexpected default hardware source');
  document.getElementById('mode').value = 'demo';
  document.getElementById('mode').dispatchEvent(new Event('change', {bubbles: true}));
  click('connect'); await wait(() => state.connected, 'demo connect');
  step('gyro');
  await capture(() => document.querySelector('[data-capture="gyro"]').click());
  step('accel');
  for (const face of ['x+', 'x-', 'y+', 'y-', 'z+', 'z-']) {
    await capture(() => document.querySelector(`[data-face="${face}"]`).click());
  }
  if (!state.profile.calibrated.accel) throw Error('accel not calibrated');
  step('mount');
  document.getElementById('referenceConfirmed').checked = true;
  for (const heading of [0, 180]) {
    document.getElementById('heading').value = heading;
    for (const [roll, pitch] of [[0, 0], [25, 0], [0, -25]]) {
      document.getElementById('roll').value = roll;
      document.getElementById('pitch').value = pitch;
      click('demoReference');
      await wait(() => document.getElementById('message').textContent === '演示传感器已设为参考姿态', 'demo pose');
      await capture(() => click('captureMount'));
    }
  }
  click('solveMount'); await wait(() => state.profile.calibrated.mount, 'mount solve');
  step('verify');
  document.getElementById('verifyReferenceConfirmed').checked = true;
  await api('/api/demo-pose', {rpy_deg: [12, -10]});
  await capture(() => click('captureVerify'));
  if (!state.verification.at(-1).passed) throw Error('verification failed');
  const exported = await (await fetch('/api/export/profile')).json();
  if (!exported.demo || !exported.calibrated.mount) throw Error('export wrong');
  const csv = await (await fetch('/api/export/csv')).text();
  if (!csv.includes('corrected_wx_rad_s')) throw Error('CSV wrong');
  await wait(() => robotView.meshes.size > 0, '3D model load');
  const mainFits = document.body.scrollHeight <= innerHeight;
  return {calibrated: exported.calibrated, verification: state.verification.at(-1),
          samples: state.recorded_samples, model: !!state.model, meshes: robotView.meshes.size,
          desktop_fits: mainFits, overflow: document.body.scrollWidth > innerWidth};
})()
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--chrome', default=shutil.which('google-chrome') or shutil.which('chromium'))
    parser.add_argument('--mujoco', action='store_true')
    args = parser.parse_args()
    if not args.chrome:
        parser.error('需要 Chrome/Chromium，或 --chrome 指定路径')
    artifacts = PROJECT_ROOT/'tmp/calibration-workbench-browser'
    artifacts.mkdir(parents=True, exist_ok=True)
    session = Session(Model(DEFAULT_MODEL) if DEFAULT_MODEL.is_file() else None,
                      artifacts/'records', demo_enabled=True, mujoco_enabled=args.mujoco)
    server = ThreadingHTTPServer(('127.0.0.1', 0), handler(session))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    with tempfile.TemporaryDirectory(dir=artifacts, prefix='chrome-') as profile:
        with (artifacts/'chrome.log').open('wb') as log:
            process = subprocess.Popen([args.chrome, '--headless=new', '--no-sandbox', '--disable-gpu',
                                        '--disable-dev-shm-usage', '--no-first-run', '--no-default-browser-check',
                                        '--enable-unsafe-swiftshader', '--use-gl=angle', '--use-angle=swiftshader',
                                        '--remote-debugging-port=0', '--window-size=1440,900',
                                        '--user-data-dir='+profile, 'about:blank'], stdout=log, stderr=log)
            cdp = None
            try:
                active = Path(profile)/'DevToolsActivePort'
                deadline = time.monotonic()+15
                while not active.is_file():
                    if time.monotonic() > deadline or process.poll() is not None:
                        raise RuntimeError('Chrome 启动失败，见 '+str(artifacts/'chrome.log'))
                    time.sleep(.1)
                port, path = active.read_text().splitlines()[:2]
                cdp = CDP(f'ws://127.0.0.1:{port}{path}')
                target = cdp.call('Target.createTarget', {'url': 'about:blank'}, False)['targetId']
                cdp.session = cdp.call('Target.attachToTarget', {'targetId': target, 'flatten': True}, False)['sessionId']
                cdp.call('Page.enable')
                cdp.call('Runtime.enable')
                cdp.call('Page.navigate', {'url': f'http://127.0.0.1:{server.server_port}/'})
                time.sleep(.5)
                flow = FLOW
                if args.mujoco:
                    begin = flow.index("  if (document.getElementById('mode')")
                    end = flow.index("  step('gyro');", begin)
                    flow = flow[:begin] + """
  await wait(() => state?.mujoco_enabled, 'MuJoCo enabled');
  if (document.getElementById('mode').value !== 'mujoco') throw Error('MuJoCo was not selected by default');
  await wait(() => !document.getElementById('connect').disabled, 'MuJoCo connect available');
  click('connect'); await wait(() => state.connected, 'MuJoCo connect');
  step('servo');
  for (const [pose, angle] of [['A', 0], ['B', .25], ['C', .12]]) {
    if (pose === 'C') {
      document.getElementById('servoReferenceConfirmed').checked = true;
      click('solveServoZero');
      await wait(() => state.profile.quality.servo_calibration, 'mapping');
    }
    document.getElementById('servoAngles'+pose).value = Array(14).fill(angle).join(', ');
    click('servoSnapshot'+pose);
    await wait(() => state.servo_poses[pose], 'servo '+pose);
  }
  if (!state.profile.quality.servo_calibration.holdout.passed) throw Error('servo holdout failed');
  for (const [button, value, side] of [['rangeMin', '-0.20', 'min'], ['rangeMax', '0.31', 'max']]) {
    document.getElementById('rangeSimAngle').value = value;
    click(button);
    await wait(() => state.profile.quality.servo_calibration.mapping[0].endpoints?.[side], 'endpoint ' + side);
  }
  await wait(() => document.getElementById('rangeResult').textContent.includes('完成 1/14'), 'range progress');
  await wait(() => document.getElementById('servoErrors').textContent.includes('C 验证通过'), 'servo result display');
  const servoText = document.getElementById('servoCalibrationResult').textContent;
  if (!servoText.includes('MuJoCo 虚拟编码器') || !servoText.includes('默认姿态计数')) {
    throw Error('servo result table is missing source or policy-default counts');
  }
  if (!document.getElementById('stepProgress').textContent.includes('舵机 已验证')) {
    throw Error('servo completion status is not shown');
  }
""" + flow[end:]
                    begin = flow.index("      click('demoReference');")
                    end = flow.index("      await capture", begin)
                    flow = flow[:begin] + flow[end:]
                    flow = '\n'.join(line for line in flow.splitlines() if "await api('/api/demo-pose'" not in line)
                reply = cdp.call('Runtime.evaluate', dict(expression=flow, awaitPromise=True, returnByValue=True))
                if 'exceptionDetails' in reply or cdp.errors:
                    raise AssertionError(reply.get('exceptionDetails', cdp.errors))
                result = reply['result']['value']
                image = cdp.call('Page.captureScreenshot', {'captureBeyondViewport': True})['data']
                (artifacts/'workbench.png').write_bytes(base64.b64decode(image))
                cdp.call('Emulation.setDeviceMetricsOverride', dict(width=390, height=844, deviceScaleFactor=1, mobile=True))
                mobile = cdp.call('Runtime.evaluate', {'expression': 'document.body.scrollWidth <= innerWidth', 'returnByValue': True})
                result['mobile_fits'] = mobile['result']['value']
                (artifacts/'result.json').write_text(json.dumps(result, indent=2))
                print(json.dumps(result, ensure_ascii=False, indent=2))
                if not result['mobile_fits'] or result['overflow'] or not result['desktop_fits']:
                    raise AssertionError('页面出现横向溢出')
            finally:
                if cdp:
                    cdp.socket.close()
                process.terminate()
                process.wait(timeout=10)
                session.disconnect()
                server.shutdown()
                server.server_close()


if __name__ == '__main__':
    main()
