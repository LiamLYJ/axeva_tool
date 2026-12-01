#!/usr/bin/env python3
"""axera-tools IMU calibration workbench. Python 3.10+, stdlib only, loopback HTTP."""
import argparse
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import threading
from urllib.parse import parse_qs, urlsplit

from cad_preview import read_assembly
from model import AXEVA_ROOT, DEFAULT_MODEL, PROJECT_ROOT, Model
from session import Session

HERE = Path(__file__).resolve().parent
ARCHIVE_DIR = HERE.parents[1]/'calibration/ax650n-qmi8658a'
ARCHIVE_FILES = {
    '/api/archive/encoder': 'axeva-encoder-ranges.json',
    '/api/archive/imu': 'axera-tools-imu-profile.json',
}


def read_cad_preview(manifest_path):
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    if manifest['units'] != 'm' or not manifest['parts']:
        raise ValueError('CAD preview must contain robot geometry in metres')
    meshes, visuals, assets = {}, [], {}
    root = manifest_path.resolve().parent
    for part in manifest['parts']:
        key = part['key']
        path = (root / (key + '.stl')).resolve()
        if not key.isidentifier() or path.parent != root or key in assets:
            raise ValueError('Invalid CAD preview mesh name')
        geometry = path.read_bytes()
        if hashlib.sha256(geometry).hexdigest() != part['sha256']:
            raise ValueError(f'CAD preview mesh changed: {path.name}')
        if len(geometry) != 84 + 50 * part['triangles'] or int.from_bytes(geometry[80:84], 'little') != part['triangles']:
            raise ValueError(f'Invalid binary CAD mesh: {path.name}')
        assets[key] = path
        meshes[key] = dict(url='/api/cad-mesh/'+key, scale=[1, 1, 1])
        visuals.append(dict(mesh=key, pos=[0, 0, 0], quat=[1, 0, 0, 0],
                            color=part['color'], body=part['name']))
    return dict(meshes=meshes, visuals=visuals, cad_source=manifest['source'],
                cad_archive_sha256=manifest['source_sha256'],
                visual_sha256=hashlib.sha256(manifest_path.read_bytes()).hexdigest()), assets


def handler(session, cad_preview=None):
    files = {'/': ('index.html', 'text/html; charset=utf-8'),
             '/NOTICE': ('NOTICE', 'text/plain; charset=utf-8'),
             '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
             '/model-view.js': ('model-view.js', 'text/javascript; charset=utf-8'),
             '/style.css': ('style.css', 'text/css; charset=utf-8')}

    def view_state(since=0):
        state = session.state(since)
        if cad_preview and state['model']:
            state['model'].update(cad_preview[0])
        return state

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(10.)

        def allowed(self, mutation=False):
            port = self.server.server_port
            host = self.headers.get('Host')
            return host in (f'127.0.0.1:{port}', f'localhost:{port}') and (
                not mutation or self.headers.get('Origin') == f'http://{host}')

        def reply(self, code, value, mime='application/json; charset=utf-8', filename=None):
            if not isinstance(value, bytes):
                value = json.dumps(value, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(value)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'")
            if filename:
                self.send_header('Content-Disposition', f'attachment; filename="{filename}"')
            self.end_headers()
            try:
                self.wfile.write(value)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if not self.allowed():
                return self.reply(403, {'error': '仅允许本机访问'})
            url = urlsplit(self.path)
            try:
                if url.path in files:
                    name, mime = files[url.path]
                    return self.reply(200, (HERE/name).read_bytes(), mime)
                if url.path in ARCHIVE_FILES:
                    filename = ARCHIVE_FILES[url.path]
                    path = ARCHIVE_DIR/filename
                    if not path.is_file():
                        return self.reply(404, {'error': '此安装未包含该实机归档'})
                    return self.reply(200, path.read_bytes(), filename=filename)
                if url.path == '/api/state':
                    since = int(parse_qs(url.query).get('since', ['0'])[0])
                    return self.reply(200, view_state(since))
                if url.path.startswith('/api/cad-mesh/') and cad_preview:
                    mesh = cad_preview[1].get(url.path.removeprefix('/api/cad-mesh/'))
                    if mesh is not None:
                        data = mesh.read_bytes() if isinstance(mesh, Path) else mesh
                        return self.reply(200, data, 'application/octet-stream')
                if url.path.startswith('/api/mesh/') and session.model:
                    mesh = session.model.assets.get(url.path.removeprefix('/api/mesh/'))
                    if mesh is not None:
                        return self.reply(200, mesh.read_bytes(), 'application/octet-stream')
                if url.path == '/api/export/survey':
                    return self.reply(200, session.export(), filename='axera-tools-imu-survey.json')
                if url.path == '/api/export/profile':
                    return self.reply(200, session.export()['profile'], filename='axera-tools-imu-profile.json')
                if url.path == '/api/export/three-pose-encoder':
                    return self.reply(200, session.export_three_pose_encoder(), filename='axeva-encoder-ranges.json')
                if url.path == '/api/export/three-pose':
                    return self.reply(200, session.export_three_pose(), filename='axeva-three-pose.json')
                if url.path == '/api/export/servo-ranges':
                    return self.reply(200, session.export_servo_ranges(), filename='axeva-servo-ranges.json')
                if url.path == '/api/export/robot-calibration':
                    return self.reply(200, session.export_robot_calibration(), filename='robot-calibration.json')
                if url.path == '/api/export/csv':
                    return self.reply(200, session.csv().encode(), 'text/csv; charset=utf-8', 'axera-tools-imu-samples.csv')
                return self.reply(404, {'error': '未找到'})
            except (OSError, ValueError, KeyError) as error:
                return self.reply(400, {'error': str(error)})

        def do_POST(self):
            if not self.allowed(mutation=True):
                return self.reply(403, {'error': '需要同源本机请求'})
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 262144 or self.headers.get_content_type() != 'application/json':
                    raise ValueError('需要不超过 256 KiB 的 JSON 请求')
                data = json.loads(self.rfile.read(length), parse_constant=lambda _: (_ for _ in ()).throw(ValueError('非法非有限数值')))
                if not isinstance(data, dict):
                    raise ValueError('请求必须是 JSON object')
                action = urlsplit(self.path).path
                if action == '/api/connect':
                    session.connect(data)
                elif action == '/api/disconnect':
                    session.disconnect()
                elif action == '/api/new':
                    session.new()
                elif action == '/api/capture':
                    session.capture(data)
                elif action == '/api/solve':
                    session.solve_mount()
                elif action == '/api/undo':
                    session.undo_mount()
                elif action == '/api/servo-zero':
                    return self.reply(200, session.solve_servo_zero(data))
                elif action == '/api/servo-snapshot':
                    return self.reply(200, session.snapshot_servos(data))
                elif action in ('/api/hold-start', '/api/hold-freeze', '/api/hold-release',
                                '/api/hold-rehold', '/api/hold-recall'):
                    return self.reply(200, session.control_pose_hold(action.removeprefix('/api/hold-'), data))
                elif action == '/api/three-pose-directions':
                    return self.reply(200, session.save_three_pose_directions(data))
                elif action == '/api/three-pose-capture':
                    return self.reply(200, session.capture_three_pose(data))
                elif action in ('/api/three-pose-angles', '/api/three-pose-solve'):
                    return self.reply(200, session.update_three_pose(data, solve=action.endswith('-solve')))
                elif action == '/api/servo-endpoint':
                    return self.reply(200, session.capture_servo_endpoint(data))
                elif action == '/api/import':
                    session.import_profile(data.get('profile'))
                elif action == '/api/demo-pose':
                    session.demo_pose(data)
                else:
                    return self.reply(404, {'error': '未知操作'})
                return self.reply(200, view_state())
            except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
                return self.reply(409, {'error': str(error)})

        def log_message(self, *_args):
            pass
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad-preview', type=Path, help='local CAD visual mesh manifest in assembly coordinates')
    parser.add_argument('--port', type=int, default=18093)
    parser.add_argument('--model', type=Path, default=DEFAULT_MODEL)
    parser.add_argument('--out-dir', type=Path, default=PROJECT_ROOT/'tmp/calibration-workbench')
    parser.add_argument('--demo', action='store_true',
                        help='enable synthetic data and fault controls for development tests')
    parser.add_argument('--mujoco', action='store_true',
                        help='enable Axeva MJCF IMU and virtual servo encoders')
    parser.add_argument('--servo-calibration', action='store_true',
                        help='enable multi-turn calibration travel and allow chassis motion during servo holds and recall')
    args = parser.parse_args()
    if not 1024 <= args.port <= 65535:
        parser.error('端口范围 1024–65535')
    try:
        model = Model(args.model)
        model_error = None
    except (OSError, ValueError) as error:
        model, model_error = None, str(error)
    if args.mujoco:
        try:
            import mujoco
        except ImportError:
            parser.error('MuJoCo source requires mujoco==3.10.0')
    session = Session(model, args.out_dir, demo_enabled=args.demo,
                      mujoco_enabled=args.mujoco, servo_calibration=args.servo_calibration)
    cad_preview = None
    try:
        if args.cad_preview:
            cad_preview = read_cad_preview(args.cad_preview)
        elif model and args.model.resolve() == DEFAULT_MODEL.resolve():
            cad_preview = read_assembly(AXEVA_ROOT/'cad')
    except (OSError, ValueError, KeyError) as error:
        parser.error(f'无法加载 CAD：{error}。请核对子模块或 --cad-preview 指定的文件。')
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler(session, cad_preview))
    server.daemon_threads = True
    signal.signal(signal.SIGTERM, lambda *_: threading.Thread(target=server.shutdown, daemon=True).start())
    print(f'axera-tools · IMU 标定工作台 http://127.0.0.1:{server.server_port}/ '
          f'（{"MuJoCo 可用；" if args.mujoco else ""}实机模式；演示开关 {"已启用" if args.demo else "关闭"}）', flush=True)
    if model_error:
        print('模型未加载，仍可使用手动夹具参考：'+model_error, flush=True)
        if args.model.resolve() == DEFAULT_MODEL.resolve() and not DEFAULT_MODEL.is_file():
            print('请在 axeva_tool 仓库运行 git submodule update --init --recursive', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        session.disconnect()
        server.server_close()


if __name__ == '__main__':
    main()
