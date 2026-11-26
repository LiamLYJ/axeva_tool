"""Read the sibling MJCF, without MuJoCo, training dependencies, or model writes."""
import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from calibration import vector
from math3d import angle, axis_angle, mul, rotate, unit

TOOL_DIR = Path(__file__).resolve().parent
# The workbench can also be copied next to the Axeva simulation checkout.
PROJECT_ROOT = TOOL_DIR.parent if (TOOL_DIR.parent/'axeva-core/Cargo.toml').is_file() else TOOL_DIR
DEFAULT_MODEL = PROJECT_ROOT.parent / 'axeva/src/mjlab_axeva/robot/axeva/robot.xml'

NAMES = ('left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle',
         'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll',
         'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle')
# Hardware IDs in MJCF actuator order. Physical zero/sign still require calibration.
SUGGESTED_IDS = (10, 11, 12, 13, 14, 30, 31, 32, 33, 20, 21, 22, 23, 24)
HOME = (0, -.0873, -.4579, -.0049, .453, .3491, .3491, 0, 0,
        0, .0873, .4579, .0049, -.453)
SERVO_ZERO_TOLERANCE_COUNTS = 48


def numbers(element, name, default):
    return [float(x) for x in element.get(name, default).split()]


class Model:
    def __init__(self, path):
        self.path = Path(path)
        raw = self.path.read_bytes()
        self.sha256 = hashlib.sha256(raw).hexdigest()
        root = ET.fromstring(raw)
        self.assets = {}
        meshdir = root.find('compiler').get('meshdir', '.') if root.find('compiler') is not None else '.'
        materials = {m.get('name'): numbers(m, 'rgba', '.65 .7 .73 1') for m in root.findall('asset/material')}
        self.meshes = {}
        for mesh in root.findall('asset/mesh'):
            name = mesh.get('name', Path(mesh.get('file', '')).stem)
            filename = mesh.get('file', '')
            path = (self.path.parent/meshdir/filename).resolve()
            if path.suffix.lower() == '.stl' and path.is_file():
                self.assets[name] = path
                self.meshes[name] = dict(url='/api/mesh/'+name, scale=numbers(mesh, 'scale', '1 1 1'))
        self.materials = materials
        if root.find('include') is not None:
            raise ValueError('当前模型读取器不支持 MJCF include')
        self.trunk = root.find("worldbody/body[@name='trunk_base']")
        if self.trunk is None:
            raise ValueError('模型缺少 trunk_base')
        self.order = tuple(m.get('joint') for m in root.findall('actuator/motor'))
        if self.order != NAMES:
            raise ValueError('模型 actuator 顺序与当前 14 关节约定不同')
        self.limits = {}
        for joint in root.findall('.//joint'):
            if joint.get('name') in NAMES:
                self.limits[joint.get('name')] = numbers(joint, 'range', '-3.14 3.14')

    def frames(self, angles):
        frames, sites, bones = {}, {}, []

        def visit(body, parent_pos, parent_q, parent_name, is_root=False):
            for unsupported in ('euler', 'axisangle', 'xyaxes', 'zaxis'):
                if body.get(unsupported):
                    raise ValueError('模型旋转必须使用 quaternion')
            local_pos = numbers(body, 'pos', '0 0 0') if not is_root else [0., 0., 0.]
            q = unit(numbers(body, 'quat', '1 0 0 0')) if not is_root else [1., 0., 0., 0.]
            pos = [a+b for a, b in zip(parent_pos, rotate(parent_q, local_pos))]
            q = mul(parent_q, q)
            for joint in body.findall('joint'):
                if joint.get('type', 'hinge') != 'hinge' or any(numbers(joint, 'pos', '0 0 0')):
                    raise ValueError('仅支持原点 hinge 关节')
                q = mul(q, axis_angle(numbers(joint, 'axis', '0 0 1'), angles.get(joint.get('name'), 0.)))
            name = body.get('name')
            frames[name] = (pos, q)
            if parent_name:
                bones.append([parent_name, name])
            for site in body.findall('site'):
                sp = [a+b for a, b in zip(pos, rotate(q, numbers(site, 'pos', '0 0 0')))]
                sites[site.get('name')] = (sp, mul(q, unit(numbers(site, 'quat', '1 0 0 0'))))
            for child in body.findall('body'):
                visit(child, pos, q, name)
        visit(self.trunk, [0., 0., 0.], [1., 0., 0., 0.], None, True)
        return frames, sites, bones

    def expected(self, values):
        if len(values) != 14 or not all(math.isfinite(x) for x in values):
            raise ValueError('需要按 actuator 顺序提供 14 个有限关节角，单位 rad')
        for name, value in zip(NAMES, values):
            lo, hi = self.limits[name]
            if not lo-.02 <= value <= hi+.02:
                raise ValueError(f'{name} 超出模型关节范围，请检查零位和方向')
        _, sites, _ = self.frames(dict(zip(NAMES, values)))
        # A sole's local +z is its upward normal. Stationary specific force points up.
        left = unit(rotate(sites['left_foot'][1], [0., 0., 1.]))
        right = unit(rotate(sites['right_foot'][1], [0., 0., 1.]))
        difference = math.degrees(angle(left, right))
        if difference > 3.:
            raise ValueError(f'双脚推出的机体姿态相差 {difference:.2f}°，请检查脚掌贴平及关节标定')
        return unit([a+b for a, b in zip(left, right)]), difference

    def calibrate_servo_mapping(self, joint_ids, measurements, reference_confirmed):
        """Derive encoder zero/sign from two externally measured joint poses."""
        if not reference_confirmed:
            raise ValueError('请确认两组角度来自外部量具/装配基准，而不是 MuJoCo 或舵机位置')
        if not isinstance(joint_ids, list) or len(joint_ids) != len(NAMES):
            raise ValueError('必须按 MJCF actuator 顺序提供 14 个舵机 ID')
        if any(type(sid) is not int or not 0 <= sid <= 253 or sid == 34
               for sid in joint_ids) or len(set(joint_ids)) != len(joint_ids):
            raise ValueError('舵机 ID 必须是 14 个不重复单播 ID，并排除嘴部 ID 34')
        if not isinstance(measurements, list) or len(measurements) != 2:
            raise ValueError('每个关节需测量两组彼此不同的外部角度/编码器位置')
        readings = []
        for capture in measurements:
            angles = vector(capture.get('angles_rad'), 14)
            positions = capture.get('positions')
            if (not isinstance(positions, list) or len(positions) != len(NAMES)
                    or any(type(value) is not int or not 0 <= value <= 4095
                           for value in positions)):
                raise ValueError('每组需提供 14 个 0..4095 的实测编码器位置')
            for joint, value in zip(NAMES, angles):
                lo, hi = self.limits[joint]
                if not lo <= value <= hi:
                    raise ValueError(f'{joint} 参考角超出 MJCF 关节范围')
            readings.append((angles, positions))
        mapping = []
        for index, name in enumerate(NAMES):
            first_angle, first_count = readings[0][0][index], readings[0][1][index]
            second_angle, second_count = readings[1][0][index], readings[1][1][index]
            delta_angle, delta_count = second_angle-first_angle, second_count-first_count
            if abs(delta_count) >= 2048 or abs(delta_angle) >= math.pi:
                raise ValueError(f'{name} 请在同一单圈计数区间内采集，跨度小于半圈')
            if abs(delta_angle) < math.radians(8):
                raise ValueError(f'{name} 两次参考角差不足 8°，无法判定方向')
            if delta_count == 0 or abs(delta_count) < 8:
                raise ValueError(f'{name} 编码器变化不足 8 counts，无法判定方向/比例')
            if delta_angle*delta_count < 0:
                sign = -1
            else:
                sign = 1
            zero_candidates = [
                count-sign*round(angle*4096/(2*math.pi))
                for angle, count in ((readings[0][0][index], readings[0][1][index]),
                                     (readings[1][0][index], readings[1][1][index]))
            ]
            zero = round(sum(zero_candidates)/2)
            residuals = [abs(count-(zero+sign*round(angle*4096/(2*math.pi))))
                         for angle, count in ((readings[0][0][index], readings[0][1][index]),
                                              (readings[1][0][index], readings[1][1][index]))]
            if max(residuals) > SERVO_ZERO_TOLERANCE_COUNTS:
                raise ValueError(f'{name} 编码器零位拟合残差 {max(residuals)} counts，'
                                 '检查角度单位、转向或减速比')
            if not 0 <= zero <= 4095:
                raise ValueError(f'{name} 推算零位超出单圈编码器范围')
            default_count = round(zero+sign*HOME[index]*4096/(2*math.pi))
            if not 0 <= default_count <= 4095:
                raise ValueError(f'{name} 训练默认角映射到 {default_count} counts，超出单圈范围')
            mapping.append(dict(joint=name, id=joint_ids[index], zero=zero, sign=sign,
                                reference_counts=readings[0][1][index],
                                reference_angle_rad=first_angle,
                                policy_default_rad=HOME[index],
                                default_count_estimate=default_count,
                                reference_angles_rad=[readings[0][0][index],
                                                      readings[1][0][index]],
                                residual_counts=max(residuals)))
        return dict(method='two externally measured poses; 4096 counts/revolution assumed',
                    model_sha256=self.sha256, joint_order=list(NAMES),
                    zero_tolerance_counts=SERVO_ZERO_TOLERANCE_COUNTS,
                    measurements=measurements, mapping=mapping,
                    mechanics='Provisional kinematic mapping only. Gear backlash, true travel limits and torque behavior are not calibrated.')

    def info(self):
        frames, sites, bones = self.frames(dict(zip(NAMES, HOME)))
        visuals = []
        for body in self.trunk.iter('body'):
            bp, bq = frames[body.get('name')]
            for geom in body.findall('geom'):
                mesh = geom.get('mesh')
                if geom.get('class') == 'visual' and mesh in self.meshes:
                    pos = [a+b for a, b in zip(bp, rotate(bq, numbers(geom, 'pos', '0 0 0')))]
                    q = mul(bq, unit(numbers(geom, 'quat', '1 0 0 0')))
                    color = numbers(geom, 'rgba', ' '.join(map(str, self.materials.get(geom.get('material'), [.65, .7, .73, 1.]))))
                    visuals.append(dict(mesh=mesh, pos=pos, quat=q, color=color, body=body.get('name')))
        return dict(path=str(self.path), sha256=self.sha256, joint_order=NAMES,
                    policy_default_rad=HOME,
                    limits=self.limits, suggested_ids=SUGGESTED_IDS,
                    points={name: pos for name, (pos, _) in frames.items()}, bones=bones,
                    sites={name: pos for name, (pos, _) in sites.items()},
                    meshes=self.meshes, visuals=visuals,
                    calibration_status='simulation reference; physical zero/sign/IDs unverified')
