"""Calibration math and strict profile validation. No hardware or file side effects."""
import math
import statistics

from math3d import angle, dot, fit_rotation, norm, rotate, unit

G = 9.80665
FACES = {name: [sign*G if i == axis else 0. for i in range(3)]
         for axis, label in enumerate('xyz') for sign, suffix in ((1, '+'), (-1, '-'))
         for name in (label+suffix,)}


def vector(value, size=3):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f'需要 {size} 个数值')
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise ValueError('数据必须为有限数值')
    return list(value)


def identity():
    return [[float(i == j) for j in range(3)] for i in range(3)]


def empty_profile():
    return dict(version=1, sensor='QMI8658A', device_label='', demo=False,
                accel_matrix=identity(), accel_offset=[0., 0., 0.],
                gyro_bias_rad_s=[0., 0., 0.], sensor_to_body_wxyz=[1., 0., 0., 0.],
                calibrated=dict(gyro=False, accel=False, mount=False),
                units=dict(acceleration='m/s2', angular_velocity='rad/s'),
                convention='body x forward, y left, z up; a_corrected=A*a_measured+c; '
                           'w_corrected=w_measured-b; body=rotate(sensor_to_body_wxyz,sensor)',
                quality={})


def corrected(sample, profile, body=False):
    a = list(sample['acceleration_m_s2'])
    w = list(sample['angular_velocity_rad_s'])
    if profile['calibrated']['accel']:
        a = [dot(row, a)+offset
             for row, offset in zip(profile['accel_matrix'], profile['accel_offset'])]
    if profile['calibrated']['gyro']:
        w = [x-b for x, b in zip(w, profile['gyro_bias_rad_s'])]
    if body:
        if not profile['calibrated']['mount']:
            raise ValueError('安装方向未标定，不能输出机体坐标')
        q = profile['sensor_to_body_wxyz']
        a, w = rotate(q, a), rotate(q, w)
    return dict(acceleration_m_s2=a, angular_velocity_rad_s=w)


def statistics_for(samples):
    if len(samples) < 30:
        raise ValueError('至少需要 30 个连续新鲜样本')
    means, stds = {}, {}
    for key in ('acceleration_m_s2', 'angular_velocity_rad_s'):
        columns = list(zip(*(vector(s[key]) for s in samples)))
        means[key] = [statistics.fmean(c) for c in columns]
        stds[key] = [statistics.stdev(c) for c in columns]
    counts = [s['timestamp_count'] for s in samples]
    if any(not 0 < (b-a) % (1 << 24) < 1000 for a, b in zip(counts, counts[1:])):
        raise ValueError('传感器计数重复、逆序或跳变过大，拒绝标定')
    times = [s['host_time'] for s in samples]
    if times[-1]-times[0] < .5 or max(b-a for a, b in zip(times, times[1:])) > .25:
        raise ValueError('采样时间不足或数据中断，拒绝标定')
    signatures = {(tuple(s['raw_acceleration']), tuple(s['raw_angular_velocity'])) for s in samples}
    if len(signatures) == 1:
        raise ValueError('六轴原始值完全固定，请检查模拟数据、寄存器或采样链路')
    if any(abs(x) >= 32760 for s in samples for key in ('raw_acceleration', 'raw_angular_velocity') for x in s[key]):
        raise ValueError('原始数据达到量程边缘，拒绝标定')
    if not .7*G < norm(means['acceleration_m_s2']) < 1.3*G:
        raise ValueError('加速度大小偏离静止重力，检查量程、单位和运动状态')
    if max(stds['acceleration_m_s2']) > .12 or max(stds['angular_velocity_rad_s']) > .015:
        raise ValueError('采样中存在振动或转动，请扶稳后重试')
    if norm(means['angular_velocity_rad_s']) > .35:
        raise ValueError('角速度过大，不能认定静止')
    temps = [s['temperature_c'] for s in samples]
    if max(temps)-min(temps) > 1.:
        raise ValueError('温度变化过快，请预热稳定后重试')
    return dict(n=len(samples), mean=means, std=stds,
                temperature_c=statistics.fmean(temps), temperature_range_c=[min(temps), max(temps)],
                duration_s=times[-1]-times[0])


def fit_accel(faces):
    if set(faces) != set(FACES):
        raise ValueError('需要完整的 X±、Y±、Z± 六面采样')
    measured = [faces[name]['mean']['acceleration_m_s2'] for name in FACES]
    for name, value in zip(FACES, measured):
        if math.degrees(angle(value, FACES[name])) > 15.:
            raise ValueError(f'{name} 摆放方向偏差超过 15°，请重采')
    # Axis-aligned six-face method: fit each bias/scale from its opposing faces.
    # Do not fit arbitrary cross-axis rotations from hand-labelled face directions:
    # fixture tilt would otherwise be mistaken for sensor non-orthogonality.
    offsets, matrix = [], identity()
    for i, axis in enumerate('xyz'):
        plus, minus = (faces[axis+suffix]['mean']['acceleration_m_s2'][i] for suffix in ('+', '-'))
        span = plus-minus
        scale = 2*G/span if span > 0 else 0.
        if not .8 < scale < 1.2:
            raise ValueError(f'{axis} 轴比例异常，检查方向及量程')
        matrix[i][i] = scale
        offsets.append(-scale*(plus+minus)/2)
    if norm(offsets) > 3.:
        raise ValueError('加速度零偏异常，请检查量程与参考姿态')
    errors = []
    for name, raw in zip(FACES, measured):
        result = [dot(row, raw)+c for row, c in zip(matrix, offsets)]
        errors.append(norm([x-y for x, y in zip(result, FACES[name])]))
    if max(errors) > .6:
        raise ValueError('六面方向残差超过 0.6 m/s²，请使用稳定、相互垂直的参考面重采')
    return matrix, offsets, dict(residual_m_s2=errors, max_residual_m_s2=max(errors),
                                method='six-face diagonal scale and bias; cross-axis not calibrated')


def fit_mount(captures, profile):
    if not profile['calibrated']['accel']:
        raise ValueError('请先完成加速度计六面标定')
    counts = {h: sum(c['heading'] == h for c in captures) for h in (0, 180)}
    if min(counts.values()) < 3:
        raise ValueError('朝向 0°、180° 各至少采集三个不同俯仰/横滚姿态')
    pairs = [(corrected(c['mean'], profile)['acceleration_m_s2'], c['expected']) for c in captures]
    # Independent heading fits expose disagreement; their equal-weight average is
    # only a bias reduction under symmetric table-tilt effects and matched pose coverage.
    qs, heading_results = [], {}
    for h in (0, 180):
        group = [pair for pair, capture in zip(pairs, captures) if capture['heading'] == h]
        q, errors = fit_rotation(group)
        if max(errors) > 2.:
            raise ValueError(f'朝向 {h}° 的安装残差过大，请检查姿态参考和静止状态')
        qs.append(q)
        heading_results[str(h)] = dict(quaternion=q, residual_deg=errors)
    if dot(qs[0], qs[1]) < 0:
        qs[1] = [-x for x in qs[1]]
    q = unit([a+b for a, b in zip(*qs)])
    disagreement = math.degrees(2*math.acos(min(1., abs(dot(*qs)))))
    if disagreement > 6.:
        raise ValueError('两个朝向的解相差超过 6°，请检查桌面、姿态参考及关节标定')
    errors = [math.degrees(angle(rotate(q, m), e)) for m, e in pairs]
    return q, dict(per_heading=heading_results, heading_disagreement_deg=disagreement,
                   residual_deg=errors, mean_residual_deg=statistics.fmean(errors),
                   note='Opposing-heading averaging may reduce table-tilt bias only with '
                        'similar pose coverage and symmetric tilt effects; it is not guaranteed. '
                        'Use a level fixture. Gravity does not provide '
                        'absolute world heading; the fitted sensor-to-body rotation includes '
                        'relative yaw when known gravity references are non-parallel.')


def verify_static(samples, profile, expected_specific_force_m_s2):
    """Validate a held-out static pose against an independent body-frame reference."""
    if len(samples) < 30:
        raise ValueError('独立验证至少需要 30 个新鲜样本')
    expected = vector(expected_specific_force_m_s2)
    if abs(norm(expected)-G) > .2:
        raise ValueError('独立姿态参考的比力模长必须接近标准重力')
    corrected_samples = [corrected(sample, profile, body=True) for sample in samples]
    mean_a = [statistics.fmean(sample['acceleration_m_s2'][axis]
                               for sample in corrected_samples) for axis in range(3)]
    mean_w = [statistics.fmean(sample['angular_velocity_rad_s'][axis]
                               for sample in corrected_samples) for axis in range(3)]
    gravity_error = abs(norm(mean_a)-G)
    direction_error = math.degrees(angle(mean_a, expected))
    gyro_residual = norm(mean_w)
    return dict(mean_gravity_error_m_s2=gravity_error,
                gravity_direction_error_deg=direction_error,
                mean_gyro_norm_rad_s=gyro_residual,
                passed=gravity_error < .2 and direction_error < 2. and gyro_residual < .02,
                scope='independent static reference checks acceleration scale, mount direction, '
                      'and gyro bias; not gyro scale, dynamic attitude, world heading, '
                      'or residual temperature compensation')


def validate_profile(value):
    if (not isinstance(value, dict) or type(value.get('version')) is not int
            or value.get('version') != 1 or value.get('sensor') != 'QMI8658A'):
        raise ValueError('不支持的标定参数格式或传感器型号')
    p = empty_profile()
    for key in ('accel_offset', 'gyro_bias_rad_s'):
        p[key] = vector(value.get(key))
    matrix = value.get('accel_matrix')
    if not isinstance(matrix, list) or len(matrix) != 3:
        raise ValueError('加速度矩阵格式无效')
    p['accel_matrix'] = [vector(row) for row in matrix]
    if any(abs(matrix[i][j]) > 1e-9 for i in range(3) for j in range(3) if i != j):
        raise ValueError('此版本仅支持六面零偏和对角比例标定')
    if any(not .8 < matrix[i][i] < 1.2 for i in range(3)) or norm(p['accel_offset']) > 3.:
        raise ValueError('加速度参数超出合理范围')
    if norm(p['gyro_bias_rad_s']) > .35:
        raise ValueError('陀螺仪零偏超出合理范围')
    q = vector(value.get('sensor_to_body_wxyz'), 4)
    if abs(norm(q)-1.) > 1e-3:
        raise ValueError('安装四元数必须为单位四元数')
    p['sensor_to_body_wxyz'] = unit(q)
    flags = value.get('calibrated')
    if not isinstance(flags, dict) or set(flags) != {'gyro', 'accel', 'mount'} or any(type(v) is not bool for v in flags.values()):
        raise ValueError('标定完成状态无效')
    if flags['mount'] and not flags['accel']:
        raise ValueError('安装标定依赖加速度计标定')
    p['calibrated'] = dict(flags)
    label = value.get('device_label', '')
    if not isinstance(label, str) or not 1 <= len(label) <= 80:
        raise ValueError('请填写 1–80 字的设备标识')
    p['device_label'] = label
    if type(value.get('demo')) is not bool:
        raise ValueError('缺少演示/实机来源标记')
    p['demo'] = value['demo']
    # Preserve only JSON-compatible, finite diagnostic metadata.
    import json
    quality = value.get('quality', {})
    if not isinstance(quality, dict) or len(json.dumps(quality, allow_nan=False)) > 30000:
        raise ValueError('标定质量记录无效')
    p['quality'] = quality
    return p
