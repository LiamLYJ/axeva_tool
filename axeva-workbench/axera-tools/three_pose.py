"""Operator-defined joint zero and direction, with optional measured travel."""
import math

from model import NAMES, SERVO_ZERO_TOLERANCE_COUNTS, SUGGESTED_IDS

COUNTS_PER_TURN = 4096
WEAK_B_DISPLACEMENT_COUNTS = 8


def checked_directions(values, pose='B'):
    if pose not in ('B', 'C'):
        raise ValueError('请选择姿态 B 或 C')
    allowed = (-1, 0, 1) if pose == 'C' else (-1, 1)
    if (not isinstance(values, list) or len(values) != len(NAMES)
            or any(v is not None and (type(v) is not int or v not in allowed) for v in values)):
        choices = '正、负、零或留空' if pose == 'C' else '正、负或留空'
        raise ValueError(f'请按关节顺序填写 14 个 {pose} 方向，每轴可选{choices}')
    return values.copy()


def _encoder_status(zero, db, dc, direction, c_check_matches, b_is_endpoint):
    if zero is None:
        return 'missing_a'
    if db is None:
        return 'missing_b'
    if db == 0:
        return 'no_b_motion'
    if direction is None:
        return 'missing_b_direction'
    if dc is None:
        return 'missing_c'
    if not c_check_matches:
        return 'c_direction_mismatch'
    if not b_is_endpoint:
        return 'reference_only_b'
    if db == dc:
        return 'duplicate_endpoints'
    if db * dc > 0:
        return 'same_side'
    if abs(db) < WEAK_B_DISPLACEMENT_COUNTS:
        return 'weak_b'
    return 'ok'


def _encoder_degrees(delta, sign):
    if delta == 0:
        return 0.
    if delta is None or sign is None:
        return None
    return delta * sign * 360 / COUNTS_PER_TURN


def poses_for_export(poses):
    return {slot: dict(pose, single_turn_counts=[count % COUNTS_PER_TURN for count in pose['counts']])
            for slot, pose in poses.items()}


def encoder_result(poses):
    """Use signed, multi-turn counts. Manual angle magnitudes are independent comparisons."""
    poses = poses or {}
    a, b, c = (poses.get(k) or {} for k in 'ABC')
    blank = [None] * len(NAMES)
    zeros, b_counts, c_counts = (p.get('counts', blank) for p in (a, b, c))
    manual_b, manual_c = (p.get('angles_deg', blank) for p in (b, c))
    b_is_endpoint = b.get('is_endpoint', True)
    c_directions = checked_directions(c['directions'], 'C') if 'directions' in c else blank
    if 'directions' in b:
        directions = checked_directions(b['directions'])
        source = 'explicit'
    else:
        # Older captures stored only manually entered B angles.
        directions = [(1 if q > 0 else -1) if q else None for q in manual_b]
        source = 'saved_b_angle'
    offsets = a.get('feedback', {}).get('offset_bytes', blank)
    rows = []
    for i, (sid, name) in enumerate(zip(SUGGESTED_IDS, NAMES)):
        zero, bc, cc = zeros[i], b_counts[i], c_counts[i]
        db = bc - zero if bc is not None and zero is not None else None
        dc = cc - zero if cc is not None and zero is not None else None
        direction = directions[i]
        sign = direction * (1 if db > 0 else -1) if db and direction is not None else None
        b_deg = _encoder_degrees(db, sign)
        c_deg = _encoder_degrees(dc, sign)
        c_check = c_directions[i]
        c_check_matches = c_check is None or c_deg is None or c_check == (c_deg > 0) - (c_deg < 0)
        status = _encoder_status(zero, db, dc, direction, c_check_matches, b_is_endpoint)
        lo, hi = sorted((b_deg, c_deg)) if status == 'ok' else (None, None)
        rows.append(dict(id=sid, joint=name, zero_count=zero, a_deg=0. if zero is not None else None,
                         b_count=bc, c_count=cc, b_delta_counts=db, c_delta_counts=dc,
                         b_direction=direction, direction_source=source if direction is not None else None,
                         expected_c_direction=-direction if direction is not None and b_is_endpoint else None,
                         sign=sign, b_deg=b_deg, c_deg=c_deg,
                         c_magnitude_deg=abs(dc) * 360 / COUNTS_PER_TURN if dc is not None else None,
                         b_residual_deg=b_deg-manual_b[i] if b_deg is not None and manual_b[i] is not None else None,
                         c_residual_deg=c_deg-manual_c[i] if c_deg is not None and manual_c[i] is not None else None,
                         lower_deg=lo, upper_deg=hi, range_rad=[math.radians(lo), math.radians(hi)] if lo is not None else None,
                         weak_b=db is not None and 0 < abs(db) < WEAK_B_DISPLACEMENT_COUNTS,
                         status=status, offset_bytes=offsets[i]))
        if c_check is not None:
            rows[-1]['c_direction'] = c_check
    directions_ready = sum(row['sign'] is not None and not row['weak_b'] for row in rows)
    return dict(schema='axeva_tool.three_pose_encoder_ranges', schema_version=1, reference='operator_zero_at_A',
                counts_per_turn=COUNTS_PER_TURN, weak_b_displacement_counts=WEAK_B_DISPLACEMENT_COUNTS,
                identity=a.get('identity'), sample_ids={k: p['sample_id'] for k, p in poses.items() if p},
                directions_ready_count=directions_ready, all_directions_ready=directions_ready == len(rows),
                all_ranges_ready=all(row['status'] == 'ok' for row in rows), joints=rows)


def checked_angles(values):
    if not isinstance(values, list) or len(values) != len(NAMES):
        raise ValueError('请按关节顺序提供 14 个角度，未量的关节可留空')
    if any(v is not None and (type(v) not in (int, float) or not math.isfinite(v)) for v in values):
        raise ValueError('角度须为有限度数')
    return values.copy()


def validate_feedback(feedback, ids, port, run_id):
    if feedback.get('ids') != ids or feedback.get('port') != port:
        raise ValueError('编码器反馈的关节顺序或串口与采集请求不一致')
    torque = feedback.get('torque')
    if (feedback.get('mouth_torque') != 0 or not isinstance(torque, list)
            or len(torque) != len(ids) or any(type(t) is not int or t not in (0, 1) for t in torque)
            or (run_id and feedback.get('run_id') != run_id) or (not run_id and any(torque))):
        raise ValueError('采集的保持批次或扭矩回读不一致')
    raw, counts = feedback.get('positions_raw'), feedback.get('positions')
    if (not isinstance(raw, list) or len(raw) != len(ids)
            or any(type(n) is not int or not 0 <= n <= 65535 for n in raw)
            or not isinstance(counts, list) or len(counts) != len(ids)
            or any(type(n) is not int for n in counts)
            or counts != [-(n & 0x7fff) if n & 0x8000 else n for n in raw]):
        raise ValueError('缺少有效的 HD-1910 原始计数和有符号编码器回读')


def solve(poses):
    if set(poses) != {'A', 'B', 'C'}:
        raise ValueError('请先采集 A、B、C 三个位姿')
    a, b, c = (poses[k] for k in 'ABC')
    if not b.get('is_endpoint', True):
        raise ValueError('计算活动范围需要将 B 采在行程端点')
    rows = []
    for i, (sid, name) in enumerate(zip(a['feedback']['ids'], NAMES)):
        angles = [p['angles_deg'][i] for p in (b, c)]
        if None in angles:
            raise ValueError(f'ID {sid}（{name}）的 B、C 实测角度尚未填齐')
        lo, hi = sorted(angles)
        if lo > 0 or hi < 0 or lo == hi:
            raise ValueError(f'ID {sid}（{name}）的 B、C 须分别为负端和正端，单侧关节允许一端为 0°')
        zero = a['counts'][i]
        # Compare periodic encoder phases to the measured angles. Choosing the winding
        # from the measured angle also works for a single endpoint beyond half a turn.
        fits = {}
        for sign in (1, -1):
            errors = [(p['counts'][i] - zero) * 360 / COUNTS_PER_TURN - sign*q
                      for p, q in zip((b, c), angles)]
            # A span of a turn or more needs the observed turn count as well as the phase.
            if hi-lo < 360:
                errors = [math.remainder(e, 360) for e in errors]
            fits[sign] = max(map(abs, errors))
        candidates = [s for s, err in fits.items() if err <= SERVO_ZERO_TOLERANCE_COUNTS*360/COUNTS_PER_TURN]
        sign = candidates[0] if len(candidates) == 1 else None
        rows.append(dict(id=sid, joint=name, zero_count=zero, zero_phase=zero % COUNTS_PER_TURN,
                         offset_bytes=a['feedback']['offset_bytes'][i], sign=sign,
                         b_deg=angles[0], c_deg=angles[1], lower_deg=lo, upper_deg=hi,
                         range_rad=[math.radians(lo), math.radians(hi)],
                         fit_ok=sign is not None,
                         fit_status=('ok' if sign else 'ambiguous' if candidates else 'mismatch'),
                         max_error_deg=min(fits.values())))
    return dict(schema='axeva_tool.three_pose_joint_calibration', schema_version=1,
                reference='operator_zero_at_A', counts_per_turn=COUNTS_PER_TURN,
                fit_tolerance_counts=SERVO_ZERO_TOLERANCE_COUNTS, all_fits_ok=all(r['fit_ok'] for r in rows),
                identity=a['identity'], sample_ids={k: p['sample_id'] for k, p in poses.items()}, joints=rows)
