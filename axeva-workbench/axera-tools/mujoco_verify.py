"""Verify workbench calibration against the Axeva MuJoCo IMU site."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import mujoco

from calibration import FACES, G, empty_profile, fit_accel, fit_mount, statistics_for, verify_static
from math3d import conj, dot, mul, norm, rpy
from model import DEFAULT_MODEL, PROJECT_ROOT
from mujoco_adapter import (ACCEL_COUNTS_PER_M_S2, GYRO_COUNTS_PER_RAD_S,
                            sample_from_mujoco_data)

MOUNT_WXYZ = [math.cos(math.radians(7.) / 2.), 0., 0., math.sin(math.radians(7.) / 2.)]
ACCEL_SCALE = [1.025, .982, 1.012]
ACCEL_BIAS = [.16, -.11, .08]
GYRO_BIAS = [.012, -.009, .006]
GRAVITY_WORLD = [0., 0., -G]


def quaternion_between(source, target):
    a = [value / norm(source) for value in source]
    b = [value / norm(target) for value in target]
    cosine = sum(x*y for x, y in zip(a, b))
    if cosine < -1. + 1e-10:
        axis = [1., 0., 0.] if abs(a[0]) < .9 else [0., 1., 0.]
        product = [a[1]*axis[2]-a[2]*axis[1], a[2]*axis[0]-a[0]*axis[2],
                   a[0]*axis[1]-a[1]*axis[0]]
        length = norm(product)
        return [0., *(value / length for value in product)]
    product = [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2],
               a[0]*b[1]-a[1]*b[0]]
    q = [1. + cosine, *product]
    length = norm(q)
    return [value / length for value in q]


def root_pose_for_sensor_force(force_sensor, sensor_to_body):
    sensor_to_world = quaternion_between(force_sensor, [0., 0., 1.])
    return mul(sensor_to_world, conj(sensor_to_body))


def build_model(path, body_quaternion, sensor_quaternion):
    spec = mujoco.MjSpec.from_file(str(path))
    freejoint = spec.joint('trunk_base_freejoint')
    spec.delete(freejoint)
    spec.body('trunk_base').quat = body_quaternion
    spec.site('imu').quat = sensor_quaternion
    return spec.compile()


def sample_static(model, accel_scale=ACCEL_SCALE, accel_bias=ACCEL_BIAS,
                  gyro_bias=GYRO_BIAS, timestamp=0, host_time=0.):
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return sample_from_mujoco_data(model, data, timestamp, host_time,
                                   accel_bias_m_s2=accel_bias,
                                   accel_scale=accel_scale,
                                   gyro_bias_rad_s=gyro_bias, static=True)


def window(sample_factory, start_time=0.):
    samples = []
    for index in range(100):
        sample = sample_factory(index)
        # One-count toggling avoids a zero-variance digital signal while staying
        # below the noise floor of the simulated sensor and workbench gates.
        if index % 2:
            for key in ('raw_acceleration', 'raw_angular_velocity'):
                sample[key] = [value + (1 if axis == index % 3 else 0)
                               for axis, value in enumerate(sample[key])]
            sample['acceleration_m_s2'] = [value * G / 4096
                                           for value in sample['raw_acceleration']]
            sample['angular_velocity_rad_s'] = [math.radians(value / 16)
                                                for value in sample['raw_angular_velocity']]
        sample['timestamp_count'] = (index * 2) % (1 << 24)
        sample['host_time'] = start_time + index * .02
        sample['temperature_c'] = 25. + .002 * (index % 7)
        samples.append(sample)
    return samples


def rotation_matrix_transpose_vector(matrix, vector):
    return [sum(matrix[row * 3 + col] * vector[row] for row in range(3))
            for col in range(3)]


def flat_rotation(matrix):
    return [float(value) for value in matrix]


def body_rotation(data, model):
    return flat_rotation(data.xmat[model.body('trunk_base').id])


def site_rotation(data, model):
    return flat_rotation(data.site_xmat[model.site('imu').id])


def face_captures(model_path):
    captures = {}
    for face, force_sensor in FACES.items():
        body_quaternion = root_pose_for_sensor_force(force_sensor, MOUNT_WXYZ)
        model = build_model(model_path, body_quaternion, MOUNT_WXYZ)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        actual_force = rotation_matrix_transpose_vector(site_rotation(data, model), [0., 0., G])
        # A static body has zero linear acceleration, so the adapter computes
        # specific force from MuJoCo's actual IMU-site orientation and gravity.
        if norm([a-b for a, b in zip(actual_force, force_sensor)]) > .02:
            raise RuntimeError(f'MuJoCo IMU frame did not produce the requested {face} face')
        samples = window(lambda index: sample_from_mujoco_data(
            model, data, index * 2, index * .02,
            accel_bias_m_s2=ACCEL_BIAS, accel_scale=ACCEL_SCALE,
            gyro_bias_rad_s=GYRO_BIAS, static=True))
        captures[face] = dict(mean=statistics_for(samples)['mean'], samples=samples)
    return captures


def mount_captures(model_path):
    captures = []
    poses = ((0., 0.), (18., 0.), (0., 18.), (-15., 10.))
    for heading in (0, 180):
        for roll_deg, pitch_deg in poses[:3]:
            body_quaternion = rpy(math.radians(roll_deg), math.radians(pitch_deg),
                                  math.radians(heading))
            model = build_model(model_path, body_quaternion, MOUNT_WXYZ)
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            expected = rotation_matrix_transpose_vector(body_rotation(data, model), [0., 0., G])
            samples = window(lambda index: sample_from_mujoco_data(
                model, data, index * 2, index * .02,
                accel_bias_m_s2=ACCEL_BIAS, accel_scale=ACCEL_SCALE,
                gyro_bias_rad_s=GYRO_BIAS, static=True))
            captures.append(dict(heading=heading, expected=expected,
                                 mean=statistics_for(samples)['mean'], samples=samples))
    return captures


def run(model_path):
    dynamic_model = mujoco.MjModel.from_xml_path(str(model_path))
    dynamic_data = mujoco.MjData(dynamic_model)
    dynamic_data.qvel[3:6] = [.1, .2, -.3]
    mujoco.mj_forward(dynamic_model, dynamic_data)
    dynamic_sample = sample_from_mujoco_data(dynamic_model, dynamic_data, 1, .02)
    expected_accel_counts = [round(float(value) * ACCEL_COUNTS_PER_M_S2)
                             for value in dynamic_data.sensor('imu_accel').data]
    expected_gyro_counts = [round(float(value) * GYRO_COUNTS_PER_RAD_S)
                            for value in dynamic_data.sensor('imu_ang_vel').data]
    if (dynamic_sample['raw_acceleration'] != expected_accel_counts
            or dynamic_sample['raw_angular_velocity'] != expected_gyro_counts):
        raise RuntimeError('Dynamic MuJoCo sensor readings did not convert to QMI counts')

    profile = empty_profile()
    profile['device_label'] = 'mujoco-axeva-verification'
    profile['demo'] = True
    profile['calibrated']['gyro'] = True
    gyro_model = build_model(model_path, [1., 0., 0., 0.], MOUNT_WXYZ)
    gyro_samples = window(lambda index: sample_static(
        gyro_model, timestamp=index * 2, host_time=index * .02))
    gyro_stats = statistics_for(gyro_samples)
    profile['gyro_bias_rad_s'] = gyro_stats['mean']['angular_velocity_rad_s']

    faces = face_captures(model_path)
    matrix, offset, accel_quality = fit_accel(faces)
    profile['accel_matrix'], profile['accel_offset'] = matrix, offset
    profile['calibrated']['accel'] = True
    profile['quality']['accel'] = accel_quality

    captures = mount_captures(model_path)
    mount, mount_quality = fit_mount(captures, profile)
    profile['sensor_to_body_wxyz'] = mount
    profile['calibrated']['mount'] = True
    profile['quality']['mount'] = mount_quality

    verify_roll, verify_pitch = math.radians(11.), math.radians(-13.)
    verify_model = build_model(model_path, rpy(verify_roll, verify_pitch), MOUNT_WXYZ)
    verify_data = mujoco.MjData(verify_model)
    mujoco.mj_forward(verify_model, verify_data)
    expected = rotation_matrix_transpose_vector(body_rotation(verify_data, verify_model),
                                                [0., 0., G])
    verify_samples = window(lambda index: sample_from_mujoco_data(
        verify_model, verify_data, index * 2, index * .02,
        accel_bias_m_s2=ACCEL_BIAS, accel_scale=ACCEL_SCALE,
        gyro_bias_rad_s=GYRO_BIAS, static=True))
    verification = verify_static(verify_samples, profile, expected)

    incorrect = dict(profile)
    incorrect['sensor_to_body_wxyz'] = [1., 0., 0., 0.]
    incorrect_verification = verify_static(verify_samples, incorrect, expected)
    # The fitted affine correction inverts measured = scale * truth + bias.
    # fit_accel assumes standard G; account for the gravity used in the MJCF.
    local_g = norm(verify_model.opt.gravity)
    target_scale = [G / (local_g * s) for s in ACCEL_SCALE]
    target_offset = [-s*b for s, b in zip(target_scale, ACCEL_BIAS)]
    errors = {
        'scale_max_abs': max(abs(matrix[i][i]-target_scale[i]) for i in range(3)),
        'offset_max_m_s2': max(abs(x-y) for x, y in zip(offset, target_offset)),
        'gyro_bias_max_rad_s': max(abs(x-y) for x, y in zip(profile['gyro_bias_rad_s'], GYRO_BIAS)),
        'mount_deg': math.degrees(2 * math.acos(min(1., abs(dot(mount, MOUNT_WXYZ))))),
    }
    limits = dict(scale_max_abs=.002, offset_max_m_s2=.005, gyro_bias_max_rad_s=.0011,
                  mount_deg=.1)
    recovery_passed = all(errors[name] < limit for name, limit in limits.items())
    report = dict(
        simulator='MuJoCo', simulator_version=mujoco.__version__, model=str(model_path),
        model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),
        source='Axeva robot.xml IMU site and MuJoCo gravity/kinematics',
        dynamic_adapter=dict(angular_velocity_sensor_rad_s=dynamic_data.sensor('imu_ang_vel').data.tolist(),
                             acceleration_sensor_m_s2=dynamic_data.sensor('imu_accel').data.tolist(),
                             qmi_raw_angular_velocity=dynamic_sample['raw_angular_velocity'],
                             qmi_raw_acceleration=dynamic_sample['raw_acceleration']),
        injected_error=dict(accel_scale=ACCEL_SCALE, accel_bias_m_s2=ACCEL_BIAS,
                            gyro_bias_rad_s=GYRO_BIAS, sensor_to_body_wxyz=MOUNT_WXYZ),
        recovered=dict(accel_matrix=matrix, accel_offset_m_s2=offset,
                       gyro_bias_rad_s=profile['gyro_bias_rad_s'],
                       sensor_to_body_wxyz=mount),
        calibration=dict(accel=accel_quality, mount=mount_quality),
        parameter_recovery=dict(errors=errors, limits=limits, passed=recovery_passed),
        held_out_pose=verification,
        incorrect_mount_control=dict(result=incorrect_verification,
                                     correctly_failed=not incorrect_verification['passed']),
        scope='Synthetic software verification from the MJCF kinematic reference. '
              'It does not validate physical sensor noise, mounting, dynamic acceleration '
              'errors, or the robot hardware.',
    )
    report['passed'] = recovery_passed and verification['passed'] and not incorrect_verification['passed']
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=DEFAULT_MODEL)
    parser.add_argument('--report', type=Path,
                        default=PROJECT_ROOT / 'tmp/calibration-workbench/mujoco-verification.json')
    args = parser.parse_args()
    if not args.model.is_file():
        parser.error(f'MJCF file not found: {args.model}')
    report = run(args.model.resolve())
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    print(f'Report written to {args.report}')
    if not report['passed']:
        raise SystemExit('MuJoCo calibration verification failed. Inspect the report above.')


if __name__ == '__main__':
    main()
