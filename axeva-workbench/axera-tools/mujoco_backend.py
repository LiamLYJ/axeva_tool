"""Axeva MJCF-backed static IMU and virtual servo-source test backend."""
import math
from threading import Lock

import mujoco

from calibration import FACES, G
from math3d import conj, dot, mul, rpy, unit
from model import NAMES
from mujoco_adapter import sample_from_mujoco_data, ACCEL_COUNTS_PER_M_S2, GYRO_COUNTS_PER_RAD_S

MOUNT_WXYZ = [math.cos(math.radians(7.)/2.), 0., 0., math.sin(math.radians(7.)/2.)]
ACCEL_SCALE = [1.025, .982, 1.012]
ACCEL_BIAS = [.16, -.11, .08]
GYRO_BIAS = [.012, -.009, .006]
SERVO_ZERO = [1830+index*23 for index in range(14)]
SERVO_SIGN = [1 if index % 2 else -1 for index in range(14)]


def quaternion_between(source, target):
    a, b = unit(source), unit(target)
    cosine = sum(x*y for x, y in zip(a, b))
    if cosine < -1.+1e-10:
        return [0., 1., 0., 0.]
    cross = [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
    return unit([1.+cosine, *cross])


class MujocoImu:
    def __init__(self, model_path):
        spec = mujoco.MjSpec.from_file(str(model_path))
        spec.site('imu').quat = MOUNT_WXYZ
        self.model = spec.compile()
        self.model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        self.data = mujoco.MjData(self.model)
        self.root = self.model.joint('trunk_base_freejoint').qposadr.item()
        self.joint_qpos = [self.model.joint(name).qposadr.item() for name in NAMES]
        self.lock = Lock()
        self.index = 0
        self.moving = False
        self.freeze = False
        self.set_pose()

    def open(self):
        return dict(source='mujoco', version=mujoco.__version__, who_am_i=5,
                    revision=0, demo=True,
                    injected_error=dict(accel_scale=ACCEL_SCALE, accel_bias_m_s2=ACCEL_BIAS,
                                        gyro_bias_rad_s=GYRO_BIAS,
                                        sensor_to_body_wxyz=MOUNT_WXYZ),
                    virtual_servo_encoder=dict(zero=SERVO_ZERO, sign=SERVO_SIGN,
                                               counts_per_revolution=4096))

    def set_pose(self, face=None, angles=(0., 0.), heading=0, moving=False, freeze=False):
        if face:
            sensor_to_world = quaternion_between(FACES[face], [0., 0., 1.])
            pose = mul(sensor_to_world, conj(MOUNT_WXYZ))
        else:
            pose = rpy(*(math.radians(value) for value in (*angles, heading)))
        with self.lock:
            self.moving, self.freeze = moving, freeze
            self.data.qpos[self.root+3:self.root+7] = pose
            self.data.qvel[:] = 0.
            self.data.qacc[:] = 0.
            mujoco.mj_inverse(self.model, self.data)
            self.data.qfrc_applied[:] = self.data.qfrc_inverse
            mujoco.mj_forward(self.model, self.data)

    def set_joint_pose(self, angles):
        with self.lock:
            for address, value in zip(self.joint_qpos, angles):
                self.data.qpos[address] = value
            self.data.qvel[:] = 0.
            self.data.qacc[:] = 0.
            mujoco.mj_forward(self.model, self.data)

    def snapshot_pose(self, port, ids, angles):
        if ids != list(range(10, 15))+[30, 31, 32, 33]+list(range(20, 25)):
            raise ValueError('MuJoCo virtual servo IDs do not match actuator order')
        self.set_joint_pose(angles)
        positions = []
        with self.lock:
            measured = self.data.qpos[self.joint_qpos].tolist()
        for angle, zero, sign in zip(measured, SERVO_ZERO, SERVO_SIGN):
            count = zero+sign*round(angle*4096/(2*math.pi))
            if not 0 <= count <= 4095:
                raise ValueError('Virtual encoder count exceeded one-turn range')
            positions.append(count)
        return dict(positions=positions, torque=[0]*14, mouth_torque=0,
                    offset_bytes=[[0, 0] for _ in ids],
                    ids=ids, port='MuJoCo virtual encoder', duration_s=0.,
                    source='mujoco', injected_zero=SERVO_ZERO, injected_sign=SERVO_SIGN)

    def align_supported_pose(self):
        with self.lock:
            self.data.qpos[self.root+3:self.root+7] = [1., 0., 0., 0.]
            mujoco.mj_forward(self.model, self.data)
            normal = unit([a+b for a, b in zip(self.data.site('left_foot').xmat.reshape(3,3)[:,2],
                                                self.data.site('right_foot').xmat.reshape(3,3)[:,2])])
            self.data.qpos[self.root+3:self.root+7] = quaternion_between(normal, [0., 0., 1.])
            mujoco.mj_forward(self.model, self.data)

    def sample(self):
        with self.lock:
            index = self.index
            self.index += 1
            sample = sample_from_mujoco_data(
                self.model, self.data, index*2, index*.02,
                accel_bias_m_s2=ACCEL_BIAS, accel_scale=ACCEL_SCALE,
                gyro_bias_rad_s=GYRO_BIAS, static=True)
            if not self.freeze and index % 2:
                sample['raw_acceleration'][index % 3] += 1
                sample['raw_angular_velocity'][index % 3] += 1
            if self.moving:
                sample['raw_angular_velocity'][0] += 160 if index % 2 else -160
            if self.freeze:
                sample['raw_acceleration'] = [0, 0, 4096]
                sample['raw_angular_velocity'] = [0, 0, 0]
            sample['acceleration_m_s2'] = [value/ACCEL_COUNTS_PER_M_S2
                                           for value in sample['raw_acceleration']]
            sample['angular_velocity_rad_s'] = [value/GYRO_COUNTS_PER_RAD_S
                                                for value in sample['raw_angular_velocity']]
            sample.update(source='mujoco', sim_acceleration_sensor_m_s2=list(
                self.data.sensor('imu_accel').data))
            return sample

    def close(self):
        pass
