"""Convert MuJoCo IMU state into the workbench's QMI8658A sample format."""
import math

from calibration import G
from math3d import conj, rotate

ACCEL_COUNTS_PER_M_S2 = 4096. / G
GYRO_COUNTS_PER_RAD_S = 16. / math.radians(1.)
COUNTER_MODULUS = 1 << 24


def qmi_sample(acceleration_sensor_m_s2, angular_velocity_sensor_rad_s,
               orientation_sensor_to_world_wxyz, timestamp_count, host_time,
               temperature_c=25., accel_bias_m_s2=(0., 0., 0.),
               accel_scale=(1., 1., 1.), gyro_bias_rad_s=(0., 0., 0.)):
    """Quantize sensor-frame SI values like the configured QMI8658A driver."""
    acceleration = [acceleration_sensor_m_s2[i] * accel_scale[i] + accel_bias_m_s2[i]
                    for i in range(3)]
    angular_velocity = [angular_velocity_sensor_rad_s[i] + gyro_bias_rad_s[i]
                        for i in range(3)]
    raw_acceleration = [max(-32768, min(32767, round(value * ACCEL_COUNTS_PER_M_S2)))
                        for value in acceleration]
    raw_angular_velocity = [max(-32768, min(32767, round(value * GYRO_COUNTS_PER_RAD_S)))
                            for value in angular_velocity]
    return dict(
        timestamp_count=timestamp_count % COUNTER_MODULUS,
        host_time=host_time,
        temperature_c=temperature_c,
        raw_acceleration=raw_acceleration,
        raw_angular_velocity=raw_angular_velocity,
        acceleration_m_s2=[value / ACCEL_COUNTS_PER_M_S2 for value in raw_acceleration],
        angular_velocity_rad_s=[value / GYRO_COUNTS_PER_RAD_S
                                for value in raw_angular_velocity],
        orientation_wxyz=list(orientation_sensor_to_world_wxyz),
        frame='sensor',
        source='mujoco',
    )


def specific_force_sensor(linear_acceleration_world_m_s2, gravity_world_m_s2,
                          orientation_sensor_to_world_wxyz):
    """Return accelerometer specific force, (a - g), in sensor coordinates."""
    acceleration_relative_to_gravity = [
        linear_acceleration_world_m_s2[i] - gravity_world_m_s2[i]
        for i in range(3)
    ]
    return rotate(conj(orientation_sensor_to_world_wxyz),
                  acceleration_relative_to_gravity)


def sample_from_kinematics(orientation_sensor_to_world_wxyz,
                           angular_velocity_world_rad_s,
                           linear_acceleration_world_m_s2,
                           gravity_world_m_s2, timestamp_count, host_time,
                           temperature_c=25., accel_bias_m_s2=(0., 0., 0.),
                           accel_scale=(1., 1., 1.), gyro_bias_rad_s=(0., 0., 0.)):
    """Convert MuJoCo world-frame kinematics into sensor-frame QMI registers."""
    sensor_from_world = conj(orientation_sensor_to_world_wxyz)
    angular_velocity_sensor = rotate(sensor_from_world, angular_velocity_world_rad_s)
    acceleration_sensor = specific_force_sensor(
        linear_acceleration_world_m_s2, gravity_world_m_s2,
        orientation_sensor_to_world_wxyz)
    return qmi_sample(acceleration_sensor, angular_velocity_sensor,
                      orientation_sensor_to_world_wxyz, timestamp_count,
                      host_time, temperature_c, accel_bias_m_s2, accel_scale,
                      gyro_bias_rad_s)


def sample_from_mujoco_data(model, data, timestamp_count, host_time,
                            temperature_c=25., accel_bias_m_s2=(0., 0., 0.),
                            accel_scale=(1., 1., 1.), gyro_bias_rad_s=(0., 0., 0.),
                            static=False):
    """Read named Axeva MJCF sensors and produce a QMI-shaped sample.

    MuJoCo's accelerometer sensor is used for dynamic samples. For an explicitly
    static pose, gravity is applied from the body's zero world acceleration,
    since a welded body has no generalized acceleration for MuJoCo to report.
    """
    orientation = [float(value) for value in data.sensor('orientation').data]
    angular_velocity = [float(value) for value in data.sensor('imu_ang_vel').data]
    if static:
        gravity = [float(value) for value in model.opt.gravity]
        angular_velocity_world = rotate(orientation, angular_velocity)
        return sample_from_kinematics(
            orientation, angular_velocity_world, [0., 0., 0.], gravity,
            timestamp_count, host_time, temperature_c, accel_bias_m_s2,
            accel_scale, gyro_bias_rad_s)
    else:
        acceleration = [float(value) for value in data.sensor('imu_accel').data]
    return qmi_sample(acceleration, angular_velocity, orientation, timestamp_count,
                      host_time, temperature_c, accel_bias_m_s2, accel_scale,
                      gyro_bias_rad_s)
