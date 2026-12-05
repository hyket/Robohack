"""Validate the Go1 input fields shared by ROS and replay."""

from math import hypot, inf, isfinite
from numbers import Real

import numpy as np


JOINT_STATES = '/joint_states'
IMU = '/imu/data'
CMD_VEL = '/cmd_vel'
JOINT_TARGETS = '/go1/joint_targets'
JOINT_NAMES = tuple(
    f'{leg}_{joint}_joint'
    for leg in ('FR', 'FL', 'RR', 'RL')
    for joint in ('hip', 'thigh', 'calf')
)
NS_PER_SECOND = 1_000_000_000
POLICY_LIMIT = float(np.finfo(np.float32).max)


def finite_vector(values, size, limit=inf):
    values = tuple(values)
    if len(values) != size or any(
        isinstance(value, bool) or not isinstance(value, Real)
        or not isfinite(value) or abs(value) > limit
        for value in values
    ):
        raise ValueError(f'expected {size} finite numbers in range')
    return values


def stamp_ns(sec, nanosec):
    if type(sec) is not int or type(nanosec) is not int or not 0 <= nanosec < NS_PER_SECOND:
        raise ValueError('invalid ROS stamp')
    return sec * NS_PER_SECOND + nanosec


def read_joints(names, position, velocity, frame_id, effort):
    if tuple(names) != JOINT_NAMES:
        raise ValueError('joint names are missing or out of order')
    if frame_id != '' or len(effort):
        raise ValueError('expected empty effort and frame_id')
    return (finite_vector(position, len(JOINT_NAMES), POLICY_LIMIT),
            finite_vector(velocity, len(JOINT_NAMES), POLICY_LIMIT))


def read_orientation(frame_id, quaternion_wxyz, covariance, *, angular_velocity=None,
                     linear_acceleration=None, angular_velocity_covariance=None,
                     linear_acceleration_covariance=None):
    if frame_id != 'imu_link' or finite_vector(covariance, 9)[0] == -1:
        raise ValueError('orientation unavailable in imu_link')
    orientation = finite_vector(quaternion_wxyz, 4, POLICY_LIMIT)
    if hypot(*orientation) < 1e-6:
        raise ValueError('invalid IMU quaternion')
    for value, size in ((angular_velocity, 3), (linear_acceleration, 3),
                        (angular_velocity_covariance, 9), (linear_acceleration_covariance, 9)):
        if value is not None:
            finite_vector(value, size)
    return orientation


def read_velocity(linear, angular):
    vx, vy, vz = finite_vector(linear, 3, POLICY_LIMIT)
    roll, pitch, yaw = finite_vector(angular, 3, POLICY_LIMIT)
    if any((vy, vz, roll, pitch)):
        raise ValueError('expected forward and yaw rates only')
    return vx, 0.0, yaw
