"""Match Go1 telemetry and compute joint targets for live and recorded inputs."""

from math import hypot, isfinite
from pathlib import Path

import numpy as np

from T3 import policy as t3_policy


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
STATE_TIMEOUT_NS = 100_000_000
VELOCITY_TIMEOUT_NS = 250_000_000
ZERO_VELOCITY = (0.0, 0.0, 0.0)
PERIOD_NS = t3_policy.PERIOD_NS
POLICY_NUMBER_LIMIT = float(np.finfo(np.float32).max)


def load_policy():
    checkpoint = Path(t3_policy.__file__).with_name('checkpoints') / 'B.R.U.T.npz'
    return t3_policy.WalkTheseWays(checkpoint)


def finite_vector(values, size, *, limit=float('inf')):
    if len(values) != size or any(
        type(value) not in (int, float) or not isfinite(value) or abs(value) > limit
        for value in values
    ):
        raise ValueError(f'expected {size} finite numbers')
    return tuple(values)


def stamp_ns(header):
    seconds = header['stamp']['sec']
    nanoseconds = header['stamp']['nanosec']
    if type(seconds) is not int or type(nanoseconds) is not int or not 0 <= nanoseconds < NS_PER_SECOND:
        raise ValueError('invalid ROS stamp')
    return seconds * NS_PER_SECOND + nanoseconds


def read_joints(message):
    if tuple(message['name']) != JOINT_NAMES:
        raise ValueError('joint names are missing or out of order')
    if message.get('effort', ()) or message['header'].get('frame_id', '') != '':
        raise ValueError('expected empty effort and frame_id')
    return (
        finite_vector(message['position'], len(JOINT_NAMES), limit=POLICY_NUMBER_LIMIT),
        finite_vector(message['velocity'], len(JOINT_NAMES), limit=POLICY_NUMBER_LIMIT),
    )


def read_orientation(message):
    if message['header']['frame_id'] != 'imu_link':
        raise ValueError('expected imu_link')
    covariance = finite_vector(message['orientation_covariance'], 9)
    orientation = finite_vector(
        tuple(message['orientation'][key] for key in ('w', 'x', 'y', 'z')), 4, limit=POLICY_NUMBER_LIMIT
    )
    if covariance[0] == -1 or hypot(*orientation) < 1e-6:
        raise ValueError('IMU orientation unavailable')
    for field in ('angular_velocity', 'linear_acceleration'):
        if field in message:
            finite_vector(tuple(message[field][key] for key in ('x', 'y', 'z')), 3)
        if field + '_covariance' in message:
            finite_vector(message[field + '_covariance'], 9)
    return orientation


def read_velocity(message):
    vx, vy, vz = finite_vector(tuple(message['linear'][key] for key in ('x', 'y', 'z')), 3, limit=POLICY_NUMBER_LIMIT)
    roll, pitch, yaw = finite_vector(
        tuple(message['angular'][key] for key in ('x', 'y', 'z')), 3, limit=POLICY_NUMBER_LIMIT
    )
    if any((vy, vz, roll, pitch)):
        raise ValueError('expected forward and yaw rates only')
    return vx, 0.0, yaw


def target_message(stamp, positions):
    sec, nanosec = divmod(stamp, NS_PER_SECOND)
    return {
        'header': {'stamp': {'sec': sec, 'nanosec': nanosec}, 'frame_id': ''},
        'joint_names': list(JOINT_NAMES),
        'points': [{
            'positions': positions,
            'velocities': [],
            'accelerations': [],
            'effort': [],
            'time_from_start': {'sec': 0, 'nanosec': 0},
        }],
    }


class Gait:
    def __init__(self, policy):
        self.policy = policy
        self.running = False
        self.last_ros_ns = None
        self._clear_inputs()

    def _clear_inputs(self):
        self.pending = {JOINT_STATES: {}, IMU: {}}
        self.last_stamp = {JOINT_STATES: -1, IMU: -1}
        self.observation = None
        self.observation_stamp = None
        self.observation_received = None
        self.velocity = ZERO_VELOCITY
        self.velocity_received = None

    def _stop(self):
        if self.running:
            self.policy.reset()
            self.running = False

    def ready(self, ros_ns, steady_ns):
        if self.last_ros_ns is not None and ros_ns < self.last_ros_ns:
            self._stop()
            self._clear_inputs()
        self.last_ros_ns = ros_ns

        if self.observation is not None and (
            not 0 <= ros_ns - self.observation_stamp < STATE_TIMEOUT_NS
            or steady_ns - self.observation_received >= STATE_TIMEOUT_NS
        ):
            self.observation = None
        if self.velocity_received is not None and steady_ns - self.velocity_received >= VELOCITY_TIMEOUT_NS:
            self.velocity = ZERO_VELOCITY
            self.velocity_received = None
        if self.observation is None or self.velocity == ZERO_VELOCITY:
            self._stop()
            return False
        return True

    def receive(self, topic, message, ros_ns, steady_ns):
        self.ready(ros_ns, steady_ns)
        try:
            if topic == CMD_VEL:
                self.velocity = read_velocity(message)
                self.velocity_received = steady_ns
                if self.velocity == ZERO_VELOCITY:
                    self._stop()
                return
            stamp = stamp_ns(message['header'])
            state = read_joints(message) if topic == JOINT_STATES else read_orientation(message)
        except (KeyError, TypeError, ValueError, OverflowError):
            return  # Invalid input cannot renew either watchdog.

        if stamp <= self.last_stamp[topic] or not 0 <= ros_ns - stamp < STATE_TIMEOUT_NS:
            return
        self.last_stamp[topic] = stamp
        other_topic = IMU if topic == JOINT_STATES else JOINT_STATES
        other = self.pending[other_topic].pop(stamp, None)
        if other is None:
            self.pending[topic][stamp] = steady_ns, state
        elif steady_ns - other[0] < STATE_TIMEOUT_NS:
            received, peer_state = other
            joints, orientation = (state, peer_state) if topic == JOINT_STATES else (peer_state, state)
            self.observation = orientation, *joints
            self.observation_stamp = stamp
            self.observation_received = received

        # With strictly increasing stamps, an older packet cannot match a future arrival.
        for packets, peer in ((self.pending[topic], other_topic), (self.pending[other_topic], topic)):
            for old_stamp, (received, _) in tuple(packets.items()):
                if (old_stamp <= self.last_stamp[peer] or ros_ns - old_stamp >= STATE_TIMEOUT_NS
                        or steady_ns - received >= STATE_TIMEOUT_NS):
                    del packets[old_stamp]

    def tick(self, ros_ns, steady_ns):
        if not self.ready(ros_ns, steady_ns):
            return None

        self.running = True
        try:
            angles = [float(value) for value in self.policy.step(*self.observation, self.velocity)]
            finite_vector(angles, len(JOINT_NAMES))
        except (ValueError, OverflowError, TypeError):
            self._stop()
            raise
        return angles
