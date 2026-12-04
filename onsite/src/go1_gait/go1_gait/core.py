"""Match Go1 telemetry and compute joint targets on replay time."""

from math import hypot, isfinite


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


def finite_vector(values, size):
    if len(values) != size or any(type(value) not in (int, float) or not isfinite(value) for value in values):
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
    return (
        finite_vector(message['position'], len(JOINT_NAMES)),
        finite_vector(message['velocity'], len(JOINT_NAMES)),
    )


def read_orientation(message):
    if message['header']['frame_id'] != 'imu_link':
        raise ValueError('expected imu_link')
    covariance = finite_vector(message['orientation_covariance'], 9)
    orientation = finite_vector(tuple(message['orientation'][key] for key in ('w', 'x', 'y', 'z')), 4)
    if covariance[0] == -1 or hypot(*orientation) < 1e-6:
        raise ValueError('IMU orientation unavailable')
    return orientation


def read_velocity(message):
    vx, vy, vz = finite_vector(tuple(message['linear'][key] for key in ('x', 'y', 'z')), 3)
    roll, pitch, yaw = finite_vector(tuple(message['angular'][key] for key in ('x', 'y', 'z')), 3)
    if any((vy, vz, roll, pitch)):
        raise ValueError('expected forward and yaw rates only')
    return vx, 0.0, yaw


class Gait:
    def __init__(self, policy):
        self.policy = policy
        self.pending = {JOINT_STATES: {}, IMU: {}}
        self.last_stamp = {JOINT_STATES: -1, IMU: -1}
        self.observation = None
        self.observation_stamp = None
        self.observation_received = None
        self.velocity = ZERO_VELOCITY
        self.velocity_received = None
        self.running = False

    def stop(self):
        if self.running:
            self.policy.reset()
            self.running = False

    def expire(self, now_ns):
        if self.observation is not None and (
            now_ns - self.observation_stamp >= STATE_TIMEOUT_NS
            or now_ns - self.observation_received >= STATE_TIMEOUT_NS
        ):
            self.observation = None
        if self.velocity_received is not None and now_ns - self.velocity_received >= VELOCITY_TIMEOUT_NS:
            self.velocity = ZERO_VELOCITY
            self.velocity_received = None
        if self.observation is None or self.velocity == ZERO_VELOCITY:
            self.stop()

    def receive(self, topic, message, now_ns):
        self.expire(now_ns)
        try:
            if topic == CMD_VEL:
                self.velocity = read_velocity(message)
                self.velocity_received = now_ns
                if self.velocity == ZERO_VELOCITY:
                    self.stop()
                return
            stamp = stamp_ns(message['header'])
            state = read_joints(message) if topic == JOINT_STATES else read_orientation(message)
        except (KeyError, TypeError, ValueError, OverflowError):
            return  # Invalid input cannot renew either watchdog.

        if stamp <= self.last_stamp[topic] or not 0 <= now_ns - stamp < STATE_TIMEOUT_NS:
            return
        self.last_stamp[topic] = stamp
        other_topic = IMU if topic == JOINT_STATES else JOINT_STATES
        other = self.pending[other_topic].pop(stamp, None)
        if other is None:
            self.pending[topic][stamp] = state
        else:
            joints, orientation = (state, other) if topic == JOINT_STATES else (other, state)
            self.observation = orientation, *joints
            self.observation_stamp = stamp
            self.observation_received = now_ns

        # With strictly increasing stamps, an older packet cannot match a future arrival.
        for streams, peer in ((self.pending[topic], other_topic), (self.pending[other_topic], topic)):
            for old_stamp in tuple(streams):
                if old_stamp <= self.last_stamp[peer] or now_ns - old_stamp >= STATE_TIMEOUT_NS:
                    del streams[old_stamp]

    def tick(self, now_ns):
        self.expire(now_ns)
        if self.observation is None or self.velocity == ZERO_VELOCITY:
            return None

        angles = [float(value) for value in self.policy.step(*self.observation, self.velocity)]
        finite_vector(angles, len(JOINT_NAMES))
        self.running = True
        return angles
