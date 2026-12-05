"""Match validated telemetry and run the policy against two clock domains."""

from dataclasses import dataclass
from pathlib import Path

from T3 import policy as t3_policy

from .inputs import JOINT_NAMES, finite_vector


PERIOD_NS = t3_policy.PERIOD_NS
STATE_TIMEOUT_NS = 100_000_000
VELOCITY_TIMEOUT_NS = 250_000_000
JOINTS = 'joints'
ORIENTATION = 'orientation'


def load_policy():
    checkpoint = Path(t3_policy.__file__).with_name('checkpoints') / 'B.R.U.T.npz'
    return t3_policy.WalkTheseWays(checkpoint)


@dataclass(frozen=True)
class Observation:
    stamp_ns: int
    received_ns: int
    orientation: tuple
    positions: tuple
    velocities: tuple


class Gait:
    def __init__(self, policy):
        self._policy = policy
        self._running = False
        self._last_ros_ns = None
        self._clear_inputs()

    def _clear_inputs(self):
        self._pending = {JOINTS: {}, ORIENTATION: {}}
        self._last_stamp = {JOINTS: -1, ORIENTATION: -1}
        self._observation = None
        self._command = None

    def _stop(self):
        if self._running:
            self._policy.reset()
            self._running = False

    def ready(self, ros_ns, steady_ns):
        if self._last_ros_ns is not None and ros_ns < self._last_ros_ns:
            self._stop()
            self._clear_inputs()
        self._last_ros_ns = ros_ns

        obs = self._observation
        if obs is not None and (not 0 <= ros_ns - obs.stamp_ns < STATE_TIMEOUT_NS
                                or steady_ns - obs.received_ns >= STATE_TIMEOUT_NS):
            self._observation = None
        if self._command is not None and steady_ns - self._command[0] >= VELOCITY_TIMEOUT_NS:
            self._command = None
        if self._observation is None or self._command is None:
            self._stop()
            return False
        return True

    def receive_velocity(self, velocity, ros_ns, steady_ns):
        self.ready(ros_ns, steady_ns)
        self._command = (steady_ns, velocity) if any(velocity) else None
        if self._command is None:
            self._stop()

    def receive_joints(self, stamp, joints, ros_ns, steady_ns):
        self._receive_telemetry(JOINTS, ORIENTATION, stamp, joints, ros_ns, steady_ns)

    def receive_imu(self, stamp, orientation, ros_ns, steady_ns):
        self._receive_telemetry(ORIENTATION, JOINTS, stamp, orientation, ros_ns, steady_ns)

    def _receive_telemetry(self, stream, peer, stamp, value, ros_ns, steady_ns):
        self.ready(ros_ns, steady_ns)
        if stamp <= self._last_stamp[stream] or not 0 <= ros_ns - stamp < STATE_TIMEOUT_NS:
            return
        self._last_stamp[stream] = stamp
        match = self._pending[peer].pop(stamp, None)
        if match is None:
            self._pending[stream][stamp] = steady_ns, value
        else:
            received_ns, peer_value = match
            if steady_ns - received_ns < STATE_TIMEOUT_NS:
                joints, orientation = (value, peer_value) if stream == JOINTS else (peer_value, value)
                self._observation = Observation(stamp, received_ns, orientation, *joints)

        # When the other stream has passed a stamp, it cannot complete that pair.
        for side, other in ((stream, peer), (peer, stream)):
            pending = self._pending[side]
            for old_stamp, (received_ns, _) in tuple(pending.items()):
                if (old_stamp <= self._last_stamp[other] or ros_ns - old_stamp >= STATE_TIMEOUT_NS
                        or steady_ns - received_ns >= STATE_TIMEOUT_NS):
                    del pending[old_stamp]

    def tick(self, ros_ns, steady_ns):
        if not self.ready(ros_ns, steady_ns):
            return None

        obs = self._observation
        self._running = True
        try:
            angles = self._policy.step(obs.orientation, obs.positions, obs.velocities, self._command[1])
            return list(map(float, finite_vector(angles, len(JOINT_NAMES))))
        except (ValueError, OverflowError, TypeError):
            self._stop()
            raise
