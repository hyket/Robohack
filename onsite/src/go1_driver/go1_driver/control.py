from enum import Enum, auto
from logging import getLogger
from math import isfinite

from .telemetry import JOINT_NAMES


_STATE_TIMEOUT_NS = 100_000_000
_VELOCITY_TIMEOUT_NS = 250_000_000
_LOGGER = getLogger(__name__)


class _MotionState(Enum):
    WAITING_FOR_ZERO = auto()
    READY = auto()
    WAITING_FOR_INPUTS = auto()
    MOVING = auto()
    LATCHED = auto()


def _fresh(received_at, now_ns, timeout_ns):
    return received_at is not None and 0 <= now_ns - received_at < timeout_ns


def _fresh_stamp(stamp_ns, ros_ns):
    return stamp_ns > 0 and _fresh(stamp_ns, ros_ns, _STATE_TIMEOUT_NS)


class BenchControl:
    """Apply the ROS input contract to a bench SDK on a single executor thread."""

    def __init__(self, mode, sdk, kp=0.0, kd=0.0):
        if mode not in ("highlevel", "lowlevel"):
            raise ValueError(f"Invalid control mode {mode!r}")
        if not all(isfinite(gain) and gain >= 0.0 for gain in (kp, kd)):
            raise ValueError("kp and kd must be finite and nonnegative.")

        self._mode = mode
        self._sdk = sdk
        self._kp = kp
        self._kd = kd
        self._state = _MotionState.WAITING_FOR_ZERO
        self._velocity = None
        self._velocity_at = None
        self._started_ros = None
        self._target = None
        self._target_stamp = 0
        self._target_at = None
        self._telemetry_stamp = 0
        self._telemetry_at = None

    def update_velocity(self, linear, angular, *, now_ns, ros_ns):
        if not self._check_watchdog(now_ns, ros_ns):
            return
        x, y, z = linear
        roll, pitch, yaw = angular
        if not all(isfinite(value) for value in (*linear, *angular)):
            return
        if z or roll or pitch or (self._mode == "lowlevel" and y):
            return

        if (x, y, yaw) == (0.0, 0.0, 0.0):
            if self._state is _MotionState.MOVING:
                self._request_stop("zero_velocity", _MotionState.READY)
                if self._state is _MotionState.LATCHED:
                    return
            else:
                self._reset_motion(_MotionState.READY)
        else:
            if self._state is _MotionState.WAITING_FOR_ZERO:
                return
            if not _fresh(self._velocity_at, now_ns, _VELOCITY_TIMEOUT_NS):
                self._reset_motion(_MotionState.WAITING_FOR_ZERO)
                return
            if self._state is _MotionState.READY:
                self._state = _MotionState.WAITING_FOR_INPUTS
                self._started_ros = ros_ns
            self._velocity = (x, y, yaw)
        self._velocity_at = now_ns

    def update_targets(self, names, positions, stamp_ns, *, now_ns, ros_ns):
        if not self._check_watchdog(now_ns, ros_ns) or self._mode != "lowlevel":
            return
        if self._started_ros is None or stamp_ns <= max(self._started_ros, self._target_stamp):
            return
        if not _fresh_stamp(stamp_ns, ros_ns):
            return
        if tuple(names) != JOINT_NAMES or len(positions) != len(JOINT_NAMES):
            return
        if not all(isfinite(position) for position in positions):
            return

        self._target = tuple(positions)
        self._target_stamp = stamp_ns
        self._target_at = now_ns

    def update_telemetry(self, sample, *, now_ns, ros_ns):
        if not self._check_watchdog(now_ns, ros_ns) or sample is None:
            return
        if sample.stamp_ns <= self._telemetry_stamp or not _fresh_stamp(sample.stamp_ns, ros_ns):
            return
        if self._mode == "lowlevel" and sample.orientation_xyzw is None:
            return
        self._telemetry_stamp = sample.stamp_ns
        self._telemetry_at = now_ns

    def step(self, *, now_ns, ros_ns):
        if self._state not in (_MotionState.WAITING_FOR_INPUTS, _MotionState.MOVING):
            return
        reason = self._missing_input(now_ns, ros_ns)
        if reason is not None:
            if self._state is _MotionState.MOVING:
                self.stop(reason)
            return
        try:
            if self._mode == "highlevel":
                self._sdk.send_velocity(*self._velocity)
            else:
                self._sdk.send_joint_targets(self._target, kp=self._kp, kd=self._kd)
        except (OverflowError, OSError, ValueError):
            self._request_stop("sdk_error", _MotionState.LATCHED)
            return
        self._state = _MotionState.MOVING

    def stop(self, reason):
        """Latch control and stop the bench SDK if it has an active command."""
        if self._state is _MotionState.MOVING:
            self._request_stop(reason, _MotionState.LATCHED)
        else:
            self._reset_motion(_MotionState.LATCHED)

    def _reset_motion(self, state):
        self._state = state
        self._started_ros = None
        self._velocity = None
        self._target = None
        self._target_at = None

    def _missing_input(self, now_ns, ros_ns):
        if not _fresh(self._velocity_at, now_ns, _VELOCITY_TIMEOUT_NS):
            return "cmd_vel_timeout"
        if not (
            _fresh(self._telemetry_at, now_ns, _STATE_TIMEOUT_NS)
            and _fresh_stamp(self._telemetry_stamp, ros_ns)
        ):
            return "telemetry_timeout"
        if self._mode == "lowlevel" and not (
            self._target is not None
            and _fresh(self._target_at, now_ns, _STATE_TIMEOUT_NS)
            and _fresh_stamp(self._target_stamp, ros_ns)
        ):
            return "joint_targets_timeout"
        return None

    def _check_watchdog(self, now_ns, ros_ns):
        if self._state is _MotionState.MOVING:
            reason = self._missing_input(now_ns, ros_ns)
            if reason is not None:
                self.stop(reason)
        return self._state is not _MotionState.LATCHED

    def _request_stop(self, reason, state):
        self._reset_motion(state)
        try:
            self._sdk.stop(reason)
        except (OverflowError, OSError, ValueError):
            self._state = _MotionState.LATCHED
            _LOGGER.exception("Bench stop failed (%s). Motion is latched.", reason)
