from logging import getLogger
from math import isfinite

from .telemetry import JOINT_NAMES


_STATE_TIMEOUT_NS = 100_000_000
_VELOCITY_TIMEOUT_NS = 250_000_000
_LOGGER = getLogger(__name__)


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
        self._armed = False
        self._moving = False
        self._latched = False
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
            if self._moving:
                self._request_stop("zero_velocity")
                if self._latched:
                    return
            self._armed = True
            self._started_ros = None
            self._velocity = None
            self._target = None
        else:
            if not self._armed or not _fresh(self._velocity_at, now_ns, _VELOCITY_TIMEOUT_NS):
                self._armed = False
                self._started_ros = None
                self._velocity = None
                self._target = None
                return
            if self._velocity is None:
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
        if not self._check_watchdog(now_ns, ros_ns) or self._velocity is None:
            return
        if self._missing_input(now_ns, ros_ns) is not None:
            return
        try:
            if self._mode == "highlevel":
                self._sdk.send_velocity(*self._velocity)
            else:
                self._sdk.send_joint_targets(self._target, kp=self._kp, kd=self._kd)
        except (OverflowError, OSError, ValueError):
            self._trip("sdk_error")
            return
        self._moving = True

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
        if self._moving:
            reason = self._missing_input(now_ns, ros_ns)
            if reason is not None:
                self._trip(reason)
        return not self._latched

    def _trip(self, reason):
        self._latched = True
        self._request_stop(reason)

    def _request_stop(self, reason):
        self._moving = False
        try:
            self._sdk.stop(reason)
        except (OverflowError, OSError, ValueError):
            self._latched = True
            _LOGGER.exception("Bench stop failed (%s). Motion is latched.", reason)
