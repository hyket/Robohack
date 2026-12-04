from dataclasses import dataclass
from math import hypot, isfinite
from typing import Callable, Optional, Tuple


JOINT_NAMES = (
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
)

Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


@dataclass(frozen=True)
class SdkFrame:
    """Snapshot from the SDK reader, in SI units and ROS axes.

    The reader orders joints by JOINT_NAMES and maps the device counter to an
    increasing sequence for the session, with the same sequence for repeats.
    """

    sequence: int
    position_rad: Tuple[float, ...]
    velocity_rad_s: Tuple[float, ...]
    orientation_wxyz: Optional[Quaternion]
    gyro_rad_s: Optional[Vector3]
    accel_m_s2: Optional[Vector3]


@dataclass(frozen=True)
class TelemetrySample:
    frame: SdkFrame
    stamp_ns: int
    orientation_xyzw: Optional[Quaternion]


def _valid_values(values: Tuple[float, ...], size: int) -> bool:
    return len(values) == size and all(isfinite(value) for value in values)


class TelemetryReader:
    def __init__(
        self,
        read_frame: Callable[[], Optional[SdkFrame]],
        now_ns: Callable[[], int],
    ):
        self._read_frame = read_frame
        self._now_ns = now_ns
        self._last_sequence: Optional[int] = None
        self._last_sample: Optional[TelemetrySample] = None

    def read(self) -> Optional[TelemetrySample]:
        frame = self._read_frame()
        if frame is None:
            return None

        last = self._last_sample
        if self._last_sequence is not None and frame.sequence <= self._last_sequence:
            if last is not None and frame.sequence == self._last_sequence == last.frame.sequence:
                return last
            return None

        self._last_sequence = frame.sequence
        stamp_ns = self._now_ns()
        if stamp_ns <= 0 or (last is not None and stamp_ns <= last.stamp_ns):
            return None
        if not (
            _valid_values(frame.position_rad, len(JOINT_NAMES))
            and _valid_values(frame.velocity_rad_s, len(JOINT_NAMES))
            and (frame.gyro_rad_s is None or _valid_values(frame.gyro_rad_s, 3))
            and (frame.accel_m_s2 is None or _valid_values(frame.accel_m_s2, 3))
        ):
            return None

        orientation = None
        if frame.orientation_wxyz is not None:
            if not _valid_values(frame.orientation_wxyz, 4):
                return None
            w, x, y, z = frame.orientation_wxyz
            norm = hypot(hypot(w, x), hypot(y, z))
            if norm == 0.0 or not isfinite(norm):
                return None
            orientation = (x / norm, y / norm, z / norm, w / norm)

        sample = TelemetrySample(frame, stamp_ns, orientation)
        self._last_sample = sample
        return sample
