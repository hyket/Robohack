"""CPU scan-to-keyframe odometry. No ROS, commands, map or ground truth."""
from bisect import bisect_left, bisect_right
import ctypes
from dataclasses import dataclass
import math
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp


MAX_CORRECTION_AGE_S = .25
MAX_SPEED_MPS = .8


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def rz(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def valid_quaternion(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-6:
        return None
    return q / np.linalg.norm(q)


class Attitudes:
    def __init__(self):
        self.samples = []
        self.origin_yaw = None

    def add(self, stamp, quaternion, angular_velocity=None):
        q = valid_quaternion(quaternion)
        if q is None or not math.isfinite(stamp):
            return False
        if self.samples and stamp <= self.samples[-1][0]:
            return False
        if self.origin_yaw is None:
            self.origin_yaw = Rotation.from_quat(q).as_euler('xyz')[2]
        rot = Rotation.from_euler('z', -self.origin_yaw) * Rotation.from_quat(q)
        self.samples.append((stamp, rot.as_quat(), angular_velocity))
        if len(self.samples) > 600:
            del self.samples[0]
        return True

    def latest_before(self, stamp):
        j = bisect_right(self.samples, stamp, key=lambda s: s[0])
        return self.samples[j-1] if j else None

    def at(self, stamp):
        if not self.samples or stamp < self.samples[0][0] or stamp > self.samples[-1][0]:
            return None
        j = bisect_left(self.samples, stamp, key=lambda s: s[0])
        right, right_q, _ = self.samples[j]
        if right == stamp:
            return Rotation.from_quat(right_q)
        left, left_q, _ = self.samples[j-1]
        if right-left > .1:
            return None
        return Slerp([left, right], Rotation.from_quat([left_q, right_q]))([stamp])[0]


def project(ranges, angle_min, increment, lo, hi, attitude, offset):
    """Level rays, including trunk->laser lever arm. Preserve scan indices."""
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(len(ranges))*increment
    valid = np.isfinite(ranges) & (ranges > max(lo, .25)) & (ranges < hi-.02)
    indices = np.flatnonzero(valid)
    points = np.column_stack((ranges[valid]*np.cos(angles[valid]), ranges[valid]*np.sin(angles[valid]), np.zeros(valid.sum())))
    yaw = attitude.as_euler('xyz')[2]
    leveled = (Rotation.from_euler('z', -yaw)*attitude).apply(points+np.asarray(offset))
    return leveled[:, :2], indices, float(yaw)


@dataclass
class Result:
    accepted: bool
    reason: str
    rmse: float = math.inf
    support: int = 0


def surface_normals_numpy(points, indices):
    """Estimate normals on contiguous, nearly straight sections at several spans."""
    normals = np.zeros_like(points)
    for half_width in (1, 2, 4, 8, 16):
        if len(points) <= 2*half_width:
            break
        left, right = points[:-2*half_width], points[2*half_width:]
        center = points[half_width:-half_width]
        chord = right-left
        span = np.linalg.norm(chord, axis=1)
        normal = np.column_stack((-chord[:, 1], chord[:, 0])) / np.maximum(span[:, None], 1e-9)
        straight = np.abs(np.sum((center-left)*normal, axis=1)) < .025
        for quarter in (half_width//2, 3*half_width//2):
            if 0 < quarter < 2*half_width:
                neighbor = points[quarter:quarter+len(left)]
                straight &= np.abs(np.sum((neighbor-left)*normal, axis=1)) < .035
        contiguous = indices[2*half_width:]-indices[:-2*half_width] == 2*half_width
        valid = contiguous & straight & (span > .075) & (span < .9)
        normals[half_width:-half_width][valid] = normal[valid]
    return normals


def load_surface_normals(library_path):
    library = ctypes.CDLL(str(library_path))
    kernel = library.go1_surface_normals
    xy = np.ctypeslib.ndpointer(dtype=np.float64, ndim=2, flags=('C_CONTIGUOUS', 'ALIGNED'))
    beams = np.ctypeslib.ndpointer(dtype=np.int64, ndim=1, flags=('C_CONTIGUOUS', 'ALIGNED'))
    kernel.argtypes = [xy, beams, ctypes.c_size_t, xy]
    kernel.restype = None

    def surface_normals_cpp(points, indices):
        points = np.ascontiguousarray(points, dtype=np.float64)
        indices = np.ascontiguousarray(indices, dtype=np.int64)
        if points.shape != (indices.size, 2) or indices.ndim != 1:
            raise ValueError('expected Nx2 scan points and N beam indices')
        normals = np.empty_like(points)
        kernel(points, indices, len(points), normals)
        return normals

    return surface_normals_cpp


_native_library = Path(__file__).resolve().with_name('libgo1_scan_normals.so')
surface_normals = (
    load_surface_normals(_native_library) if _native_library.is_file() else surface_normals_numpy
)


class Estimator:
    def __init__(self):
        self.position = np.zeros(2)
        self.reference = None
        self.last_stamp = None
        self.velocity = np.zeros(2)
        self.recovery = None

    def keyframe(self, points, indices, yaw):
        normals = surface_normals(points, indices)
        valid = np.any(normals != 0, axis=1)
        if valid.sum() < 40:
            return False
        self.reference = points[valid].copy()
        self.normals = normals[valid]
        self.tree = cKDTree(self.reference)
        self.anchor = self.position.copy()
        self.anchor_yaw = yaw
        self.translation = np.zeros(2)
        return True

    def correspondences(self, moved, gate):
        distance, ids = self.tree.query(moved)
        nearby = distance < gate
        ids = ids[nearby]
        normals = self.normals[ids]
        residual = np.sum(normals*(self.reference[ids]-moved[nearby]), axis=1)
        return ids, normals, residual

    def observable(self, ids, h, minimum):
        eigenvalues, directions = np.linalg.eigh(h)
        if eigenvalues[0] <= eigenvalues[1]/80:
            return False
        # Noise on parallel walls can make the Hessian invertible by itself.
        # Require distinct reference beams whose normals constrain its weak axis.
        weak_support = np.abs(self.normals[np.unique(ids)] @ directions[:, 0]) >= .5
        return np.count_nonzero(weak_support) >= minimum

    def match(self, rotated, dt, recovering):
        t = self.translation.copy()
        gate = 1.15 if recovering else min(.6, .12 + dt*.6)
        for _ in range(15):
            ids, n, residual = self.correspondences(rotated+t, gate)
            if len(residual) < 40:
                return t, Result(False, 'low_overlap')
            if not recovering:
                keep = np.abs(residual) < max(.025, min(.15, np.quantile(np.abs(residual), .85)))
                ids, n, residual = ids[keep], n[keep], residual[keep]
            if len(residual) < max(35, int(.18*len(rotated))):
                return t, Result(False, 'low_support')
            weight = np.minimum(1., .025/np.maximum(np.abs(residual), 1e-9))
            h = n.T @ (weight[:, None]*n)
            if not self.observable(ids, h, 5):
                return t, Result(False, 'degenerate_geometry')
            step = np.linalg.solve(h, n.T@(weight*residual))
            t += step
            if np.linalg.norm(step) < 1e-4:
                break

        ids, n, residual = self.correspondences(rotated+t, .25 if recovering else gate)
        keep = np.abs(residual) < (.045 if recovering else .06)
        ids, n, residual = ids[keep], n[keep], residual[keep]
        count = len(residual)
        required = max(40, (.65 if recovering else .18)*len(rotated))
        if count < required:
            return t, Result(False, 'low_support', support=count)
        if not self.observable(ids, n.T @ n, 12 if recovering else 5):
            return t, Result(False, 'degenerate_geometry', support=count)
        return t, Result(True, 'tracking', float(np.sqrt(np.mean(residual**2))), count)

    def update(self, points, indices, yaw, stamp):
        if len(points) < 60 or not np.isfinite(points).all() or not np.isfinite([yaw, stamp]).all():
            self.recovery = None
            return Result(False, 'invalid_scan')
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return Result(False, 'nonmonotonic_scan')
        if self.reference is None:
            if not self.keyframe(points, indices, yaw):
                return Result(False, 'insufficient_geometry')
            self.last_stamp = stamp
            return Result(True, 'initialized', 0., len(self.reference))
        dt = stamp-self.last_stamp
        recovering = dt > MAX_CORRECTION_AGE_S
        rotated = points @ rz(wrap(yaw-self.anchor_yaw)).T
        t, result = self.match(rotated, dt, recovering)
        if not result.accepted:
            self.recovery = None
            return result
        candidate = self.anchor + rz(self.anchor_yaw)@t
        displacement = candidate-self.position
        if np.linalg.norm(displacement) > min(1.0, .03+MAX_SPEED_MPS*dt):
            self.recovery = None
            return Result(False, 'innovation_rejected', result.rmse, result.support)
        if recovering:
            previous = self.recovery
            self.recovery = (stamp, candidate)
            if previous is None or not (
                0 < stamp-previous[0] <= .15
                and np.linalg.norm(candidate-previous[1]) <= .03+MAX_SPEED_MPS*(stamp-previous[0])
            ):
                return Result(False, 'recovery_pending', result.rmse, result.support)
            self.velocity[:] = 0.
        else:
            measured_velocity = displacement/dt
            speed = np.linalg.norm(measured_velocity)
            measured_velocity *= MAX_SPEED_MPS/max(speed, MAX_SPEED_MPS)
            self.velocity += -math.expm1(-dt/.15)*(measured_velocity-self.velocity)
        self.recovery = None
        self.position = candidate
        self.translation = t
        self.last_stamp = stamp
        # Fixed keyframes while stationary avoid integrating frame-to-frame noise.
        if np.linalg.norm(t) > .20 or abs(wrap(yaw-self.anchor_yaw)) > .25:
            self.keyframe(points, indices, yaw)
        return result
