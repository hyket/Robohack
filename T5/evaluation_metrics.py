"""Scoring rules for the public T5 course, independent of ROS and Gazebo I/O."""

from collections import defaultdict
import json
import math
import re


NS_PER_SECOND = 1_000_000_000
STEP_NS = 1_000_000
CONTACT_FORCE_N = 5.0
CONTACT_DURATION_NS = 20_000_000
POSE_PERIOD_NS = 50_000_000
FEET = {'FL_foot', 'FR_foot', 'RL_foot', 'RR_foot'}
FLOOR = {'floor', 'ground_plane'}

CONTACT = re.compile(r'^contact \{\n(.*?)^\}\n', re.MULTILINE | re.DOTALL)
CONTACT_TIME = re.compile(r'^time \{\n  sec: (\d+)\n  nsec: (\d+)\n\}$', re.MULTILINE)
COLLISIONS = re.compile(r'^  collision[12]: "([^"]+)"$', re.MULTILINE)
BODY_FORCE = tuple(
    re.compile(rf'^    body_{index}_wrench \{{\n      force \{{\n'
               r'        x: (\S+)\n        y: (\S+)\n        z: (\S+)\n      \}$', re.MULTILINE)
    for index in (1, 2)
)


def pose_error(pose, goal):
    x, y, yaw = pose
    gx, gy, gyaw = goal
    delta = yaw - gyaw
    return math.hypot(x - gx, y - gy), abs(math.atan2(math.sin(delta), math.cos(delta)))


def detection_ids(data):
    message = json.loads(data)
    ids = message.get('ids') if isinstance(message, dict) else None
    if not isinstance(ids, list) or any(type(i) is not int or not 0 <= i < 50 for i in ids):
        raise ValueError('expected an ids array of DICT_4X4_50 integers')
    return set(ids)


def marker_points(count, total):
    return 5 * (2 * count >= total) + 7 * (5 * count >= 4 * total)


def marker_report(ids, total, malformed):
    scene_ids = sorted(i for i in ids if i < total)
    return {
        'scene_total': total,
        'scene_ids_reported': scene_ids,
        'coverage': len(scene_ids) / total,
        'points_before_visibility_check': marker_points(len(scene_ids), total),
        'ids_not_in_scene': sorted(i for i in ids if i >= total),
        'malformed_messages': malformed,
    }


class PoseTracker:
    def __init__(self, goal):
        self.goal = goal
        self.final = None
        self.goal_pose = None
        self.samples = {}

    def observe(self, start, stamp, pose):
        if stamp < start or stamp in self.samples:
            return False
        distance, angle = pose_error(pose, self.goal)
        sample = {
            'sim_ns': stamp, 'pose': pose, 'position_error_m': distance,
            'yaw_error_deg': math.degrees(angle),
        }
        self.samples[stamp] = sample
        self.final = sample
        if self.reaches_goal(sample) and (
            self.goal_pose is None or stamp < self.goal_pose['sim_ns']
        ):
            self.goal_pose = sample
            return True
        return False

    @staticmethod
    def reaches_goal(sample):
        return sample['position_error_m'] <= 0.5 and sample['yaw_error_deg'] <= 30.0 + 1e-12

    def report(self, end, start=0):
        samples = [self.samples[t] for t in sorted(self.samples) if start <= t <= end]
        final = samples[-1] if samples else None
        best = min(samples, key=lambda p: p['position_error_m'], default=None)
        goal_pose = next((sample for sample in samples if self.reaches_goal(sample)), None)
        stamps = [start, *(sample['sim_ns'] for sample in samples), end]
        coverage = bool(samples) and all(
            after - before <= 2 * POSE_PERIOD_NS for before, after in zip(stamps, stamps[1:])
        )
        return {
            'goal_reached': True if goal_pose else (False if coverage else None),
            'goal_points': 15 if goal_pose else (0 if coverage else None),
            'pose_coverage': coverage,
            'goal_pose': goal_pose,
            'best_pose': best,
            'final_pose': final,
        }


def safety_points(goal_reached, contact_status):
    if goal_reached is False or contact_status == 'violation':
        return 0
    if goal_reached and contact_status == 'clear':
        return 8
    return None


def contact_sample(message, robot='go1'):
    """Return one timestamp and summed robot-side force magnitudes for unsafe pairs."""
    stamp = CONTACT_TIME.search(message)
    if stamp is None:
        raise ValueError('missing Gazebo contact timestamp')
    sec, ns = map(int, stamp.groups())
    if ns >= NS_PER_SECOND:
        raise ValueError('invalid Gazebo contact timestamp')
    forces = defaultdict(float)
    collisions = CONTACT.findall(message)
    if len(collisions) != message.count('contact {\n'):
        raise ValueError('incomplete Gazebo contact block')
    for contact in collisions:
        names = COLLISIONS.findall(contact)
        if len(names) != 2:
            raise ValueError('missing collision name')
        scoped = [name.split('::') for name in names]
        involved = [index for index, name in enumerate(scoped) if name[0] == robot]
        if len(involved) != 1:
            continue
        index = involved[0]
        if scoped[1 - index][0] in FLOOR and len(scoped[index]) >= 3 and scoped[index][-2] in FEET:
            continue
        points = BODY_FORCE[index].findall(contact)
        if not points or len(points) != contact.count('  wrench {\n'):
            raise ValueError('missing robot-side contact force')
        magnitude = sum(math.hypot(*map(float, point)) for point in points)
        if not math.isfinite(magnitude):
            raise ValueError('non-finite contact force')
        forces[tuple(sorted(names))] += magnitude
    return sec * NS_PER_SECOND + ns, forces


class ContactTracker:
    def __init__(self):
        self.started = None
        self.first = None
        self.latest = None
        self.streaks = {}
        self.violations = {}
        self.first_gap = None

    def observe(self, stamp, forces):
        if self.latest is not None and stamp <= self.latest:
            return
        if self.first is None:
            self.first = stamp
        contiguous = self.latest is not None and stamp - self.latest == STEP_NS
        if self.latest is not None and not contiguous and self.first_gap is None:
            self.first_gap = self.latest + STEP_NS
        self.latest = stamp
        if stamp < self.started:
            return
        ongoing = self.streaks if contiguous else {}
        self.streaks = {}
        for pair, force in forces.items():
            if force >= CONTACT_FORCE_N:
                # WorldUpdateEnd labels the end of each physics interval.
                start = ongoing.get(pair, max(self.started, stamp - STEP_NS))
                self.streaks[pair] = start
                qualified = start + CONTACT_DURATION_NS
                if stamp >= qualified and pair not in self.violations:
                    self.violations[pair] = {'started_ns': start, 'qualified_ns': qualified, 'force_n': force}

    def report(self, end):
        violations = [
            {'pair': pair, **details} for pair, details in sorted(self.violations.items())
            if details['qualified_ns'] <= end
        ]
        complete = (
            self.first is not None and self.first <= self.started and self.latest >= end
            and (self.first_gap is None or self.first_gap > end)
        )
        return {
            'status': 'violation' if violations else ('clear' if complete else 'unverified'),
            'complete': complete,
            'first_ns': self.first,
            'last_ns': self.latest,
            'first_missing_step_ns': self.first_gap,
            'violations': violations,
        }
