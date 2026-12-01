#!/usr/bin/env python3
"""Observe one action-driven run in the public Gazebo Classic course."""

import argparse
from collections import defaultdict, deque
import json
import math
import re
import subprocess
import sys
import threading
import time


COURSES = {
    '1.0': ('course_w10', (22.7, 0.0, 0.0), 19),
    '2.0': ('course_w20', (22.7, 0.35, 0.0), 21),
}
NS_PER_SECOND = 1_000_000_000
STEP_NS = 1_000_000
CONTACT_FORCE_N = 5.0
CONTACT_DURATION_NS = 20_000_000
POSE_PERIOD_NS = 50_000_000
FEET = {'FL_foot', 'FR_foot', 'RL_foot', 'RR_foot'}
FLOOR = {'floor', 'ground_plane'}
ACTION_STATUS = '/navigate_to_pose/_action/status'
DETECTIONS = '/aruco/detections'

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


def action_start_times(accepted_ns, observed_ns):
    # The action status and /clock arrive independently at the evaluator.
    return dict(sim_ns=accepted_ns if accepted_ns > 0 else observed_ns,
                accepted_sim_ns=accepted_ns, observed_sim_ns=observed_ns)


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
        self.streaks = {
            pair: ongoing.get(pair, stamp) for pair, force in forces.items() if force >= CONTACT_FORCE_N
        }
        for pair, start in self.streaks.items():
            if stamp - start + STEP_NS >= CONTACT_DURATION_NS and pair not in self.violations:
                self.violations[pair] = {'started_ns': start, 'qualified_ns': stamp, 'force_n': forces[pair]}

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


class GazeboContacts:
    def __init__(self, world):
        self.lock = threading.Lock()
        self.history = deque(maxlen=2000)
        self.tracker = ContactTracker()
        self.parse_errors = 0
        self.process = None
        self.thread = None
        try:
            self.process = subprocess.Popen(
                ['stdbuf', '-oL', 'gz', 'topic', '-e', f'/gazebo/{world}/physics/contacts'],
                stdout=subprocess.PIPE, text=True,
            )
        except OSError as error:
            print(f'Contact capture unavailable: {error}', flush=True, file=sys.stderr)
        else:
            self.thread = threading.Thread(target=self.read, daemon=True)
            self.thread.start()

    def read(self):
        lines = []
        with self.process.stdout:
            for line in self.process.stdout:
                if line.strip():
                    lines.append(line)
                elif lines:
                    self.record(''.join(lines))
                    lines.clear()

    def record(self, message):
        try:
            sample = contact_sample(message)
        except ValueError:
            with self.lock:
                self.parse_errors += 1
            return
        with self.lock:
            if self.tracker.started is None:
                self.history.append(sample)
            else:
                self.tracker.observe(*sample)

    def start(self, stamp):
        with self.lock:
            self.tracker.started = stamp
            # Keep the last pre-start timestamp to verify the start boundary.
            while len(self.history) > 1 and self.history[1][0] < stamp:
                self.history.popleft()
            for sample in self.history:
                self.tracker.observe(*sample)
            self.history.clear()

    def received_sample(self):
        with self.lock:
            return bool(self.history)

    def report(self, end):
        with self.lock:
            report = self.tracker.report(end)
            # Transport timestamps alone cannot verify complete robot force feedback.
            report.update(status='violation' if report['violations'] else 'unverified',
                          complete=False, parse_errors=self.parse_errors)
            return report

    def close(self):
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.terminate()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.thread.join(timeout=2)


def emit(event, **details):
    print(json.dumps({'event': event, **details}, allow_nan=False), flush=True)


def positive_seconds(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0.0:
        raise argparse.ArgumentTypeError('expected a finite positive timeout in seconds')
    return value


def evaluate(args):
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
    from std_msgs.msg import String

    world, goal, marker_total = COURSES[args.width]
    if args.contact_log:
        if __package__:
            from .contact_journal import ContactJournal
        else:
            from contact_journal import ContactJournal
        contacts = ContactJournal(args.contact_log, world, ContactTracker, STEP_NS)
    else:
        contacts = GazeboContacts(world)

    class Observer(Node):
        def __init__(self):
            super().__init__('t5_public_evaluator', parameter_overrides=[Parameter('use_sim_time', value=True)])
            self.create_subscription(Odometry, '/odom/ground_truth', self.truth, qos_profile_sensor_data)
            self.create_subscription(String, DETECTIONS, self.marker, 30)
            self.create_subscription(GoalStatusArray, ACTION_STATUS, self.status, qos_profile_action_status_default)
            self.ready = False
            self.start = None
            self.end = None
            self.last_truth = None
            self.best = None
            self.final = None
            self.goal_pose = None
            self.pose_gap = False
            self.last_pose_log = 0
            self.ids = set()
            self.wrong_ids = set()
            self.invalid = 0
            self.goal_id = None
            self.action_status = None
            self.terminal = None
            self.terminal_wall = None

        def truth(self, message):
            stamp = message.header.stamp.sec * NS_PER_SECOND + message.header.stamp.nanosec
            pose = message.pose.pose
            q = pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            xyz = (pose.position.x, pose.position.y, yaw)
            if stamp <= 0 or not all(map(math.isfinite, xyz)):
                return
            self.last_truth = stamp
            cutoff = self.end if self.end is not None else self.terminal
            if self.start is None or stamp < self.start or (cutoff is not None and stamp > cutoff):
                return
            previous = self.start if self.final is None else self.final['sim_ns']
            if stamp - previous > 2 * POSE_PERIOD_NS:
                self.pose_gap = True
            distance, angle = pose_error(xyz, goal)
            self.final = {'sim_ns': stamp, 'pose': xyz, 'position_error_m': distance,
                          'yaw_error_deg': math.degrees(angle)}
            if self.best is None or distance < self.best['position_error_m']:
                self.best = self.final
            if stamp - self.last_pose_log >= NS_PER_SECOND:
                self.last_pose_log = stamp
                emit('pose', **self.final)
            if distance <= 0.5 and angle <= math.pi / 6 and self.goal_pose is None:
                self.goal_pose = self.final
                emit('physical_goal', **self.goal_pose)

        def marker(self, message):
            now = self.get_clock().now().nanoseconds
            if self.start is None or now < self.start or self.end is not None or self.terminal is not None:
                return
            try:
                ids = detection_ids(message.data)
            except ValueError:
                self.invalid += 1
                return
            self.ids.update(i for i in ids if i < marker_total)
            self.wrong_ids.update(i for i in ids if i >= marker_total)
            if ids:
                emit('detections', sim_ns=now, ids=sorted(ids))

        def status(self, message):
            if not self.ready:
                return
            for status in message.status_list:
                goal_id = bytes(status.goal_info.goal_id.uuid)
                if self.goal_id is None and status.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
                    self.goal_id = goal_id
                    stamp = status.goal_info.stamp
                    now = self.get_clock().now().nanoseconds
                    accepted_ns = stamp.sec * NS_PER_SECOND + stamp.nanosec
                    times = action_start_times(accepted_ns, now)
                    self.start = times['sim_ns']
                    contacts.start(self.start)
                    emit('action_started', goal_id=goal_id.hex(), **times)
                if goal_id != self.goal_id or status.status == self.action_status:
                    continue
                self.action_status = status.status
                emit('action_status', status=self.action_status)
                if status.status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                    self.terminal = self.get_clock().now().nanoseconds
                    self.terminal_wall = time.monotonic()
                    emit('action_terminal', status=self.action_status, observed_sim_ns=self.terminal)

        def result(self, reason):
            if self.start is None:
                emit('summary', reason=reason, evaluated=False)
                return
            contact = contacts.report(self.end)
            goal_contacts = None
            if self.goal_pose is not None:
                goal_stamp = self.goal_pose['sim_ns']
                goal_contacts = contact if goal_stamp == self.end else contacts.report(goal_stamp)
            pose_coverage = (
                self.final is not None and not self.pose_gap and self.end - self.final['sim_ns'] <= 2 * POSE_PERIOD_NS
            )
            goal_reached = True if self.goal_pose is not None else (False if pose_coverage else None)
            goal_points = 15 if goal_reached else (0 if goal_reached is False else None)
            safety_points = (
                0 if goal_reached is False or contact['status'] == 'violation'
                else (8 if goal_reached and contact['status'] == 'clear' else None)
            )
            emit(
                'summary', reason=reason, evaluated=True, start_ns=self.start, end_ns=self.end,
                action_status=self.action_status, action_terminal_observed_ns=self.terminal,
                goal_reached=goal_reached, goal_points=goal_points,
                pose_coverage=pose_coverage,
                goal_pose=self.goal_pose, best_pose=self.best, final_pose=self.final,
                markers={
                    'scene_total': marker_total, 'scene_ids_reported': sorted(self.ids),
                    'coverage': len(self.ids) / marker_total,
                    'points_before_visibility_check': marker_points(len(self.ids), marker_total),
                    'ids_not_in_scene': sorted(self.wrong_ids), 'malformed_messages': self.invalid,
                },
                contacts=contact, contacts_at_physical_goal=goal_contacts, safety_points=safety_points,
            )

    rclpy.init(args=[])
    node = Observer()
    reason = 'interrupted'
    try:
        emit('waiting', world=world, goal=goal, marker_total=marker_total)
        wait_deadline = time.monotonic() + args.wait_wall_seconds
        wall_deadline = None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = node.get_clock().now().nanoseconds
            if not node.ready and (
                now > 0 and node.last_truth is not None
                and node.count_publishers(ACTION_STATUS) and node.count_publishers(DETECTIONS)
                and (not args.contact_log or contacts.received_sample())
            ):
                node.ready = True
                emit('ready', sim_ns=now, contact_stream_seen=contacts.received_sample())
            if node.start is None:
                if time.monotonic() >= wait_deadline:
                    reason = 'wait_timeout'
                    break
                continue
            if wall_deadline is None:
                wall_deadline = time.monotonic() + args.max_wall_seconds
            if node.goal_pose is not None and not args.until_action_end:
                reason, node.end = 'physical_goal', node.goal_pose['sim_ns']
            elif node.terminal is not None and (
                now - node.terminal >= 2 * POSE_PERIOD_NS or time.monotonic() - node.terminal_wall >= 2.0
            ):
                reason, node.end = 'action_finished', node.terminal
            elif now - node.start >= args.max_sim_seconds * NS_PER_SECOND:
                reason, node.end = 'sim_timeout', now
            elif time.monotonic() >= wall_deadline:
                reason, node.end = 'wall_timeout', now
            if node.end is not None:
                # Gazebo transport can be slightly behind the ROS observations.
                drain_deadline = time.monotonic() + 2.0
                while time.monotonic() < drain_deadline:
                    stamp = contacts.report(node.end)['last_ns']
                    if stamp is not None and stamp >= node.end:
                        break
                    time.sleep(0.01)
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.start is not None and node.end is None:
            node.end = max(node.start, node.get_clock().now().nanoseconds)
        node.result(reason)
        contacts.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if node.start is not None else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--width', choices=COURSES, required=True)
    parser.add_argument('--contact-log', help='Simulator-local TSV from the Gazebo contact observer plugin')
    parser.add_argument('--until-action-end', action='store_true',
                        help='continue through action termination and report contact coverage for both windows')
    parser.add_argument('--wait-wall-seconds', default=180.0, type=positive_seconds)
    parser.add_argument('--max-sim-seconds', default=360.0, type=positive_seconds)
    parser.add_argument('--max-wall-seconds', default=5400.0, type=positive_seconds)
    return evaluate(parser.parse_args())


if __name__ == '__main__':
    sys.exit(main())
