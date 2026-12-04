#!/usr/bin/env python3
"""Observe one action-driven run in the public Gazebo Classic course."""

import argparse
from collections import deque
import json
import math
import subprocess
import sys
import threading
import time


if __package__:
    from . import evaluation_metrics as metrics
else:
    import evaluation_metrics as metrics


COURSES = {
    '1.0': ('course_w10', (22.7, 0.0, 0.0), 19),
    '2.0': ('course_w20', (22.7, 0.35, 0.0), 21),
}
ACTION_STATUS = '/navigate_to_pose/_action/status'
DETECTIONS = '/aruco/detections'


def action_start_times(accepted_ns, observed_ns):
    # The action status and /clock arrive independently at the evaluator.
    return dict(sim_ns=accepted_ns if accepted_ns > 0 else observed_ns,
                accepted_sim_ns=accepted_ns, observed_sim_ns=observed_ns)


class GazeboContacts:
    def __init__(self, world):
        self.lock = threading.Lock()
        self.history = deque(maxlen=2000)
        self.tracker = metrics.ContactTracker()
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
            sample = metrics.contact_sample(message)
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
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_action_status_default, qos_profile_sensor_data
    from std_msgs.msg import Bool, String

    world, goal, marker_total = COURSES[args.width]
    if args.goal is not None:
        goal = tuple(args.goal)
    if args.contact_log:
        if __package__:
            from .contact_journal import ContactJournal
        else:
            from contact_journal import ContactJournal
        contacts = ContactJournal(args.contact_log, world)
    else:
        contacts = GazeboContacts(world)

    class Observer(Node):
        def __init__(self):
            super().__init__('t5_public_evaluator', parameter_overrides=[Parameter('use_sim_time', value=True)])
            self.create_subscription(Odometry, '/odom/ground_truth', self.truth, qos_profile_sensor_data)
            self.create_subscription(String, DETECTIONS, self.marker, 30)
            self.create_subscription(GoalStatusArray, ACTION_STATUS, self.status, qos_profile_action_status_default)
            self.standing = not args.require_standing
            if args.require_standing:
                readiness_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.create_subscription(Bool, '/go1_ready', self.standing_status, readiness_qos)
            self.ready = False
            self.ready_stamp = None
            self.start = None
            self.end = None
            self.last_truth = None
            self.pre_action_poses = deque(maxlen=200)
            self.poses = metrics.PoseTracker(goal)
            self.last_pose_log = 0
            self.ids = set()
            self.invalid = 0
            self.goal_id = None
            self.action_status = None
            self.terminal = None
            self.terminal_wall = None

        def standing_status(self, message):
            self.standing = message.data

        def truth(self, message):
            stamp = message.header.stamp.sec * metrics.NS_PER_SECOND + message.header.stamp.nanosec
            pose = message.pose.pose
            q = pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            xyz = (pose.position.x, pose.position.y, yaw)
            if stamp <= 0 or not all(map(math.isfinite, xyz)):
                return
            self.last_truth = stamp
            if self.start is None:
                self.pre_action_poses.append((stamp, xyz))
                return
            self.record_pose(stamp, xyz)

        def record_pose(self, stamp, xyz):
            cutoff = self.end if self.end is not None else self.terminal
            if stamp < self.start or (cutoff is not None and stamp > cutoff):
                return
            first_goal = self.poses.observe(self.start, stamp, xyz)
            if stamp - self.last_pose_log >= metrics.NS_PER_SECOND:
                self.last_pose_log = stamp
                emit('pose', **self.poses.final)
            if first_goal:
                emit('physical_goal', **self.poses.goal_pose)

        def marker(self, message):
            now = self.get_clock().now().nanoseconds
            if self.start is None or now < self.start or self.end is not None or self.terminal is not None:
                return
            try:
                ids = metrics.detection_ids(message.data)
            except ValueError:
                self.invalid += 1
                return
            self.ids.update(ids)
            if ids:
                emit('detections', sim_ns=now, ids=sorted(ids))

        def status(self, message):
            if not self.ready:
                return
            for status in message.status_list:
                goal_id = bytes(status.goal_info.goal_id.uuid)
                if self.goal_id is None:
                    stamp = status.goal_info.stamp
                    now = self.get_clock().now().nanoseconds
                    accepted_ns = stamp.sec * metrics.NS_PER_SECOND + stamp.nanosec
                    # A terminal status can be the first message we receive.
                    # Its acceptance stamp must place it after evaluator readiness.
                    if accepted_ns and accepted_ns < self.ready_stamp:
                        continue
                    if status.status not in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING) and (
                        not accepted_ns or status.status == GoalStatus.STATUS_UNKNOWN
                    ):
                        continue
                    self.goal_id = goal_id
                    times = action_start_times(accepted_ns, now)
                    self.start = times['sim_ns']
                    contacts.start(self.start)
                    emit('action_started', goal_id=goal_id.hex(), **times)
                    for pose_stamp, pose in sorted(self.pre_action_poses):
                        self.record_pose(pose_stamp, pose)
                    self.pre_action_poses.clear()
                if goal_id != self.goal_id or self.terminal is not None or (
                    self.action_status is not None and status.status <= self.action_status
                ):
                    continue
                self.action_status = status.status
                emit('action_status', status=self.action_status)
                if status.status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                    self.terminal = max(self.start, self.get_clock().now().nanoseconds)
                    self.terminal_wall = time.monotonic()
                    emit('action_terminal', status=self.action_status, observed_sim_ns=self.terminal)

        def result(self, reason, contact):
            if self.start is None:
                emit('summary', reason=reason, evaluated=False)
                return
            if contact is None:
                contact = contacts.report(self.end)
            goal_contacts = None
            pose_report = self.poses.report(self.end, self.start)
            if pose_report['goal_pose'] is not None:
                goal_stamp = pose_report['goal_pose']['sim_ns']
                goal_contacts = contact if goal_stamp == self.end else contacts.report(goal_stamp)
            emit(
                'summary', reason=reason, evaluated=True, start_ns=self.start, end_ns=self.end,
                action_status=self.action_status, action_terminal_observed_ns=self.terminal,
                **pose_report, markers=metrics.marker_report(self.ids, marker_total, self.invalid),
                contacts=contact, contacts_at_physical_goal=goal_contacts,
                safety_points=metrics.safety_points(pose_report['goal_reached'], contact['status']),
            )

    rclpy.init(args=[])
    node = Observer()
    reason = 'interrupted'
    contact_report = None
    try:
        emit('waiting', world=world, goal=goal, marker_total=marker_total)
        wait_deadline = time.monotonic() + args.wait_wall_seconds
        wall_deadline = None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = node.get_clock().now().nanoseconds
            if not node.ready and (
                now > 0 and node.last_truth is not None and node.standing
                and node.count_publishers(ACTION_STATUS) and node.count_publishers(DETECTIONS)
            ):
                contact_seen = contacts.received_sample()
                if contact_seen or not args.contact_log:
                    node.ready = True
                    node.ready_stamp = now
                    emit('ready', sim_ns=now, contact_stream_seen=contact_seen)
            if node.start is None:
                if time.monotonic() >= wait_deadline:
                    reason = 'wait_timeout'
                    break
                continue
            if wall_deadline is None:
                wall_deadline = time.monotonic() + args.max_wall_seconds
            sim_deadline = node.start + round(args.max_sim_seconds * metrics.NS_PER_SECOND)
            if (node.poses.goal_pose is not None and not args.until_action_end and
                node.poses.goal_pose['sim_ns'] <= sim_deadline):
                reason, node.end = 'physical_goal', node.poses.goal_pose['sim_ns']
            elif node.terminal is not None and node.terminal <= sim_deadline and (
                now - node.terminal >= 2 * metrics.POSE_PERIOD_NS or time.monotonic() - node.terminal_wall >= 2.0
            ):
                reason, node.end = 'action_finished', node.terminal
            elif now >= sim_deadline and (node.terminal is None or node.terminal > sim_deadline):
                reason, node.end = 'sim_timeout', sim_deadline
            elif time.monotonic() >= wall_deadline:
                reason, node.end = 'wall_timeout', now
            if node.end is not None:
                # Gazebo transport can be slightly behind the ROS observations.
                drain_deadline = time.monotonic() + 2.0
                while time.monotonic() < drain_deadline:
                    report = contacts.report(node.end)
                    stamp = report['last_ns']
                    if stamp is not None and stamp >= node.end:
                        if args.contact_log:
                            # The journal already includes its final step for this window.
                            contact_report = report
                        break
                    time.sleep(0.01)
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.start is not None and node.end is None:
            node.end = max(node.start, node.get_clock().now().nanoseconds)
        node.result(reason, contact_report)
        contacts.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if node.start is not None else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--width', choices=COURSES, required=True)
    parser.add_argument('--goal', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        help='override the finish for a short test; poses are in map, yaw in radians')
    parser.add_argument('--require-standing', action='store_true',
                        help='wait for the simulator to allow velocity commands')
    parser.add_argument('--contact-log', help='Simulator-local TSV from the Gazebo contact observer plugin')
    parser.add_argument('--until-action-end', action='store_true',
                        help='continue through action termination and report contact coverage for both windows')
    parser.add_argument('--wait-wall-seconds', default=180.0, type=positive_seconds)
    parser.add_argument('--max-sim-seconds', default=360.0, type=positive_seconds)
    parser.add_argument('--max-wall-seconds', default=5400.0, type=positive_seconds)
    args = parser.parse_args()
    if args.goal is not None and not all(map(math.isfinite, args.goal)):
        parser.error('--goal requires finite X, Y and YAW')
    return evaluate(args)


if __name__ == '__main__':
    sys.exit(main())
