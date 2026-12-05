#!/usr/bin/env python3
"""Insert optional wall-view stops before one operator navigation goal."""

import csv
import math
from pathlib import Path
from threading import Lock
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node


PUBLIC_ACTION = '/navigate_to_pose'
LEG_ACTION = '/go1_navigation/navigate_leg'
ACTION_RESPONSE_TIMEOUT_S = 5.0
VIEW_DURATION_S = 2.0


def load_route(path):
    with Path(path).open(newline='', encoding='utf-8-sig') as source:
        rows = csv.DictReader(source)
        if rows.fieldnames != ['x', 'y', 'yaw']:
            raise ValueError('Survey route CSV header must be x,y,yaw')
        route = []
        for row in rows:
            try:
                coordinates = tuple(float(row[key]) for key in rows.fieldnames)
                valid = None not in row and all(map(math.isfinite, coordinates))
            except (TypeError, ValueError):
                valid = False
            if not valid:
                raise ValueError(f'Invalid survey waypoint on line {rows.line_num}')
            route.append(coordinates)
    if not route:
        raise ValueError('Survey route must contain at least one waypoint')
    return route


class Survey(Node):
    def __init__(self):
        super().__init__('go1_wall_survey')
        self.route = load_route(self.declare_parameter('route_file', '').value)
        self.leg_timeout = self.declare_parameter('leg_timeout', 35.0).value
        if not math.isfinite(self.leg_timeout) or self.leg_timeout <= 0:
            raise ValueError('leg_timeout must be positive and finite')
        self._route_lock = Lock()
        self._locked = False
        self._callbacks = ReentrantCallbackGroup()
        self._leg = ActionClient(self, NavigateToPose, LEG_ACTION, callback_group=self._callbacks)
        self._operator = ActionClient(self, NavigateToPose, PUBLIC_ACTION, callback_group=self._callbacks)
        self._server = ActionServer(
            self, NavigateToPose, PUBLIC_ACTION, self.execute,
            goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self._callbacks,
        )
        self.create_subscription(PoseStamped, '/goal_pose', self.forward_goal_topic, 1)

    def forward_goal_topic(self, pose):
        self._operator.send_goal_async(NavigateToPose.Goal(pose=pose))

    def accept(self, request):
        point, q = request.pose.pose.position, request.pose.pose.orientation
        if request.pose.header.frame_id != 'map' or not all(map(math.isfinite, (
            point.x, point.y, point.z, q.x, q.y, q.z, q.w,
        ))) or math.hypot(q.x, q.y, q.z, q.w) < 1e-6:
            return GoalResponse.REJECT
        if not self._route_lock.acquire(blocking=False):
            return GoalResponse.REJECT
        if self._locked or not self._leg.server_is_ready():
            self._route_lock.release()
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def waypoint(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return NavigateToPose.Goal(pose=pose)

    def wait(self, future, deadline, *, stop=lambda: False):
        while self.context.ok() and not future.done() and not stop() and time.monotonic() < deadline:
            time.sleep(0.02)
        return future.done()

    def follow(self, outer, goal, timeout):
        request = self._leg.send_goal_async(goal, feedback_callback=lambda msg: outer.publish_feedback(msg.feedback))
        if not self.wait(request, time.monotonic() + ACTION_RESPONSE_TIMEOUT_S):
            # A delayed goal response may still represent an active goal. Cancel it
            # on arrival and prevent any additional route from starting this session.
            request.add_done_callback(self.cancel_late_goal)
            self._locked = True
            raise RuntimeError('Nav2 did not acknowledge the leg')
        leg = request.result()
        if not leg.accepted:
            return None
        result = leg.get_result_async()
        if self.wait(result, time.monotonic() + timeout, stop=lambda: outer.is_cancel_requested):
            return result.result()
        leg.cancel_goal_async()
        if not self.wait(result, time.monotonic() + ACTION_RESPONSE_TIMEOUT_S):
            self._locked = True
            raise RuntimeError('Nav2 did not confirm termination of the canceled leg')
        return None

    @staticmethod
    def cancel_late_goal(request):
        if not request.cancelled() and request.exception() is None:
            leg = request.result()
            if leg.accepted:
                leg.cancel_goal_async()

    def execute(self, outer):
        response = NavigateToPose.Result()
        try:
            for index, position in enumerate(self.route, start=1):
                if outer.is_cancel_requested or not self.context.ok():
                    break
                self.get_logger().info(f'Visiting wall-view pose {index}/{len(self.route)}')
                result = self.follow(outer, self.waypoint(*position), self.leg_timeout)
                if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
                    self.get_logger().warning(f'Wall-view pose {index} skipped')
                    continue
                self.get_logger().info(f'Wall-view pose {index} reached, observing for {VIEW_DURATION_S:g} s')
                end = time.monotonic() + VIEW_DURATION_S
                while self.context.ok() and not outer.is_cancel_requested and time.monotonic() < end:
                    time.sleep(0.02)
            if not outer.is_cancel_requested and self.context.ok():
                self.get_logger().info('Sending the final operator goal')
                result = self.follow(outer, outer.request, math.inf)
                if result is not None:
                    response = result.result
                    if result.status == GoalStatus.STATUS_SUCCEEDED and not outer.is_cancel_requested:
                        outer.succeed()
                        return response
            if outer.is_cancel_requested:
                outer.canceled()
            elif self.context.ok():
                outer.abort()
        except RuntimeError as error:
            if self.context.ok():
                self.get_logger().error(str(error))
                outer.abort()
        finally:
            self._route_lock.release()
        return response


def main():
    rclpy.init()
    node = None
    executor = MultiThreadedExecutor(num_threads=3)
    try:
        node = Survey()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
        executor.shutdown()
        if node is not None:
            node.destroy_node()


if __name__ == '__main__':
    main()
