#!/usr/bin/env python3
"""Forward /guard/navi goals to Nav2 and report navigation status."""

import json
import math
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Empty
from std_msgs.msg import String


class GuardNaviReceiver(Node):
    def __init__(self):
        super().__init__('guard_navi_receiver')
        self.declare_parameter('navigation_timeout', 300.0)
        self.declare_parameter('feedback_period', 1.0)
        self.navigation_timeout = float(
            self.get_parameter('navigation_timeout').value)
        self.feedback_period = float(self.get_parameter('feedback_period').value)

        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.status_publisher = self.create_publisher(
            String, '/guard/navi_status', 10)
        self.create_subscription(PoseStamped, '/guard/navi', self.receive_goal, 10)
        self.create_subscription(Empty, '/guard/navi_cancel', self.cancel_goal, 10)
        self.create_timer(0.5, self.check_timeout)

        self.goal_handle = None
        self.goal_id = None
        self.goal_started_at = None
        self.sending_goal = False
        self.cancel_after_accept = False
        self.pending_goal = None
        self.replaced_goal_ids = set()
        self.timed_out_goal_ids = set()
        self.last_feedback_at = 0.0
        self.publish_status('idle', '等待语音导航目标', goal_id=None)
        self.get_logger().info(
            'Real navigation enabled: /guard/navi -> /navigate_to_pose; '
            'status topic: /guard/navi_status')

    def publish_status(self, status, message, goal_id=None, **extra):
        payload = {
            'status': status,
            'message': message,
            'goal_id': goal_id if goal_id is not None else self.goal_id,
        }
        payload.update(extra)
        output = String()
        output.data = json.dumps(
            payload, ensure_ascii=False, separators=(',', ':'))
        self.status_publisher.publish(output)
        self.get_logger().info(output.data)

    @staticmethod
    def valid_pose(message):
        pose = message.pose
        values = (
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
        )
        return all(math.isfinite(float(value)) for value in values)

    def receive_goal(self, message):
        if message.header.frame_id.lstrip('/') != 'map':
            self.publish_status('invalid', '目标坐标系必须是map', goal_id=None)
            return
        if not self.valid_pose(message):
            self.publish_status('invalid', '目标点包含非有限数值', goal_id=None)
            return

        orientation = message.pose.orientation
        norm = math.sqrt(
            orientation.x ** 2 + orientation.y ** 2 +
            orientation.z ** 2 + orientation.w ** 2)
        if norm < 1.0e-6:
            self.publish_status('invalid', '目标朝向四元数无效', goal_id=None)
            return

        normalized = PoseStamped()
        normalized.header.frame_id = 'map'
        normalized.header.stamp = self.get_clock().now().to_msg()
        normalized.pose.position = message.pose.position
        normalized.pose.orientation.x = orientation.x / norm
        normalized.pose.orientation.y = orientation.y / norm
        normalized.pose.orientation.z = orientation.z / norm
        normalized.pose.orientation.w = orientation.w / norm

        if self.sending_goal or self.goal_handle is not None:
            self.pending_goal = normalized
            if self.goal_id:
                self.replaced_goal_ids.add(self.goal_id)
            self.publish_status('replacing', '正在取消旧目标并切换到新目标')
            if self.goal_handle is not None:
                self.request_cancel()
            else:
                self.cancel_after_accept = True
            return

        self.submit_goal(normalized)

    def cancel_goal(self, _message):
        """Cancel the active goal and discard any queued replacement goal."""
        self.pending_goal = None
        if self.sending_goal:
            self.cancel_after_accept = True
            self.publish_status('canceling', '正在等待Nav2接受并取消导航')
            return
        if self.goal_handle is not None:
            self.request_cancel()
            return
        self.publish_status(
            'no_active_goal', '当前没有正在执行的导航目标', goal_id=None)

    def submit_goal(self, pose):
        if not self.client.server_is_ready():
            self.publish_status(
                'nav_unavailable', 'Nav2 /navigate_to_pose 尚未就绪', goal_id=None)
            return

        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self.goal_id = uuid.uuid4().hex
        self.sending_goal = True
        self.goal_started_at = time.monotonic()
        self.cancel_after_accept = False
        active_id = self.goal_id
        self.publish_status('submitting', '正在提交Nav2目标', active_id)
        future = self.client.send_goal_async(
            goal, feedback_callback=lambda feedback, gid=active_id:
            self.navigation_feedback(gid, feedback))
        future.add_done_callback(
            lambda result, gid=active_id: self.goal_response(gid, result))

    def goal_response(self, goal_id, future):
        if goal_id != self.goal_id:
            return
        self.sending_goal = False
        try:
            handle = future.result()
        except Exception as error:
            self.publish_status('rejected', f'提交目标异常: {error}', goal_id)
            self.finish_goal(goal_id)
            return
        if not handle.accepted:
            self.publish_status('rejected', 'Nav2拒绝目标', goal_id)
            self.finish_goal(goal_id)
            return

        self.goal_handle = handle
        self.publish_status('accepted', 'Nav2已接受目标', goal_id)
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda result, gid=goal_id: self.navigation_result(gid, result))
        if self.cancel_after_accept or self.pending_goal is not None:
            self.request_cancel()

    def navigation_feedback(self, goal_id, feedback_message):
        if goal_id != self.goal_id:
            return
        now = time.monotonic()
        if now - self.last_feedback_at < self.feedback_period:
            return
        self.last_feedback_at = now
        feedback = feedback_message.feedback
        duration = feedback.navigation_time
        self.publish_status(
            'executing', '正在导航', goal_id,
            distance_remaining=float(feedback.distance_remaining),
            navigation_time=float(duration.sec) + float(duration.nanosec) / 1.0e9)

    def navigation_result(self, goal_id, future):
        if goal_id != self.goal_id:
            return
        try:
            status_code = future.result().status
        except Exception as error:
            self.publish_status('aborted', f'读取导航结果异常: {error}', goal_id)
        else:
            if goal_id in self.timed_out_goal_ids:
                pass  # Timeout was already reported before cancellation.
            elif goal_id in self.replaced_goal_ids:
                self.publish_status('replaced', '旧导航目标已取消', goal_id)
            else:
                statuses = {
                    GoalStatus.STATUS_SUCCEEDED: ('succeeded', '已到达目的地'),
                    GoalStatus.STATUS_CANCELED: ('canceled', '导航已取消'),
                    GoalStatus.STATUS_ABORTED: ('aborted', 'Nav2导航失败'),
                }
                status, message = statuses.get(
                    status_code, ('aborted', f'未知Nav2结果状态: {status_code}'))
                self.publish_status(status, message, goal_id)
        self.finish_goal(goal_id)

    def request_cancel(self):
        if self.goal_handle is None:
            return
        self.publish_status('canceling', '正在取消导航')
        future = self.goal_handle.cancel_goal_async()
        future.add_done_callback(self.cancel_response)

    def cancel_response(self, future):
        try:
            response = future.result()
            accepted = bool(response.goals_canceling)
        except Exception as error:
            self.publish_status('cancel_failed', f'取消导航异常: {error}')
            return
        if not accepted:
            self.publish_status('cancel_failed', 'Nav2未接受取消请求')

    def check_timeout(self):
        if (self.goal_id is None or self.goal_started_at is None or
                self.navigation_timeout <= 0.0):
            return
        if time.monotonic() - self.goal_started_at < self.navigation_timeout:
            return
        if self.goal_id in self.timed_out_goal_ids:
            return
        self.timed_out_goal_ids.add(self.goal_id)
        self.publish_status('timeout', '导航超时，正在取消目标')
        if self.goal_handle is not None:
            self.request_cancel()
        else:
            self.cancel_after_accept = True

    def finish_goal(self, goal_id):
        self.replaced_goal_ids.discard(goal_id)
        self.timed_out_goal_ids.discard(goal_id)
        self.goal_handle = None
        self.goal_id = None
        self.goal_started_at = None
        self.sending_goal = False
        self.cancel_after_accept = False
        pending = self.pending_goal
        self.pending_goal = None
        if pending is not None:
            self.submit_goal(pending)


def main(args=None):
    rclpy.init(args=args)
    node = GuardNaviReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.goal_handle is not None:
            node.goal_handle.cancel_goal_async()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
