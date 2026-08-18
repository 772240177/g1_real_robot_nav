#!/usr/bin/env python3
"""Forward localhost UDP App requests to the Nav2 NavigateToPose action."""

import json
import math
import socket

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class AppNavGateway(Node):
    def __init__(self):
        super().__init__('app_nav_gateway')
        self.declare_parameter('command_udp_port', 39002)
        self.declare_parameter('status_udp_port', 39003)
        self.declare_parameter('feedback_period', 0.50)

        command_port = int(self.get_parameter('command_udp_port').value)
        self.status_port = int(self.get_parameter('status_udp_port').value)
        self.feedback_period = float(
            self.get_parameter('feedback_period').value)

        self.command_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.command_socket.bind(('127.0.0.1', command_port))
        self.command_socket.setblocking(False)
        self.status_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.goal_handle = None
        self.goal_id = None
        self.sending_goal = False
        self.cancel_after_accept = False
        self.last_feedback_time = 0.0
        self.create_timer(0.02, self.receive_commands)
        self.get_logger().warning(
            f'App Nav2 gateway ready on localhost UDP {command_port}; '
            f'status port={self.status_port}')

    def send_status(self, status, message='', goal_id=None, **extra):
        payload = {
            'status': status,
            'message': message,
            'goal_id': goal_id if goal_id is not None else self.goal_id,
        }
        payload.update(extra)
        encoded = json.dumps(
            payload, ensure_ascii=False, separators=(',', ':')).encode('utf-8')
        self.status_socket.sendto(encoded, ('127.0.0.1', self.status_port))

    def receive_commands(self):
        while True:
            try:
                packet, _ = self.command_socket.recvfrom(8192)
            except BlockingIOError:
                return
            try:
                command = json.loads(packet.decode('utf-8'))
                if not isinstance(command, dict):
                    raise ValueError('command must be an object')
                operation = command.get('op')
                if operation == 'goal':
                    self.receive_goal(command)
                elif operation == 'cancel':
                    self.cancel_navigation()
                else:
                    raise ValueError('unknown operation')
            except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
                self.get_logger().error(f'Rejected App navigation command: {error}')
                self.send_status('invalid', str(error), goal_id=None)

    @staticmethod
    def valid_number(value):
        return isinstance(value, (int, float)) and math.isfinite(value)

    def receive_goal(self, command):
        incoming_id = str(command.get('goal_id', ''))
        values = [command.get(key) for key in ('x', 'y', 'qx', 'qy', 'qz', 'qw')]
        if not incoming_id or not all(self.valid_number(value) for value in values):
            self.send_status('invalid', '目标点字段无效', goal_id=incoming_id or None)
            return
        if self.goal_handle is not None or self.sending_goal:
            self.send_status(
                'rejected', '已有导航目标；请先取消后再提交新目标',
                goal_id=incoming_id)
            return
        if not self.client.server_is_ready():
            self.send_status(
                'nav_unavailable', 'Nav2 /navigate_to_pose 尚未就绪',
                goal_id=incoming_id)
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(command['x'])
        goal.pose.pose.position.y = float(command['y'])
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.x = float(command['qx'])
        goal.pose.pose.orientation.y = float(command['qy'])
        goal.pose.pose.orientation.z = float(command['qz'])
        goal.pose.pose.orientation.w = float(command['qw'])

        self.sending_goal = True
        self.goal_id = incoming_id
        self.cancel_after_accept = False
        self.send_status('submitting', '正在提交Nav2目标')
        future = self.client.send_goal_async(
            goal, feedback_callback=self.navigation_feedback)
        future.add_done_callback(self.goal_response)

    def goal_response(self, future):
        self.sending_goal = False
        try:
            handle = future.result()
        except Exception as error:  # rclpy action transport failure
            self.send_status('rejected', f'提交目标异常: {error}')
            self.goal_id = None
            return
        if not handle.accepted:
            self.send_status('rejected', 'Nav2拒绝目标')
            self.goal_id = None
            return

        self.goal_handle = handle
        self.send_status('accepted', 'Nav2已接受目标')
        result_future = handle.get_result_async()
        result_future.add_done_callback(self.navigation_result)
        if self.cancel_after_accept:
            self.request_cancel()

    def navigation_feedback(self, feedback_message):
        now = self.get_clock().now().nanoseconds / 1.0e9
        if now - self.last_feedback_time < self.feedback_period:
            return
        self.last_feedback_time = now
        feedback = feedback_message.feedback
        pose = feedback.current_pose.pose
        duration = feedback.navigation_time
        self.send_status(
            'executing', '正在导航',
            distance_remaining=float(feedback.distance_remaining),
            navigation_time=float(duration.sec) + float(duration.nanosec) / 1.0e9,
            current_pose={
                'x': float(pose.position.x),
                'y': float(pose.position.y),
                'qz': float(pose.orientation.z),
                'qw': float(pose.orientation.w),
            })

    def navigation_result(self, future):
        active_id = self.goal_id
        try:
            status_code = future.result().status
        except Exception as error:
            self.send_status('aborted', f'读取导航结果异常: {error}', active_id)
        else:
            statuses = {
                GoalStatus.STATUS_SUCCEEDED: ('succeeded', '已到达目标'),
                GoalStatus.STATUS_CANCELED: ('canceled', '导航已取消'),
                GoalStatus.STATUS_ABORTED: ('aborted', 'Nav2导航失败'),
            }
            status, message = statuses.get(
                status_code, ('aborted', f'未知Nav2结果状态: {status_code}'))
            self.send_status(status, message, active_id)
        self.goal_handle = None
        self.goal_id = None
        self.cancel_after_accept = False

    def request_cancel(self):
        if self.goal_handle is None:
            return
        self.send_status('canceling', '正在取消导航')
        future = self.goal_handle.cancel_goal_async()
        future.add_done_callback(self.cancel_response)

    def cancel_response(self, future):
        try:
            response = future.result()
            accepted = bool(response.goals_canceling)
        except Exception as error:
            self.send_status('cancel_failed', f'取消导航异常: {error}')
            return
        if not accepted:
            self.send_status('cancel_failed', 'Nav2未接受取消请求')

    def cancel_navigation(self):
        if self.sending_goal:
            self.cancel_after_accept = True
            self.send_status('canceling', '等待目标被接受后取消')
        elif self.goal_handle is not None:
            self.request_cancel()
        else:
            self.send_status('idle', '当前没有活动导航目标', goal_id=None)

    def destroy_node(self):
        self.command_socket.close()
        self.status_socket.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AppNavGateway()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
