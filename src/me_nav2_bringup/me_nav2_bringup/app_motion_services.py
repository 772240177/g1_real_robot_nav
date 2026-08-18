#!/usr/bin/env python3
"""Expose App motion, Pad and navigation interfaces in the Web ROS domain."""

import json
import os
from pathlib import Path
import math
import signal
import socket
import struct
import subprocess
import threading
import uuid

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger


class AppMotionServices(Node):
    def __init__(self):
        super().__init__('app_motion_services')
        default_workspace = str(Path.home() / 'Lidar_nav2_ws')
        self.declare_parameter('workspace', default_workspace)
        self.declare_parameter('arm_timeout', 90.0)
        self.declare_parameter('emergency_stop_timeout', 15.0)
        self.declare_parameter('pad_udp_port', 39001)
        self.declare_parameter('nav_command_udp_port', 39002)
        self.declare_parameter('nav_status_udp_port', 39003)
        self.declare_parameter('pad_max_linear', 0.30)
        self.declare_parameter('pad_max_angular', 0.20)

        self.workspace = Path(
            self.get_parameter('workspace').get_parameter_value().string_value
        ).expanduser().resolve()
        self.arm_script = self.workspace / 'scripts' / 'arm_motion.sh'
        # The reversible App emergency stop disables motion authorization but
        # keeps the bridge process alive.  The separate emergency_stop.sh still
        # exists for a deliberate, non-recoverable bridge shutdown.
        self.stop_script = self.workspace / 'scripts' / 'disarm_motion.sh'
        self.arm_timeout = self.get_parameter('arm_timeout').value
        self.stop_timeout = self.get_parameter('emergency_stop_timeout').value
        self.pad_udp_port = int(self.get_parameter('pad_udp_port').value)
        self.nav_command_udp_port = int(
            self.get_parameter('nav_command_udp_port').value)
        nav_status_udp_port = int(
            self.get_parameter('nav_status_udp_port').value)
        self.pad_max_linear = float(self.get_parameter('pad_max_linear').value)
        self.pad_max_angular = float(self.get_parameter('pad_max_angular').value)
        self._pad_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._nav_command_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._nav_status_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._nav_status_socket.setsockopt(
            socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._nav_status_socket.bind(('127.0.0.1', nav_status_udp_port))
        self._nav_status_socket.setblocking(False)

        for script in (self.arm_script, self.stop_script):
            if not script.is_file() or not os.access(script, os.X_OK):
                raise RuntimeError(f'Safety script is missing or not executable: {script}')

        self._state_lock = threading.Lock()
        self._stop_lock = threading.Lock()
        self._status_query_lock = threading.Lock()
        self._arm_process = None
        self._arm_running = False
        self._stop_requested = threading.Event()
        self._last_stop_status = None
        callbacks = ReentrantCallbackGroup()
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.stop_status_publisher = self.create_publisher(
            Bool, '/e_stop_status', status_qos)
        self.navigation_status_publisher = self.create_publisher(
            String, '/app/navigation_status', status_qos)
        self.create_service(
            SetBool, '/emergency_stop', self.set_emergency_stop,
            callback_group=callbacks)
        self.create_service(
            Trigger, '/app/cancel_navigation', self.cancel_navigation,
            callback_group=callbacks)
        self.create_subscription(
            Twist, '/app/cmd_vel', self.pad_cmd_vel, 10,
            callback_group=callbacks)
        self.create_subscription(
            PoseStamped, '/app/goal_pose', self.navigation_goal, 10,
            callback_group=callbacks)
        self.create_timer(
            2.0, self.refresh_stop_status, callback_group=callbacks)
        self.create_timer(
            0.05, self.receive_navigation_status, callback_group=callbacks)
        self.publish_navigation_status({
            'status': 'idle', 'message': '等待导航目标', 'goal_id': None})
        self.refresh_stop_status()
        self.get_logger().warning(
            '/emergency_stop SetBool is available: true disables shared ROS '
            'motion; false runs mode-aware checks in scripts/arm_motion.sh.')

    def publish_stop_status(self, stopped):
        stopped = bool(stopped)
        if self._last_stop_status == stopped:
            return
        status = Bool()
        status.data = stopped
        self.stop_status_publisher.publish(status)
        self.get_logger().info(
            f'/e_stop_status={str(status.data).lower()}')
        self._last_stop_status = status.data

    def refresh_stop_status(self):
        """Read bridge authorization without turning transient DDS errors into stops."""
        # arm_motion.sh already verifies and updates the same parameter. Avoid
        # launching a competing DDS query while its safety checks are running.
        if self._arm_running:
            return
        if not self._status_query_lock.acquire(blocking=False):
            return
        environment = os.environ.copy()
        environment.pop('CYCLONEDDS_URI', None)
        environment.update({
            'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
            'ROS_DOMAIN_ID': '0',
        })
        try:
            result = subprocess.run(
                [
                    'ros2', 'param', 'get', '--no-daemon', '--spin-time', '1',
                    '/g1_cmd_vel_bridge', 'enable_motion',
                ],
                cwd=self.workspace,
                env=environment,
                capture_output=True,
                text=True,
                timeout=5.0,
                check=False,
            )
            output = f'{result.stdout}\n{result.stderr}'
            if 'Boolean value is: True' in output:
                enabled = True
            elif 'Boolean value is: False' in output:
                enabled = False
            else:
                enabled = None
        except (OSError, subprocess.TimeoutExpired):
            enabled = None
        finally:
            self._status_query_lock.release()
        if enabled is not None:
            self.publish_stop_status(not enabled)
        elif self._last_stop_status is None:
            # Safe initial value only. Once a real state is known, a temporary
            # discovery/query failure must never make the UI oscillate.
            self.publish_stop_status(True)

    def send_pad_command(self, linear, angular):
        packet = struct.pack('!2f', float(linear), float(angular))
        self._pad_socket.sendto(packet, ('127.0.0.1', self.pad_udp_port))

    def pad_cmd_vel(self, message):
        linear = float(message.linear.x)
        angular = float(message.angular.z)
        if not math.isfinite(linear) or not math.isfinite(angular):
            self.get_logger().error('Rejected non-finite /app/cmd_vel command')
            return
        linear = max(-self.pad_max_linear, min(self.pad_max_linear, linear))
        angular = max(-self.pad_max_angular, min(self.pad_max_angular, angular))
        self.send_pad_command(linear, angular)

    def publish_navigation_status(self, payload):
        message = String()
        message.data = json.dumps(
            payload, ensure_ascii=False, separators=(',', ':'))
        self.navigation_status_publisher.publish(message)

    def send_navigation_command(self, payload):
        encoded = json.dumps(
            payload, ensure_ascii=False, separators=(',', ':')).encode('utf-8')
        self._nav_command_socket.sendto(
            encoded, ('127.0.0.1', self.nav_command_udp_port))

    def receive_navigation_status(self):
        while True:
            try:
                packet, _ = self._nav_status_socket.recvfrom(8192)
            except BlockingIOError:
                return
            try:
                payload = json.loads(packet.decode('utf-8'))
                if not isinstance(payload, dict) or 'status' not in payload:
                    raise ValueError('invalid status object')
            except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
                self.get_logger().error(
                    f'Rejected navigation status packet: {error}')
                continue
            self.publish_navigation_status(payload)

    @staticmethod
    def finite_pose(pose):
        values = (
            pose.position.x, pose.position.y,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
        )
        return all(math.isfinite(float(value)) for value in values)

    def navigation_goal(self, message):
        frame = message.header.frame_id.lstrip('/')
        if frame != 'map':
            self.publish_navigation_status({
                'status': 'invalid',
                'message': '目标坐标系必须是map',
                'goal_id': None,
            })
            return
        if self._last_stop_status is not False:
            self.publish_navigation_status({
                'status': 'rejected',
                'message': '运动桥尚未恢复，拒绝提交导航目标',
                'goal_id': None,
            })
            return
        if not self.finite_pose(message.pose):
            self.publish_navigation_status({
                'status': 'invalid',
                'message': '目标点包含非有限数值',
                'goal_id': None,
            })
            return

        orientation = message.pose.orientation
        norm = math.sqrt(
            orientation.x ** 2 + orientation.y ** 2 +
            orientation.z ** 2 + orientation.w ** 2)
        if norm < 1.0e-6:
            self.publish_navigation_status({
                'status': 'invalid',
                'message': '目标朝向四元数无效',
                'goal_id': None,
            })
            return

        goal_id = uuid.uuid4().hex
        self.send_navigation_command({
            'op': 'goal',
            'goal_id': goal_id,
            'x': float(message.pose.position.x),
            'y': float(message.pose.position.y),
            'qx': float(orientation.x / norm),
            'qy': float(orientation.y / norm),
            'qz': float(orientation.z / norm),
            'qw': float(orientation.w / norm),
        })
        self.publish_navigation_status({
            'status': 'forwarded',
            'message': '目标已转发，等待Nav2确认',
            'goal_id': goal_id,
        })

    def cancel_navigation(self, request, response):
        del request
        self.send_navigation_command({'op': 'cancel'})
        response.success = True
        response.message = '取消请求已转发，最终结果请订阅/app/navigation_status'
        return response

    @staticmethod
    def _clean_output(text):
        """Remove known DDS discovery noise from an operator-facing reply."""
        ignored = {
            'sequence size exceeds remaining buffer',
        }
        return '\n'.join(
            line for line in (text or '').splitlines()
            if line.strip() and line.strip() not in ignored
        ).strip()

    @classmethod
    def _message(cls, stdout, stderr, fallback):
        parts = [
            cleaned for cleaned in (
                cls._clean_output(stdout), cls._clean_output(stderr)
            ) if cleaned
        ]
        message = '\n'.join(parts) or fallback
        # Keep rosbridge responses bounded even if a command becomes noisy.
        return message[-4000:]

    def arm_motion(self, response):
        with self._state_lock:
            if self._arm_running:
                response.success = False
                response.message = '开启运动检查正在执行，请勿重复提交'
                return response
            self._arm_running = True
            self._stop_requested.clear()
            try:
                process = subprocess.Popen(
                    [str(self.arm_script)],
                    cwd=self.workspace,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    start_new_session=True,
                )
            except OSError as error:
                self._arm_running = False
                response.success = False
                response.message = f'无法启动安全检查脚本: {error}'
                return response
            self._arm_process = process

        try:
            stdout, stderr = process.communicate(timeout=self.arm_timeout)
            stopped = self._stop_requested.is_set()
            response.success = process.returncode == 0 and not stopped
            if response.success:
                response.message = '安全检查通过，共享运动桥已恢复（enable_motion=true）'
                self.publish_stop_status(False)
            else:
                response.message = self._message(
                    stdout, stderr, '开启运动失败')
            if stopped:
                response.success = False
                response.message = '开启请求已被急停打断；共享运动桥保持关闭'
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            stdout, stderr = process.communicate(timeout=5.0)
            response.success = False
            response.message = self._message(
                stdout, stderr, '开启运动检查超时，已终止')
        finally:
            with self._state_lock:
                self._arm_process = None
                self._arm_running = False

        level = self.get_logger().info if response.success else self.get_logger().error
        level(f'/emergency_stop data=false: success={response.success}: {response.message}')
        return response

    def emergency_stop(self, response):
        # Latch immediately so a concurrent arm response can never report success.
        self._stop_requested.set()
        # Stop the Pad path immediately, before the parameter script completes.
        self.send_pad_command(0.0, 0.0)
        self.send_navigation_command({'op': 'cancel'})
        with self._state_lock:
            arm_process = self._arm_process
        if arm_process is not None and arm_process.poll() is None:
            try:
                os.killpg(arm_process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass

        with self._stop_lock:
            try:
                completed = subprocess.run(
                    [str(self.stop_script)],
                    cwd=self.workspace,
                    capture_output=True,
                    text=True,
                    timeout=self.stop_timeout,
                    check=False,
                )
                response.success = completed.returncode == 0
                if response.success:
                    response.message = '共享运动桥已暂停（enable_motion=false），原装手柄不受影响'
                    self.publish_stop_status(True)
                else:
                    response.message = self._message(
                        completed.stdout, completed.stderr, '急停执行失败')
            except subprocess.TimeoutExpired as error:
                response.success = False
                response.message = self._message(
                    error.stdout or '', error.stderr or '',
                    '急停脚本超时，请立即使用原装手柄接管')
            except OSError as error:
                response.success = False
                response.message = f'无法执行急停脚本: {error}'

        level = self.get_logger().warning if response.success else self.get_logger().fatal
        level(f'/emergency_stop data=true: success={response.success}: {response.message}')
        return response

    def set_emergency_stop(self, request, response):
        if request.data:
            return self.emergency_stop(response)
        return self.arm_motion(response)

    def destroy_node(self):
        self._pad_socket.close()
        self._nav_command_socket.close()
        self._nav_status_socket.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AppMotionServices()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
