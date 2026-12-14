#!/usr/bin/env python3
"""Select a short-lived Pad command over Nav2 without using twist_mux."""

import math
import socket
import struct

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class PadCmdSelector(Node):
    def __init__(self):
        super().__init__('pad_cmd_selector')
        self.declare_parameter('udp_port', 39001)
        self.declare_parameter('pad_timeout', 0.30)
        self.declare_parameter('resume_delay', 0.50)
        self.declare_parameter('nav_timeout', 0.30)
        self.declare_parameter('max_linear', 0.30)
        self.declare_parameter('max_lateral', 0.10)
        self.declare_parameter('max_angular', 0.20)

        self.pad_timeout = float(self.get_parameter('pad_timeout').value)
        self.resume_delay = float(self.get_parameter('resume_delay').value)
        self.nav_timeout = float(self.get_parameter('nav_timeout').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_lateral = float(self.get_parameter('max_lateral').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        port = int(self.get_parameter('udp_port').value)

        self.publisher = self.create_publisher(Twist, '/cmd_vel_selected', 10)
        # The hardware bridge always listens here. In navigation mode the
        # collision monitor is the sole effective publisher; without Nav2 this
        # node forwards only the low-speed Pad command directly.
        self.direct_publisher = self.create_publisher(
            Twist, '/cmd_vel_collision', 10)
        self.create_subscription(Twist, '/cmd_vel', self.nav_command, 10)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind(('127.0.0.1', port))
        self.socket.setblocking(False)
        self.nav = Twist()
        self.pad = Twist()
        self.nav_time = None
        self.pad_time = None
        self.manual_active = False
        self.collision_monitor_present = False
        self.create_timer(0.02, self.control_tick)
        self.create_timer(0.50, self.refresh_collision_monitor)
        self.get_logger().warning(
            f'Pad override ready on /app/cmd_vel via localhost UDP {port}; '
            f'limits=vx:{self.max_linear:.2f},vy:{self.max_lateral:.2f}m/s,'
            f'wz:{self.max_angular:.2f}rad/s, '
            f'timeout={self.pad_timeout:.2f}s')

    def refresh_collision_monitor(self):
        publishers = self.get_publishers_info_by_topic('/cmd_vel_collision')
        self.collision_monitor_present = any(
            info.node_name == 'collision_monitor' for info in publishers)

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1.0e9

    @staticmethod
    def copy_command(source):
        command = Twist()
        command.linear.x = source.linear.x
        command.linear.y = source.linear.y
        command.linear.z = source.linear.z
        command.angular.x = source.angular.x
        command.angular.y = source.angular.y
        command.angular.z = source.angular.z
        return command

    def nav_command(self, message):
        # Reject the whole command before clamping. In particular, min(limit,
        # NaN) can return limit. Never reuse an earlier velocity on bad input.
        components = (
            message.linear.x, message.linear.y, message.linear.z,
            message.angular.x, message.angular.y, message.angular.z,
        )
        if not all(math.isfinite(value) for value in components):
            self.nav = Twist()
            self.nav_time = None
            return
        self.nav = self.copy_command(message)
        self.nav_time = self.now_seconds()

    def receive_pad(self):
        while True:
            try:
                packet, _ = self.socket.recvfrom(64)
            except BlockingIOError:
                return
            if len(packet) != 8:
                self.get_logger().error('Rejected malformed Pad UDP command')
                continue
            linear, angular = struct.unpack('!2f', packet)
            if not math.isfinite(linear) or not math.isfinite(angular):
                self.get_logger().error('Rejected non-finite Pad UDP command')
                continue
            self.pad = Twist()
            self.pad.linear.x = max(-self.max_linear, min(self.max_linear, linear))
            self.pad.angular.z = max(-self.max_angular, min(self.max_angular, angular))
            self.pad_time = self.now_seconds()
            self.manual_active = True

    def control_tick(self):
        self.receive_pad()
        now = self.now_seconds()
        output = Twist()

        if self.manual_active and self.pad_time is not None:
            age = now - self.pad_time
            if age <= self.pad_timeout:
                output = self.copy_command(self.pad)
            elif age <= self.pad_timeout + self.resume_delay:
                # Network loss or button release: hold zero before giving Nav2
                # control back, avoiding an abrupt command-source transition.
                output = Twist()
            else:
                self.manual_active = False

        if not self.manual_active:
            if self.nav_time is not None and now - self.nav_time <= self.nav_timeout:
                output = self.copy_command(self.nav)

        # The Pad protocol remains forward/yaw-only, while Nav2 may use the
        # G1's native low-speed lateral stepping for holonomic obstacle avoidance.
        output.linear.y = max(
            -self.max_lateral, min(self.max_lateral, output.linear.y))
        self.publisher.publish(output)
        if not self.collision_monitor_present:
            # Manual-only fallback. Never forward a Nav2 command around a
            # missing/crashed collision monitor.
            direct = output if self.manual_active else Twist()
            self.direct_publisher.publish(direct)


def main(args=None):
    rclpy.init(args=args)
    node = PadCmdSelector()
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
