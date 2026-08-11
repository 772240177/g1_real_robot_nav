#!/usr/bin/env python3
"""QoS bridge: /scan_raw(RELIABLE) → /scan(BEST_EFFORT) for slam_toolbox"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan


class ScanRelay(Node):
    def __init__(self):
        super().__init__('scan_besteffort_relay')
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.pub = self.create_publisher(LaserScan, '/scan', qos)
        self.sub = self.create_subscription(LaserScan, '/scan_raw', self.cb, 10)
        self.get_logger().info('QoS relay: /scan_raw → /scan (BEST_EFFORT)')

    def cb(self, msg):
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(ScanRelay())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
