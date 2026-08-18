#!/usr/bin/env python3

import rclpy
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetMap
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


class WebMapRepublisher(Node):
    """Publish one cached map when a reconnecting web client requests it."""

    def __init__(self):
        super().__init__('web_map_republisher')

        self.declare_parameter('source_topic', '/map_static_source')
        self.declare_parameter('output_topic', '/map')
        self.declare_parameter('request_service', '/app/request_map')
        self.declare_parameter('get_map_service', '/app/get_map')

        source_topic = self.get_parameter('source_topic').value
        output_topic = self.get_parameter('output_topic').value
        request_service = self.get_parameter('request_service').value
        get_map_service = self.get_parameter('get_map_service').value

        source_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        web_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._map = None
        self._publisher = self.create_publisher(
            OccupancyGrid, output_topic, web_qos)
        self._subscription = self.create_subscription(
            OccupancyGrid, source_topic, self._receive_map, source_qos)
        self._service = self.create_service(
            Trigger, request_service, self._request_map)
        self._get_map_service = self.create_service(
            GetMap, get_map_service, self._get_map)

        self.get_logger().info(
            f'Waiting for {source_topic}; {request_service} publishes one '
            f'message on {output_topic}; {get_map_service} returns it directly')

    def _receive_map(self, message):
        first_map = self._map is None
        self._map = message
        if first_map:
            self.get_logger().info(
                f'Cached map {message.info.width}x{message.info.height}, '
                f'resolution={message.info.resolution:.3f}m')

    def _request_map(self, _request, response):
        if self._map is None:
            response.success = False
            response.message = '地图尚未加载'
            return response

        self._map.header.stamp = self.get_clock().now().to_msg()
        self._publisher.publish(self._map)
        response.success = True
        response.message = '地图已发布一次'
        return response

    def _get_map(self, _request, response):
        if self._map is None:
            self.get_logger().warning('Map requested before it was loaded')
            return response

        self._map.header.stamp = self.get_clock().now().to_msg()
        response.map = self._map
        return response


def main(args=None):
    rclpy.init(args=args)
    node = WebMapRepublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
