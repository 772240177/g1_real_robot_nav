#!/usr/bin/env python3
"""
G1 PointCloud2 → FAST-LIO PointXYZI 格式转换 (numpy 批量优化版)
G1:  x(F32),y(F32),z(F32),intensity(F32),ring(U16),time(U32)   step=22
目标: x(F32),y(F32),z(F32),intensity(F32),tag(U8),line(U8)   step=20
"""
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField


class G1CloudRelay(Node):
    def __init__(self):
        super().__init__('g1_cloud_relay')
        self.pub = self.create_publisher(PointCloud2, '/livox_cloud', 10)
        self.sub = self.create_subscription(
            PointCloud2, '/utlidar/cloud_livox_mid360', self.callback, 10)
        self.get_logger().info('G1 Cloud Relay (numpy): /utlidar/cloud_livox_mid360 → /livox_cloud')
        self.frame_count = 0

    def callback(self, msg: PointCloud2):
        in_step = msg.point_step
        n = msg.width * msg.height
        if n == 0:
            return

        # 输入数据 → uint8 二维数组 (n, in_step)
        raw_u8 = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, in_step)

        # 输出 (n, 20) —— x | y | z | intensity | tag | line | pad
        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = n
        out.is_bigendian = False
        out.is_dense = msg.is_dense
        out.point_step = 20
        out.row_step = 20 * n
        out.fields = [
            PointField(name='x',            offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y',            offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z',            offset=8,  datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity',    offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name='tag',          offset=16, datatype=PointField.UINT8,   count=1),
            PointField(name='line',         offset=17, datatype=PointField.UINT8,   count=1),
        ]

        # 批量构造输出 → 一次分配, 分片拷贝
        out_u8 = np.zeros((n, 20), dtype=np.uint8)
        out_u8[:, 0:12]  = raw_u8[:, 0:12]    # x, y, z
        out_u8[:, 12:16] = raw_u8[:, 12:16]   # intensity ← intensity
        out_u8[:, 16]    = 0x10                # tag
        out_u8[:, 17]    = raw_u8[:, 16]       # line ← ring 低字节

        out.data = out_u8.tobytes()
        self.pub.publish(out)

        self.frame_count += 1
        if self.frame_count % 50 == 0:
            self.get_logger().info(f'Relay: {self.frame_count} frames, last {n} points')


def main():
    rclpy.init(args=sys.argv)
    node = G1CloudRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
