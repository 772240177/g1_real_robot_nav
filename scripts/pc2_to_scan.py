#!/usr/bin/env python3
"""Generate a physical-world 2D LaserScan from FAST-LIO's registered cloud.

FAST-LIO publishes the current scan in ``camera_init`` together with an odometry
pose for the IMU ``body`` frame.  On this G1 the upside-down IMU makes FAST-LIO's
world Y and Z axes point opposite to ROS's physical left/up convention.  This
node applies the fixed Rx(pi) mounting correction, removes roll/pitch, and then
reduces the points to a LaserScan for slam_toolbox.
"""

from collections import deque
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw_from_quaternion(q):
    """Return world yaw; valid even when the sensor is mounted roll=pi."""
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if norm < 1.0e-12:
        return 0.0
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    r10 = 2.0 * (x * y + w * z)
    r00 = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(r10, r00)


class PC2ToScan(Node):
    def __init__(self):
        super().__init__('pc2_to_scan')

        self.declare_parameter('cloud_topic', '/cloud_registered')
        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('corrected_odom_topic', '/odom_2d')
        self.declare_parameter('world_frame', 'camera_init')
        self.declare_parameter('corrected_world_frame', 'odom_2d')
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('upside_down_mount', True)
        # Physical height relative to the LiDAR/IMU origin after correcting the
        # upside-down mounting.  The measured floor is about -1.25 m; -1.10 m
        # includes low boxes/table legs while keeping a 15 cm ground margin.
        self.declare_parameter('min_height', -1.10)
        self.declare_parameter('max_height', 0.30)
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment', 0.0087)
        self.declare_parameter('range_min', 0.55)
        self.declare_parameter('range_max', 30.0)
        self.declare_parameter('scan_time', 0.1)
        self.declare_parameter('odom_tolerance', 0.02)
        self.declare_parameter('max_position_radius', 500.0)
        self.declare_parameter('max_linear_speed', 5.0)
        self.declare_parameter('max_yaw_rate', 4.0)

        self.cloud_topic = self.get_parameter('cloud_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.corrected_odom_topic = self.get_parameter('corrected_odom_topic').value
        self.world_frame = self.get_parameter('world_frame').value
        self.corrected_world_frame = self.get_parameter('corrected_world_frame').value
        self.target_frame = self.get_parameter('target_frame').value
        self.upside_down_mount = bool(
            self.get_parameter('upside_down_mount').value)
        self.odom_frame = (
            self.corrected_world_frame if self.upside_down_mount else self.world_frame)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.angle_min = float(self.get_parameter('angle_min').value)
        requested_angle_max = float(self.get_parameter('angle_max').value)
        self.angle_increment = float(self.get_parameter('angle_increment').value)
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.scan_time = float(self.get_parameter('scan_time').value)
        self.odom_tolerance_ns = int(
            float(self.get_parameter('odom_tolerance').value) * 1_000_000_000)
        self.max_position_radius = float(
            self.get_parameter('max_position_radius').value)
        self.max_linear_speed = float(self.get_parameter('max_linear_speed').value)
        self.max_yaw_rate = float(self.get_parameter('max_yaw_rate').value)

        if self.min_height >= self.max_height:
            raise ValueError('min_height must be smaller than max_height')
        if self.angle_increment <= 0.0:
            raise ValueError('angle_increment must be positive')

        self.beam_count = int(
            math.floor((requested_angle_max - self.angle_min) / self.angle_increment)) + 1
        self.angle_max = self.angle_min + (self.beam_count - 1) * self.angle_increment

        reliable = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.scan_pub = self.create_publisher(LaserScan, '/scan', reliable)
        self.corrected_odom_pub = self.create_publisher(
            Odometry, self.corrected_odom_topic, reliable)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, reliable)
        self.cloud_sub = self.create_subscription(
            PointCloud2, self.cloud_topic, self.cloud_callback, reliable)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        if self.upside_down_mount:
            correction = TransformStamped()
            correction.header.stamp = self.get_clock().now().to_msg()
            correction.header.frame_id = self.corrected_world_frame
            correction.child_frame_id = self.world_frame
            # camera_init coordinates -> physical ROS coordinates: y=-y, z=-z.
            correction.transform.rotation.x = 1.0
            correction.transform.rotation.w = 0.0
            self.static_tf_broadcaster.sendTransform(correction)

        self.odom_cache = deque(maxlen=50)
        self.cloud_cache = deque(maxlen=10)
        self.cloud_count = 0
        self.drop_count = 0
        self.rejected_odom_count = 0
        self.last_accepted_odom = None
        self.get_logger().info(
            f'Physical PC2->Scan: {self.cloud_topic} + {self.odom_topic} -> /scan; '
            f'odom={self.odom_frame}, frame={self.target_frame}, '
            f'upside_down={self.upside_down_mount}, '
            f'height=[{self.min_height:.2f}, {self.max_height:.2f}] m, '
            f'{self.beam_count} beams')

    def odom_callback(self, msg: Odometry):
        key = stamp_ns(msg.header.stamp)
        position = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if not self.odom_is_sane(key, position.x, position.y, position.z, yaw):
            return

        pose_y = -position.y if self.upside_down_mount else position.y
        pose_z = -position.z if self.upside_down_mount else position.z
        pose_yaw = -yaw if self.upside_down_mount else yaw

        self.odom_cache.append((key, position.x, pose_y, pose_z, pose_yaw))
        self.last_accepted_odom = (
            key, position.x, position.y, position.z, yaw)

        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.target_frame
        transform.transform.translation.x = position.x
        transform.transform.translation.y = pose_y
        transform.transform.translation.z = 0.0
        transform.transform.rotation.z = math.sin(0.5 * pose_yaw)
        transform.transform.rotation.w = math.cos(0.5 * pose_yaw)
        self.tf_broadcaster.sendTransform(transform)

        # Nav2 needs an Odometry message consistent with the corrected planar
        # TF.  Do not feed it FAST-LIO's upside-down camera_init coordinates.
        corrected = Odometry()
        corrected.header.stamp = msg.header.stamp
        corrected.header.frame_id = self.odom_frame
        corrected.child_frame_id = self.target_frame
        corrected.pose.pose.position.x = position.x
        corrected.pose.pose.position.y = pose_y
        corrected.pose.pose.position.z = 0.0
        corrected.pose.pose.orientation.z = math.sin(0.5 * pose_yaw)
        corrected.pose.pose.orientation.w = math.cos(0.5 * pose_yaw)
        corrected.pose.covariance = list(msg.pose.covariance)
        corrected.twist.twist.linear.x = msg.twist.twist.linear.x
        corrected.twist.twist.linear.y = (
            -msg.twist.twist.linear.y if self.upside_down_mount
            else msg.twist.twist.linear.y)
        corrected.twist.twist.angular.z = (
            -msg.twist.twist.angular.z if self.upside_down_mount
            else msg.twist.twist.angular.z)
        corrected.twist.covariance = list(msg.twist.covariance)
        self.corrected_odom_pub.publish(corrected)
        self.process_pending_clouds()

    def odom_is_sane(self, key, x, y, z, yaw):
        """Keep a corrupt FAST-LIO pose from allocating a gigantic 2D map."""
        values = (x, y, z, yaw)
        sane = all(math.isfinite(value) for value in values)
        sane = sane and math.hypot(x, y) <= self.max_position_radius

        previous = self.last_accepted_odom
        if sane and previous is not None:
            prev_key, prev_x, prev_y, _, prev_yaw = previous
            dt = (key - prev_key) / 1_000_000_000.0
            if dt <= 0.0:
                sane = False
            else:
                # Generous margins tolerate normal gait vibration but reject
                # the kilometre-scale jumps produced by a poisoned estimator.
                max_distance = 0.5 + self.max_linear_speed * min(dt, 5.0)
                distance = math.hypot(x - prev_x, y - prev_y)
                yaw_delta = abs(math.atan2(
                    math.sin(yaw - prev_yaw), math.cos(yaw - prev_yaw)))
                max_yaw_delta = 0.5 + self.max_yaw_rate * min(dt, 1.0)
                sane = distance <= max_distance and yaw_delta <= max_yaw_delta

        if not sane:
            self.rejected_odom_count += 1
            if self.rejected_odom_count == 1 or self.rejected_odom_count % 50 == 0:
                self.get_logger().error(
                    'Rejected unsafe FAST-LIO pose; holding the last valid 2D pose '
                    f'(rejected={self.rejected_odom_count})')
        return sane

    def matching_odom(self, cloud_stamp_ns):
        if not self.odom_cache:
            return None
        match = min(self.odom_cache, key=lambda item: abs(item[0] - cloud_stamp_ns))
        if abs(match[0] - cloud_stamp_ns) > self.odom_tolerance_ns:
            return None
        return match

    def cloud_callback(self, msg: PointCloud2):
        self.cloud_cache.append(msg)
        self.process_pending_clouds()

    def process_pending_clouds(self):
        if not self.odom_cache or not self.cloud_cache:
            return

        pending = deque(maxlen=self.cloud_cache.maxlen)
        newest_odom_stamp = self.odom_cache[-1][0]
        while self.cloud_cache:
            msg = self.cloud_cache.popleft()
            cloud_stamp = stamp_ns(msg.header.stamp)
            odom = self.matching_odom(cloud_stamp)
            if odom is not None:
                self.publish_scan(msg, odom)
            elif cloud_stamp < newest_odom_stamp - self.odom_tolerance_ns:
                self.drop_count += 1
                if self.drop_count == 1 or self.drop_count % 50 == 0:
                    self.get_logger().warning(
                        f'No matching odometry; dropped {self.drop_count} stale cloud(s)')
            else:
                pending.append(msg)
        self.cloud_cache = pending

    def publish_scan(self, msg: PointCloud2, odom):

        points = pc2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(points) == 0:
            return

        _, px, py, pz, yaw = odom
        point_y = points[:, 1].astype(np.float32)
        point_z = points[:, 2].astype(np.float32)
        if self.upside_down_mount:
            point_y = -point_y
            point_z = -point_z
        dx = points[:, 0].astype(np.float32) - px
        dy = point_y - py
        dz = point_z - pz

        # Rotate the world-frame scan into a yaw-only, gravity-level local frame.
        # This automatically removes the upside-down mounting and body roll/pitch.
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        x = cos_yaw * dx + sin_yaw * dy
        y = -sin_yaw * dx + cos_yaw * dy

        height_mask = (dz >= self.min_height) & (dz <= self.max_height)
        x, y = x[height_mask], y[height_mask]
        if len(x) == 0:
            return

        ranges_sq = x * x + y * y
        angles = np.arctan2(y, x)
        valid = (
            np.isfinite(ranges_sq)
            & (ranges_sq >= self.range_min * self.range_min)
            & (ranges_sq <= self.range_max * self.range_max)
            & (angles >= self.angle_min)
            & (angles <= self.angle_max)
        )
        angles = angles[valid]
        distances = np.sqrt(ranges_sq[valid])

        ranges = np.full(self.beam_count, np.inf, dtype=np.float32)
        if len(distances):
            indices = np.floor(
                (angles - self.angle_min) / self.angle_increment).astype(np.int32)
            indices = np.clip(indices, 0, self.beam_count - 1)
            np.minimum.at(ranges, indices, distances)

        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        scan.header.frame_id = self.target_frame
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = self.scan_time / max(1, self.beam_count - 1)
        scan.scan_time = self.scan_time
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)

        self.cloud_count += 1
        if self.cloud_count % 50 == 0:
            finite_beams = int(np.count_nonzero(np.isfinite(ranges)))
            self.get_logger().info(
                f'Published {self.cloud_count} scans; {finite_beams}/{self.beam_count} finite beams')


def main():
    rclpy.init(args=sys.argv)
    node = PC2ToScan()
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
