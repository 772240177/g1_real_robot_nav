#!/usr/bin/env python3
"""Generate a physical-world 2D LaserScan from a FAST-LIO scan cloud.

Prefer FAST-LIO's ``cloud_registered_body``: it is generated from the same
undistorted scan as the matching odometry sample.  Converting the world-frame
cloud back to the body frame is retained as a compatibility mode.  On this G1
the upside-down IMU makes FAST-LIO's world Y and Z axes point opposite to ROS's
physical left/up convention.  This node applies the fixed Rx(pi) mounting
correction, removes roll/pitch, and reduces the points to a LaserScan.
"""

from collections import deque
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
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
        self.declare_parameter('cloud_in_body_frame', False)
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
        # Keep nearby obstacles visible to Nav2.  A 0.55 m cutoff created a
        # dangerous blind annulus just outside the G1 footprint.
        self.declare_parameter('range_min', 0.30)
        self.declare_parameter('range_max', 30.0)
        # Reject returns from the G1 itself. The box stays close to the Nav2
        # footprint so obstacles outside the robot remain observable.
        self.declare_parameter('self_filter_enabled', True)
        self.declare_parameter('self_min_x', -0.35)
        self.declare_parameter('self_max_x', 0.40)
        self.declare_parameter('self_min_y', -0.38)
        self.declare_parameter('self_max_y', 0.38)
        # Floor is measured near z=-1.25 m at the IMU. Keep a margin for gait
        # vibration and reject points at or below this threshold.
        self.declare_parameter('ground_filter_enabled', True)
        self.declare_parameter('ground_max_height', -1.07)
        self.declare_parameter('min_cluster_beams', 3)
        self.declare_parameter('cluster_distance_tolerance', 0.20)
        self.declare_parameter('diagnostic_interval', 50)
        self.declare_parameter('diagnostic_front_angle', math.radians(45.0))
        self.declare_parameter('diagnostic_near_range', 1.0)
        self.declare_parameter('scan_time', 0.1)
        self.declare_parameter('odom_tolerance', 0.02)
        # G1 and a suspended VMware guest can differ by minutes. FAST-LIO must
        # retain sensor time internally, but every Nav2-facing message and TF
        # must use the VM's current ROS clock.
        self.declare_parameter('restamp_output', True)
        self.declare_parameter('clock_offset_warn', 1.0)
        self.declare_parameter('max_position_radius', 500.0)
        self.declare_parameter('max_linear_speed', 5.0)
        self.declare_parameter('max_yaw_rate', 4.0)

        self.cloud_topic = self.get_parameter('cloud_topic').value
        self.cloud_in_body_frame = bool(
            self.get_parameter('cloud_in_body_frame').value)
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
        self.self_filter_enabled = bool(
            self.get_parameter('self_filter_enabled').value)
        self.self_min_x = float(self.get_parameter('self_min_x').value)
        self.self_max_x = float(self.get_parameter('self_max_x').value)
        self.self_min_y = float(self.get_parameter('self_min_y').value)
        self.self_max_y = float(self.get_parameter('self_max_y').value)
        self.ground_filter_enabled = bool(
            self.get_parameter('ground_filter_enabled').value)
        self.ground_max_height = float(
            self.get_parameter('ground_max_height').value)
        self.min_cluster_beams = int(
            self.get_parameter('min_cluster_beams').value)
        self.cluster_distance_tolerance = float(
            self.get_parameter('cluster_distance_tolerance').value)
        self.diagnostic_interval = int(
            self.get_parameter('diagnostic_interval').value)
        self.diagnostic_front_angle = float(
            self.get_parameter('diagnostic_front_angle').value)
        self.diagnostic_near_range = float(
            self.get_parameter('diagnostic_near_range').value)
        self.scan_time = float(self.get_parameter('scan_time').value)
        self.odom_tolerance_ns = int(
            float(self.get_parameter('odom_tolerance').value) * 1_000_000_000)
        self.restamp_output = bool(self.get_parameter('restamp_output').value)
        self.clock_offset_warn_ns = int(
            float(self.get_parameter('clock_offset_warn').value) * 1_000_000_000)
        self.max_position_radius = float(
            self.get_parameter('max_position_radius').value)
        self.max_linear_speed = float(self.get_parameter('max_linear_speed').value)
        self.max_yaw_rate = float(self.get_parameter('max_yaw_rate').value)

        if self.min_height >= self.max_height:
            raise ValueError('min_height must be smaller than max_height')
        if self.angle_increment <= 0.0:
            raise ValueError('angle_increment must be positive')
        if self.self_min_x >= self.self_max_x or self.self_min_y >= self.self_max_y:
            raise ValueError('self-filter box min values must be smaller than max values')
        if self.min_cluster_beams < 1:
            raise ValueError('min_cluster_beams must be at least 1')
        if self.cluster_distance_tolerance < 0.0:
            raise ValueError('cluster_distance_tolerance cannot be negative')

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
        self.clock_offset_warned = False
        self.get_logger().info(
            f'Physical PC2->Scan: {self.cloud_topic} + {self.odom_topic} -> /scan; '
            f'cloud_frame={"body" if self.cloud_in_body_frame else "world"}, '
            f'odom={self.odom_frame}, frame={self.target_frame}, '
            f'upside_down={self.upside_down_mount}, '
            f'height=[{self.min_height:.2f}, {self.max_height:.2f}] m, '
            f'self_box=x[{self.self_min_x:.2f},{self.self_max_x:.2f}] '
            f'y[{self.self_min_y:.2f},{self.self_max_y:.2f}], '
            f'ground_z>{self.ground_max_height:.2f}, '
            f'min_cluster={self.min_cluster_beams}, '
            f'{self.beam_count} beams')

    def odom_callback(self, msg: Odometry):
        key = stamp_ns(msg.header.stamp)
        local_stamp = self.get_clock().now().to_msg()
        local_key = stamp_ns(local_stamp)
        if (not self.clock_offset_warned
                and abs(local_key - key) > self.clock_offset_warn_ns):
            self.get_logger().warning(
                'Sensor clock differs from the VM clock by '
                f'{(local_key - key) / 1.0e9:.3f}s; restamping Nav2 outputs')
            self.clock_offset_warned = True
        output_stamp = local_stamp if self.restamp_output else msg.header.stamp
        position = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if not self.odom_is_sane(key, position.x, position.y, position.z, yaw):
            return

        pose_y = -position.y if self.upside_down_mount else position.y
        pose_z = -position.z if self.upside_down_mount else position.z
        pose_yaw = -yaw if self.upside_down_mount else yaw

        orientation = msg.pose.pose.orientation
        quaternion_norm = math.sqrt(
            orientation.x * orientation.x + orientation.y * orientation.y
            + orientation.z * orientation.z + orientation.w * orientation.w)
        if quaternion_norm < 1.0e-12:
            qx = qy = qz = 0.0
            qw = 1.0
        else:
            qx = orientation.x / quaternion_norm
            qy = orientation.y / quaternion_norm
            qz = orientation.z / quaternion_norm
            qw = orientation.w / quaternion_norm
        # Retain the Nav2-facing odometry timestamp with the synchronized pose.
        # If cloud conversion completes later, publish_scan() restamps both the
        # scan and a repeated copy of this matched planar TF together.
        self.odom_cache.append(
            (key, output_stamp, position.x, pose_y, pose_z,
             pose_yaw, qx, qy, qz, qw))
        self.last_accepted_odom = (
            key, position.x, position.y, position.z, yaw)

        transform = TransformStamped()
        transform.header.stamp = output_stamp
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
        corrected.header.stamp = output_stamp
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

    def filter_small_clusters(self, ranges):
        """Remove short runs of adjacent beams at a consistent range."""
        if self.min_cluster_beams <= 1:
            return 0

        clusters = []
        current = []
        previous_range = None
        for index, distance in enumerate(ranges):
            finite = math.isfinite(float(distance))
            connected = (
                finite and previous_range is not None and
                abs(float(distance) - previous_range) <=
                self.cluster_distance_tolerance)
            if finite and (not current or connected):
                current.append(index)
            else:
                if current:
                    clusters.append(current)
                current = [index] if finite else []
            previous_range = float(distance) if finite else None
        if current:
            clusters.append(current)

        removed = 0
        for cluster in clusters:
            if len(cluster) < self.min_cluster_beams:
                ranges[cluster] = np.inf
                removed += len(cluster)
        return removed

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

        _, output_stamp, px, py, pz, yaw, qx, qy, qz, qw = odom
        point_x = points[:, 0].astype(np.float32)
        point_y = points[:, 1].astype(np.float32)
        point_z = points[:, 2].astype(np.float32)

        if self.cloud_in_body_frame:
            # Rotate the synchronized IMU-body scan into FAST-LIO's world
            # orientation. Translation is deliberately omitted: these are
            # vectors relative to the body origin. This avoids subtracting two
            # independently serialized world poses while the G1 is walking.
            r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
            r01 = 2.0 * (qx * qy - qz * qw)
            r02 = 2.0 * (qx * qz + qy * qw)
            r10 = 2.0 * (qx * qy + qz * qw)
            r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
            r12 = 2.0 * (qy * qz - qx * qw)
            r20 = 2.0 * (qx * qz - qy * qw)
            r21 = 2.0 * (qy * qz + qx * qw)
            r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
            dx = r00 * point_x + r01 * point_y + r02 * point_z
            raw_world_y = r10 * point_x + r11 * point_y + r12 * point_z
            raw_world_z = r20 * point_x + r21 * point_y + r22 * point_z
            if self.upside_down_mount:
                dy = -raw_world_y
                dz = -raw_world_z
            else:
                dy = raw_world_y
                dz = raw_world_z
        else:
            if self.upside_down_mount:
                point_y = -point_y
                point_z = -point_z
            dx = point_x - px
            dy = point_y - py
            dz = point_z - pz

        # Rotate the world-frame scan into a yaw-only, gravity-level local frame.
        # This automatically removes the upside-down mounting and body roll/pitch.
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        x = cos_yaw * dx + sin_yaw * dy
        y = -sin_yaw * dx + cos_yaw * dy

        height_mask = (dz >= self.min_height) & (dz <= self.max_height)
        ground_mask = np.ones(len(dz), dtype=bool)
        if self.ground_filter_enabled:
            ground_mask = dz > self.ground_max_height
        self_mask = np.zeros(len(dz), dtype=bool)
        if self.self_filter_enabled:
            self_mask = (
                (x >= self.self_min_x) & (x <= self.self_max_x) &
                (y >= self.self_min_y) & (y <= self.self_max_y))
        keep_mask = height_mask & ground_mask & ~self_mask
        removed_ground = int(np.count_nonzero(height_mask & ~ground_mask))
        removed_self = int(np.count_nonzero(height_mask & ground_mask & self_mask))
        x, y = x[keep_mask], y[keep_mask]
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
        removed_cluster_beams = self.filter_small_clusters(ranges)

        # Point-cloud conversion can finish several hundred milliseconds after
        # the matching odometry callback. Restamp the scan when it is actually
        # published and repeat the matched planar TF at exactly that stamp.
        # Otherwise Nav2 sees an already-stale scan and may drop it from both
        # costmaps or collision_monitor before obstacle checking.
        scan_stamp = self.get_clock().now().to_msg() if self.restamp_output else output_stamp
        if self.restamp_output:
            transform = TransformStamped()
            transform.header.stamp = scan_stamp
            transform.header.frame_id = self.odom_frame
            transform.child_frame_id = self.target_frame
            transform.transform.translation.x = px
            transform.transform.translation.y = py
            transform.transform.translation.z = 0.0
            transform.transform.rotation.z = math.sin(0.5 * yaw)
            transform.transform.rotation.w = math.cos(0.5 * yaw)
            self.tf_broadcaster.sendTransform(transform)

        scan = LaserScan()
        scan.header.stamp = scan_stamp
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
        if (self.diagnostic_interval > 0 and
                self.cloud_count % self.diagnostic_interval == 0):
            finite_beams = int(np.count_nonzero(np.isfinite(ranges)))
            beam_angles = (
                self.angle_min + np.arange(self.beam_count) * self.angle_increment)
            near_front = (
                (np.abs(beam_angles) <= self.diagnostic_front_angle) &
                np.isfinite(ranges) &
                (ranges <= self.diagnostic_near_range))
            near_front_count = int(np.count_nonzero(near_front))
            nearest_text = (
                f'{float(np.min(ranges[near_front])):.3f}m'
                if near_front_count else 'none')
            self.get_logger().info(
                f'Published {self.cloud_count} scans; '
                f'{finite_beams}/{self.beam_count} finite beams; '
                f'filtered self_points={removed_self}, '
                f'ground_points={removed_ground}, '
                f'small_cluster_beams={removed_cluster_beams}; '
                f'front_near(<={self.diagnostic_near_range:.2f}m, '
                f'+/-{math.degrees(self.diagnostic_front_angle):.0f}deg)='
                f'{near_front_count}, nearest={nearest_text}')


def main():
    rclpy.init(args=sys.argv)
    node = PC2ToScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
