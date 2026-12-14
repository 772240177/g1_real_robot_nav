"""Exercise the production point-cloud projector using synthetic data only.

Run from a sourced ROS 2 environment. No rclpy.init(), DDS, SDK, or hardware.
"""

from collections import deque
import logging
import math
from types import SimpleNamespace

from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

from pc2_to_scan import PC2ToScan, stamp_ns


class OfflineProjector:
    """Use real callbacks with a deterministic fixture and an in-memory publisher."""

    cloud_callback = PC2ToScan.cloud_callback
    process_pending_clouds = PC2ToScan.process_pending_clouds
    matching_odom = PC2ToScan.matching_odom
    publish_scan = PC2ToScan.publish_scan
    filter_small_clusters = PC2ToScan.filter_small_clusters

    def __init__(self):
        self.odom_cache = deque(maxlen=50)
        self.cloud_cache = deque(maxlen=10)
        self.scans = []
        self.scan_pub = SimpleNamespace(publish=self.scans.append)
        self.cloud_count = self.drop_count = self.diagnostic_interval = 0
        self.odom_tolerance_ns = 20_000_000
        self.restamp_output = False
        self.target_frame = 'base_link'
        self.cloud_in_body_frame = self.upside_down_mount = True
        self.self_filter_enabled = self.ground_filter_enabled = True
        self.self_min_x, self.self_max_x = -0.35, 0.40
        self.self_min_y, self.self_max_y = -0.38, 0.38
        self.ground_max_height = -1.07
        self.min_height, self.max_height = -1.10, 0.30
        self.range_min, self.range_max = 0.30, 30.0
        self.min_cluster_beams, self.cluster_distance_tolerance = 3, 0.20
        self.angle_min, self.angle_max = -math.pi, math.pi
        self.angle_increment, self.beam_count = math.pi / 180, 361
        self.scan_time = 0.1

    @staticmethod
    def get_logger():
        return logging.getLogger('offline_scan_demo')


def header(ms):
    msg = Header()
    msg.frame_id = 'body'
    msg.stamp.sec, remainder = divmod(ms, 1000)
    msg.stamp.nanosec = remainder * 1_000_000
    return msg


def arc(radius, start_deg, height):
    # Use beam centers and reverse Y/Z for the upside-down sensor.
    for index in range(3):
        angle = math.radians(start_deg + index + 0.5)
        yield (radius * math.cos(angle), -radius * math.sin(angle), -height)


def main():
    projector = OfflineProjector()
    stamp = header(1000).stamp
    # Cached odometry at the origin with identity rotation.
    projector.odom_cache.append(
        (stamp_ns(stamp), stamp, 0., 0., 0., 0., 0., 0., 0., 1.))
    points = [
        *arc(2.0, 10, 0.0),     # obstacle to the left
        *arc(0.35, -10, 0.0),   # robot body
        *arc(1.0, 30, -1.09),   # ground
        (0.8, 0.0, 0.0),        # isolated return
    ]
    for ms in (970, 1010, 1050):  # stale, matched, awaiting newer odometry
        projector.cloud_callback(create_cloud_xyz32(header(ms), points))

    counts = (len(projector.scans), projector.drop_count, len(projector.cloud_cache))
    if counts != (1, 1, 1):
        raise RuntimeError(f'Unexpected scan, drop and pending counts {counts}')
    scan = projector.scans[0]
    hits = {i: r for i, r in enumerate(scan.ranges) if math.isfinite(r)}
    if set(hits) != {190, 191, 192} or any(
            not math.isclose(r, 2.0, abs_tol=1e-5) for r in hits.values()):
        raise RuntimeError(f'Unexpected obstacle beams {hits}')
    if stamp_ns(scan.header.stamp) != stamp_ns(stamp) or scan.header.frame_id != 'base_link':
        raise RuntimeError('Incorrect odometry timestamp or scan frame')
    print(f'Scans={counts[0]} stale={counts[1]} pending={counts[2]} '
          f'beams={len(hits)} nearest={min(hits.values()):.2f}m')


if __name__ == '__main__':
    main()
