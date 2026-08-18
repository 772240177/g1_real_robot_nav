#!/usr/bin/env bash
set -eo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAP_DIR="$WS_DIR/src/me_nav2_bringup/map/map1"
MAP_YAML="$MAP_DIR/test_map.yaml"
SOURCE_PCD="$MAP_DIR/test.pcd"
WEB_PCD="$MAP_DIR/test_web_10cm.pcd"

for path in "$MAP_YAML" "$SOURCE_PCD"; do
    if [[ ! -f "$path" ]]; then
        echo "错误: 缺少地图文件 $path" >&2
        exit 1
    fi
done

# This service is deliberately independent of the G1 Ethernet/DDS setup.
unset CYCLONEDDS_URI G1_IP G1_LOCAL_IP G1_NETWORK_INTERFACE
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
set -u
# Keep this laptop-only demo isolated from any robot or stale ROS 2 process.
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

if [[ ! -f "$WEB_PCD" || "$SOURCE_PCD" -nt "$WEB_PCD" ]]; then
    python3 "$WS_DIR/scripts/downsample_pcd_for_web.py" \
        "$SOURCE_PCD" "$WEB_PCD" --leaf-size 0.10
fi

if ss -lnt '( sport = :9090 )' | tail -n +2 | grep -q .; then
    echo "错误: 9090 端口已被占用。请先在旧 rosbridge 终端按 Ctrl+C。" >&2
    exit 1
fi

WIFI_IP="$(ip -4 -o addr show dev wlo1 2>/dev/null | awk '{split($4, a, "/"); print a[1]; exit}')"
echo "Web 地图服务：ws://${WIFI_IP:-<笔记本IP>}:9090"
echo "  2D地图: /app/get_map (nav_msgs/srv/GetMap，按需直接返回)"
echo "  3D点云: /map_cloud (sensor_msgs/msg/PointCloud2，10cm降采样)"
echo "  导航目标: /app/goal_pose (geometry_msgs/msg/PoseStamped)"
echo "  导航状态: /app/navigation_status (std_msgs/msg/String JSON)"
echo "  取消导航: /app/cancel_navigation (std_srvs/srv/Trigger)"

exec ros2 launch me_nav2_bringup web_map_bridge.launch.py \
    map:="$MAP_YAML" pcd:="$WEB_PCD" port:=9090
