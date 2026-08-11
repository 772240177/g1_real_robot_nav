#!/usr/bin/env bash
set -Eeuo pipefail

# Saved-map navigation for the upside-down MID-360 on G1.
# Motion always starts disarmed; this script never sets enable_motion=true.

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
LOG_DIR="$WORKSPACE_ROOT/logs"
MAP_FILE="$WORKSPACE_ROOT/src/me_nav2_bringup/map/map1/test_map.yaml"
PIDS=()

cleanup() {
    local status=$?
    trap - EXIT INT TERM
    for pid in "${PIDS[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    exit "$status"
}
trap cleanup EXIT INT TERM

cd "$WORKSPACE_ROOT"
source "$SCRIPT_DIR/setup_g1_ros.sh"
G1_INTERFACE="$G1_NETWORK_INTERFACE"
mkdir -p "$LOG_DIR"

wait_for_topic() {
    local topic=$1
    local seconds=${2:-30}
    timeout --kill-after=2s "${seconds}s" ros2 topic echo "$topic" --once --no-arr \
        >/dev/null 2>&1
}

wait_for_active() {
    local node=$1
    local deadline=$((SECONDS + ${2:-45}))
    while (( SECONDS < deadline )); do
        if timeout --kill-after=1s 3s ros2 lifecycle get "$node" 2>/dev/null \
            | grep -q '^active '; then
            return 0
        fi
        sleep 1
    done
    return 1
}

wait_for_node() {
    local node=$1
    local deadline=$((SECONDS + ${2:-30}))
    while (( SECONDS < deadline )); do
        if timeout --kill-after=1s 3s ros2 node list 2>/dev/null | grep -Fxq "$node"; then
            return 0
        fi
        sleep 1
    done
    return 1
}

echo "[preflight] 检查静态地图、G1 网卡和传感器..."
if [[ ! -r "$MAP_FILE" ]]; then
    echo "错误: 找不到地图 $MAP_FILE；请先 ./scripts/save_map.sh" >&2
    exit 1
fi
if ! ip link show dev "$G1_INTERFACE" 2>/dev/null | grep -q 'state UP'; then
    echo "错误: G1 SDK2 网卡 $G1_INTERFACE 不存在或未 UP" >&2
    exit 1
fi
if [[ "$(ip route get "$G1_IP" 2>/dev/null)" != *"dev $G1_INTERFACE"* ]]; then
    echo "错误: 到 G1($G1_IP) 的路由没有经过 $G1_INTERFACE" >&2
    ip route get "$G1_IP" 2>/dev/null || true
    exit 1
fi
for topic in /utlidar/cloud_livox_mid360 /utlidar/imu_livox_mid360; do
    if ! timeout --kill-after=2s 45s ros2 topic echo "$topic" --once --no-arr \
        >/dev/null 2>&1; then
        echo "错误: 45 秒内未收到 $topic" >&2
        exit 1
    fi
done

# Stop only the old nodes that conflict with this navigation chain.
pkill -INT -f 'ros2 launch me_nav2_bringup my_nav2_launch.py' 2>/dev/null || true
pkill -INT -f 'ros2 launch g1_cmd_vel_bridge' 2>/dev/null || true
pkill -INT -f 'fastlio_mapping|pc2_to_scan.py|async_slam_toolbox_node' 2>/dev/null || true
pkill -INT -f 'g1_cmd_vel_bridge_node|controller_server|planner_server|bt_navigator|amcl|collision_monitor|velocity_smoother|twist_mux|robot_state_publisher' \
    2>/dev/null || true
sleep 2

echo "[1/4] FAST-LIO odometry..."
ros2 launch fast_lio mapping.launch.py config_file:=mid360_relay.yaml rviz:=false \
    > "$LOG_DIR/fast_lio.log" 2>&1 &
PIDS+=("$!")
sleep 10

echo "[2/4] Corrected /odom_2d and gravity-level /scan..."
python3 "$SCRIPT_DIR/pc2_to_scan.py" --ros-args \
    -p cloud_topic:=/cloud_registered \
    -p odom_topic:=/Odometry \
    -p corrected_odom_topic:=/odom_2d \
    -p world_frame:=camera_init \
    -p corrected_world_frame:=odom_2d \
    -p target_frame:=base_link \
    -p upside_down_mount:=true \
    -p min_height:=-1.10 \
    -p max_height:=0.30 \
    -p range_min:=0.55 \
    -p range_max:=30.0 \
    > "$LOG_DIR/pointcloud2d.log" 2>&1 &
PIDS+=("$!")
sleep 3
if ! wait_for_topic /odom_2d 30 || ! wait_for_topic /scan 30; then
    echo "错误: 未形成 /odom_2d 或 /scan，请检查 FAST-LIO/投影日志" >&2
    exit 1
fi

echo "[3/4] Saved-map localization and Nav2 (motion output remains gated)..."
ros2 launch me_nav2_bringup my_nav2_launch.py map:="$MAP_FILE" \
    > "$LOG_DIR/nav2.log" 2>&1 &
PIDS+=("$!")
for node in /map_server /amcl /controller_server /planner_server /bt_navigator \
    /velocity_smoother /collision_monitor; do
    if ! wait_for_active "$node" 60; then
        echo "错误: Nav2 节点 $node 未进入 active，请检查 $LOG_DIR/nav2.log" >&2
        exit 1
    fi
done

echo "[4/4] Unitree SDK2 bridge on $G1_INTERFACE (DISARMED)..."
# ROS nodes use CycloneDDS, but this process embeds Unitree's CycloneDDS SDK.
# Use Fast DDS for its ROS side to avoid loading two CycloneDDS ABIs together.
env -u CYCLONEDDS_URI RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0 \
    ros2 launch g1_cmd_vel_bridge g1_cmd_vel_bridge_sdk2_nav.launch.py \
    network_interface:="$G1_INTERFACE" \
    > "$LOG_DIR/g1_bridge.log" 2>&1 &
PIDS+=("$!")
if ! wait_for_node /g1_cmd_vel_bridge 30; then
    echo "错误: SDK2 运动桥未启动，请检查 $LOG_DIR/g1_bridge.log" >&2
    exit 1
fi
if [[ "$(timeout --kill-after=1s 5s env -u CYCLONEDDS_URI \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0 \
    ros2 param get /g1_cmd_vel_bridge enable_motion \
    2>/dev/null || true)" != *"False"* ]]; then
    echo "错误: 运动桥没有以 enable_motion=false 启动，拒绝继续" >&2
    exit 1
fi

for pid in "${PIDS[@]}"; do
    if ! kill -0 "$pid" 2>/dev/null; then
        echo "错误: 导航核心进程启动失败，请检查 $LOG_DIR 下日志" >&2
        exit 1
    fi
done

cat <<EOF

=========================================
真机导航已启动，但运动仍然锁定。

1. 在 RViz 设置 2D Pose Estimate，使机器人与保存地图对齐。
2. 确认路径、代价地图和 /scan 正常。
3. 现场清空人员与障碍并准备遥控器急停后，才执行：
   ./scripts/arm_motion.sh

安全接管（发布到 twist_mux 高优先级入口）：
   ros2 topic pub -r 10 --times 10 /teleop_cmd_vel geometry_msgs/msg/Twist \
     "{linear: {x: 0.2}, angular: {z: 0.0}}"

立即急停：
   ./scripts/emergency_stop.sh

日志：tail -f logs/g1_bridge.log logs/nav2.log
=========================================
EOF

# If any core child exits, stop the complete chain, including the hardware bridge.
set +e
wait -n "${PIDS[@]}"
STATUS=$?
echo "导航核心进程已退出（状态 $STATUS），正在停止整条导航链。" >&2
exit "$STATUS"
