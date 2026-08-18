#!/usr/bin/env bash
set -Eeuo pipefail

# Saved-map navigation for the upside-down MID-360 on G1. It consumes the
# persistent selector/bridge started by motion_bridge_real.sh and never owns it.

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
LOG_DIR="$WORKSPACE_ROOT/logs"
MAP_FILE="$WORKSPACE_ROOT/src/me_nav2_bringup/map/map1/test_map.yaml"
PIDS=()

cleanup() {
    local status=$?
    trap - EXIT INT TERM
    # Every managed command is a session leader. Stop its complete ROS launch
    # tree, not only the ros2 launch parent, and never leave stale Nav2 nodes.
    for pid in "${PIDS[@]}"; do
        kill -INT -- "-$pid" 2>/dev/null || true
    done
    local deadline=$((SECONDS + 5))
    while (( SECONDS < deadline )); do
        local alive=false
        for pid in "${PIDS[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                alive=true
                break
            fi
        done
        [[ "$alive" == false ]] && break
        sleep 0.2
    done
    for pid in "${PIDS[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
    for pid in "${PIDS[@]}"; do
        wait "$pid" 2>/dev/null || true
    done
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
    timeout --kill-after=2s "${seconds}s" ros2 topic echo \
        --no-daemon --spin-time 1 "$topic" --once --no-arr \
        >/dev/null 2>&1
}

wait_for_active() {
    local node=$1
    local deadline=$((SECONDS + ${2:-45}))
    while (( SECONDS < deadline )); do
        # Query the lifecycle service directly. This avoids false negatives
        # from the shared ros2 CLI daemon when Fast DDS and CycloneDDS are both
        # used on this host.
        if timeout --kill-after=1s 5s ros2 service call \
            "$node/get_state" lifecycle_msgs/srv/GetState '{}' 2>/dev/null \
            | grep -q "label='active'"; then
            return 0
        fi
        sleep 1
    done
    return 1
}

wait_for_transform() {
    local target_frame=$1
    local source_frame=$2
    local seconds=${3:-15}
    local output
    output="$(timeout --kill-after=2s "${seconds}s" \
        ros2 run tf2_ros tf2_echo "$target_frame" "$source_frame" \
        2>&1 || true)"
    [[ "$output" == *"Translation:"* ]]
}

clear_stale_fastlio() {
    local -a stale_pids=()
    local deadline

    mapfile -t stale_pids < <(pgrep -x fastlio_mapping || true)
    if (( ${#stale_pids[@]} == 0 )); then
        echo "[cleanup] 未发现残留 FAST-LIO。"
        return 0
    fi

    echo "[cleanup] 发现 ${#stale_pids[@]} 个残留 FAST-LIO: ${stale_pids[*]}"
    kill -INT "${stale_pids[@]}" 2>/dev/null || true
    deadline=$((SECONDS + 5))
    while (( SECONDS < deadline )) && pgrep -x fastlio_mapping >/dev/null; do
        sleep 0.2
    done

    mapfile -t stale_pids < <(pgrep -x fastlio_mapping || true)
    if (( ${#stale_pids[@]} > 0 )); then
        echo "[cleanup] SIGINT 后仍有残留，发送 SIGTERM: ${stale_pids[*]}"
        kill -TERM "${stale_pids[@]}" 2>/dev/null || true
        deadline=$((SECONDS + 3))
        while (( SECONDS < deadline )) && pgrep -x fastlio_mapping >/dev/null; do
            sleep 0.2
        done
    fi

    mapfile -t stale_pids < <(pgrep -x fastlio_mapping || true)
    if (( ${#stale_pids[@]} > 0 )); then
        echo "[cleanup] SIGTERM 后仍有残留，强制结束: ${stale_pids[*]}"
        kill -KILL "${stale_pids[@]}" 2>/dev/null || true
        sleep 0.5
    fi

    mapfile -t stale_pids < <(pgrep -x fastlio_mapping || true)
    if (( ${#stale_pids[@]} > 0 )); then
        echo "错误: 无法清理残留 FAST-LIO: ${stale_pids[*]}" >&2
        return 1
    fi
    echo "[cleanup] 残留 FAST-LIO 已全部清理。"
}

# Stop only a previous navigation chain. The persistent Pad selector and G1
# bridge are intentionally left untouched.
pkill -INT -f 'ros2 launch me_nav2_bringup my_nav2_launch.py' 2>/dev/null || true
clear_stale_fastlio
pkill -INT -f 'pc2_to_scan.py|async_slam_toolbox_node' 2>/dev/null || true
pkill -INT -f 'map_server|lifecycle_manager|controller_server|smoother_server|planner_server|behavior_server|bt_navigator|waypoint_follower|amcl|collision_monitor|velocity_smoother|robot_state_publisher|rviz2' \
    2>/dev/null || true
sleep 2

echo "[preflight] 检查共享运动桥、静态地图、G1 网卡和传感器..."
if ! pgrep -f 'pad_cmd_selector.py' >/dev/null 2>&1; then
    echo "错误: 共享Pad/Nav2选择节点未运行；请先执行 ./scripts/motion_bridge_real.sh" >&2
    exit 1
fi
if ! pgrep -f 'app_nav_gateway.py' >/dev/null 2>&1; then
    echo "错误: App导航网关未运行；请重新启动 ./scripts/motion_bridge_real.sh" >&2
    exit 1
fi
BRIDGE_PARAM_OUTPUT="$(timeout --kill-after=1s 6s env -u CYCLONEDDS_URI \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0 \
    ros2 param get --no-daemon --spin-time 1 \
    /g1_cmd_vel_bridge enable_motion 2>/dev/null || true)"
if ! grep -Eq '^Boolean value is: (True|False)$' <<< "$BRIDGE_PARAM_OUTPUT"; then
    echo "错误: 共享G1运动桥未运行；请先执行 ./scripts/motion_bridge_real.sh" >&2
    exit 1
fi
BRIDGE_ENABLED="$(awk '/Boolean value is:/ {print $4}' <<< "$BRIDGE_PARAM_OUTPUT")"
unset BRIDGE_PARAM_OUTPUT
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
    if ! timeout --kill-after=2s 45s ros2 topic echo \
        --no-daemon --spin-time 1 "$topic" --once --no-arr \
        >/dev/null 2>&1; then
        echo "错误: 45 秒内未收到 $topic" >&2
        exit 1
    fi
done

echo "[1/3] FAST-LIO odometry..."
setsid ros2 launch fast_lio mapping.launch.py config_file:=mid360_relay.yaml rviz:=false \
    > "$LOG_DIR/fast_lio.log" 2>&1 &
PIDS+=("$!")
sleep 10
if ! grep -q 'normalized=1 synthetic=0' "$LOG_DIR/fast_lio.log"; then
    echo "错误: FAST-LIO 未确认使用真实逐点时间，拒绝启动导航" >&2
    echo "请检查 $LOG_DIR/fast_lio.log 中的 PointXYZIRT/span_ms 输出" >&2
    exit 1
fi

echo "[2/3] Corrected /odom_2d and gravity-level /scan..."
setsid python3 "$SCRIPT_DIR/pc2_to_scan.py" --ros-args \
    -p cloud_topic:=/cloud_registered_body \
    -p cloud_in_body_frame:=true \
    -p odom_topic:=/Odometry \
    -p corrected_odom_topic:=/odom_2d \
    -p world_frame:=camera_init \
    -p corrected_world_frame:=odom_2d \
    -p target_frame:=base_link \
    -p upside_down_mount:=true \
    -p min_height:=-1.10 \
    -p max_height:=0.30 \
    -p range_min:=0.30 \
    -p range_max:=30.0 \
    -p self_filter_enabled:=true \
    -p self_min_x:=-0.35 \
    -p self_max_x:=0.40 \
    -p self_min_y:=-0.38 \
    -p self_max_y:=0.38 \
    -p ground_filter_enabled:=true \
    -p ground_max_height:=-1.07 \
    -p min_cluster_beams:=3 \
    -p cluster_distance_tolerance:=0.20 \
    > "$LOG_DIR/pointcloud2d.log" 2>&1 &
PIDS+=("$!")
sleep 3
if ! wait_for_topic /odom_2d 30 || ! wait_for_topic /scan 30; then
    echo "错误: 未形成 /odom_2d 或 /scan，请检查 FAST-LIO/投影日志" >&2
    exit 1
fi
for topic in /cloud_registered_body /Odometry; do
    TOPIC_INFO="$(timeout --kill-after=1s 5s ros2 topic info \
        --no-daemon --spin-time 2 "$topic" 2>/dev/null || true)"
    PUBLISHER_COUNT="$(awk '/^Publisher count:/ {print $3}' <<< "$TOPIC_INFO")"
    if [[ "$PUBLISHER_COUNT" != "1" ]]; then
        echo "错误: $topic 发布者数量为 ${PUBLISHER_COUNT:-未知}，期望为 1。" >&2
        echo "拒绝继续启动，请检查残留 FAST-LIO 进程。" >&2
        exit 1
    fi
done
unset TOPIC_INFO PUBLISHER_COUNT
if ! wait_for_transform odom_2d base_link 15; then
    echo "错误: /odom_2d 和 /scan 曾出现，但 TF odom_2d -> base_link 未持续形成" >&2
    if ! ip link show dev "$G1_INTERFACE" 2>/dev/null | grep -q 'LOWER_UP'; then
        echo "原因: G1 网卡 $G1_INTERFACE 已失去载波；请检查 VMware 网络适配器 2 是否已连接" >&2
    elif [[ "$(ip route get "$G1_IP" 2>/dev/null)" != *"dev $G1_INTERFACE"* ]]; then
        echo "原因: 到 G1($G1_IP) 的路由已离开 $G1_INTERFACE" >&2
        ip route get "$G1_IP" 2>/dev/null || true
    else
        echo "请检查 $LOG_DIR/fast_lio.log 和 $LOG_DIR/pointcloud2d.log" >&2
    fi
    exit 1
fi

echo "[3/3] Saved-map localization, collision monitor and Nav2..."
setsid ros2 launch me_nav2_bringup my_nav2_launch.py map:="$MAP_FILE" \
    > "$LOG_DIR/nav2.log" 2>&1 &
PIDS+=("$!")
for node in /map_server /amcl /controller_server /collision_monitor; do
    if ! wait_for_active "$node" 60; then
        echo "错误: Nav2 节点 $node 未进入 active，请检查 $LOG_DIR/nav2.log" >&2
        exit 1
    fi
done

cat <<EOF

[定位] AMCL 已启动。请在 RViz 点击 “2D Pose Estimate”，
       按机器人在保存地图中的真实位置和朝向拖出箭头。
       脚本最多等待 5 分钟，收到稳定的 /amcl_pose 后再继续。
EOF
if ! wait_for_topic /amcl_pose 300; then
    echo "错误: 5 分钟内未收到 /amcl_pose；请检查初始位姿、/scan 和 TF" >&2
    exit 1
fi
for node in /planner_server /bt_navigator /velocity_smoother; do
    if ! wait_for_active "$node" 60; then
        echo "错误: 初始定位后 $node 仍未进入 active，请检查 $LOG_DIR/nav2.log" >&2
        exit 1
    fi
done

for pid in "${PIDS[@]}"; do
    if ! kill -0 "$pid" 2>/dev/null; then
        echo "错误: 导航核心进程启动失败，请检查 $LOG_DIR 下日志" >&2
        exit 1
    fi
done

cat <<EOF

=========================================
真机导航已接入常驻共享运动桥。
当前 enable_motion=$BRIDGE_ENABLED。

1. 在 RViz 设置 2D Pose Estimate，使机器人与保存地图对齐。
2. 确认路径、代价地图和 /scan 正常。
3. 如果运动锁为 False，现场确认安全后执行：
   ./scripts/arm_motion.sh

在此终端按 Ctrl+C 只停止导航；共享运动桥和Pad控制保持运行。
可逆暂停运动使用前端 /emergency_stop {data:true}。

日志：tail -f logs/g1_bridge.log logs/nav2.log
=========================================
EOF

# If any Nav2 child exits, stop only the navigation chain.
set +e
wait -n "${PIDS[@]}"
STATUS=$?
echo "导航核心进程已退出（状态 $STATUS），正在停止导航；共享运动桥保持运行。" >&2
exit "$STATUS"
