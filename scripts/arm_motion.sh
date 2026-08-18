#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_g1_ros.sh" >/dev/null

check_lifecycle_active() {
    local node=$1
    if ! timeout --kill-after=1s 5s ros2 service call \
        "$node/get_state" lifecycle_msgs/srv/GetState '{}' 2>/dev/null \
        | grep -q "label='active'"; then
        echo "错误: $node 未处于 active，拒绝解除运动锁" >&2
        return 1
    fi
}

check_fresh_topic() {
    local topic=$1
    if ! timeout --kill-after=1s 5s ros2 topic echo \
        --no-daemon --spin-time 1 "$topic" --once --no-arr \
        >/dev/null 2>&1; then
        echo "错误: $topic 没有新数据，拒绝解除运动锁" >&2
        return 1
    fi
}

check_map_tf() {
    local output
    output="$(timeout --signal=INT --kill-after=1s 5s \
        ros2 run tf2_ros tf2_echo map base_link 2>&1 || true)"
    if ! grep -q 'Translation:' <<< "$output"; then
        echo "错误: map -> base_link 尚未建立；请先在 RViz 设置 2D Pose Estimate" >&2
        return 1
    fi
}

require_topic_counts() {
    local topic=$1
    local publishers=$2
    local subscribers=$3
    local info
    if ! info="$(timeout --kill-after=1s 5s ros2 topic info \
        --no-daemon --spin-time 1 "$topic" 2>/dev/null)" \
        || [[ "$info" != *"Publisher count: $publishers"* ]] \
        || [[ "$info" != *"Subscription count: $subscribers"* ]]; then
        echo "错误: $topic 需要 $publishers 个发布者/$subscribers 个订阅者，拒绝解除运动锁" >&2
        [[ -n "${info:-}" ]] && echo "$info" >&2
        return 1
    fi
}

check_topic_nodes() {
    local topic=$1
    local expected_publishers=$2
    local expected_subscribers=$3
    local info publishers subscribers
    if ! info="$(timeout --kill-after=1s 5s ros2 topic info \
        --no-daemon --spin-time 1 "$topic" --verbose 2>/dev/null)"; then
        echo "错误: 无法检查 $topic 的通信端点，拒绝解除运动锁" >&2
        return 1
    fi
    publishers="$(awk '
        /Publisher count:/ {section="pub"; next}
        /Subscription count:/ {section="sub"; next}
        section == "pub" && /Node name:/ {print $3}
    ' <<< "$info" | sort -u | paste -sd, -)"
    subscribers="$(awk '
        /Publisher count:/ {section="pub"; next}
        /Subscription count:/ {section="sub"; next}
        section == "sub" && /Node name:/ {print $3}
    ' <<< "$info" | sort -u | paste -sd, -)"
    if [[ "$publishers" != "$expected_publishers" ]] \
        || [[ "$subscribers" != "$expected_subscribers" ]]; then
        echo "错误: $topic 链路异常；发布者=[$publishers]，订阅者=[$subscribers]" >&2
        echo "期望发布者=[$expected_publishers]，期望订阅者=[$expected_subscribers]" >&2
        return 1
    fi
}

# Humble behavior_server creates one /cmd_vel publisher per loaded behavior,
# even though the selected first-deployment BT never invokes spin/back-up.
# Accept only the expected Nav2 publishers and reject stray test/teleop nodes.
check_cmd_vel_publishers() {
    local info publishers publisher
    if ! info="$(timeout --kill-after=1s 5s ros2 topic info \
        --no-daemon --spin-time 1 /cmd_vel --verbose)"; then
        echo "错误: 无法检查 /cmd_vel 发布者，拒绝解除运动锁" >&2
        return 1
    fi
    publishers="$(awk '
        /Subscription count:/ {exit}
        /Node name:/ {print $3}
    ' <<< "$info" | sort -u)"
    if [[ "$publishers" != *"velocity_smoother"* ]]; then
        echo "错误: /cmd_vel 缺少 velocity_smoother 发布者" >&2
        return 1
    fi
    while IFS= read -r publisher; do
        case "$publisher" in
            behavior_server|velocity_smoother) ;;
            *)
                echo "错误: /cmd_vel 出现非预期发布者 $publisher，拒绝解除运动锁" >&2
                return 1
                ;;
        esac
    done <<< "$publishers"
}

# The bridge ROS side intentionally uses Fast DDS. Use the same RMW for its
# parameter service because this Humble deployment showed cross-vendor service
# deserialization failures even though ordinary topics interoperate correctly.
BRIDGE_RMW=(env -u CYCLONEDDS_URI RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0)

check_bridge_available() {
    if ! timeout --kill-after=1s 5s "${BRIDGE_RMW[@]}" \
        ros2 param get --no-daemon --spin-time 1 \
        /g1_cmd_vel_bridge enable_motion >/dev/null; then
        echo "错误: 无法连接运动桥参数服务，拒绝解除运动锁" >&2
        return 1
    fi
}

# Every check below is read-only and independent. Running them concurrently
# removes repeated DDS discovery latency without weakening the arming gate.
CHECK_PIDS=()
CHECK_NAMES=()
start_check() {
    local name=$1
    shift
    "$@" &
    CHECK_PIDS+=("$!")
    CHECK_NAMES+=("$name")
}

if pgrep -f '/nav2_controller/controller_server' >/dev/null 2>&1; then
    ARM_MODE=navigation
    echo "检测到 Nav2：执行定位、规划、避障和运动桥完整检查。"
    for node in /amcl /controller_server /planner_server /bt_navigator \
        /velocity_smoother /collision_monitor; do
        start_check "$node" check_lifecycle_active "$node"
    done
    for topic in /scan /odom_2d; do
        start_check "$topic" check_fresh_topic "$topic"
    done
    start_check map_to_base_link check_map_tf
    start_check cmd_vel_collision check_topic_nodes /cmd_vel_collision \
        collision_monitor,pad_cmd_selector g1_cmd_vel_bridge
    start_check cmd_vel_selected check_topic_nodes /cmd_vel_selected \
        pad_cmd_selector collision_monitor
    start_check cmd_vel_publishers check_cmd_vel_publishers
else
    ARM_MODE=pad
    echo "未检测到 Nav2：按 Pad 独立手动模式检查同一个运动桥。"
    if ! pgrep -f 'pad_cmd_selector.py' >/dev/null 2>&1; then
        echo "错误: Pad命令选择节点未运行；请先执行 ./scripts/motion_bridge_real.sh" >&2
        exit 1
    fi
    start_check cmd_vel_collision check_topic_nodes /cmd_vel_collision \
        pad_cmd_selector g1_cmd_vel_bridge
    start_check cmd_vel_collision_data check_fresh_topic /cmd_vel_collision
fi
start_check motion_bridge check_bridge_available

CHECK_FAILED=false
for index in "${!CHECK_PIDS[@]}"; do
    if ! wait "${CHECK_PIDS[$index]}"; then
        echo "安全检查失败: ${CHECK_NAMES[$index]}" >&2
        CHECK_FAILED=true
    fi
done
unset CHECK_PIDS CHECK_NAMES
if [[ "$CHECK_FAILED" == true ]]; then
    exit 1
fi
unset CHECK_FAILED

if [[ "$ARM_MODE" == navigation ]]; then
    echo "即将解除G1导航/Pad共享运动锁；确认现场清空、原装手柄接管已验证且由操作员持有。"
else
    echo "即将解除G1 Pad手动运动锁；本模式无Nav2避障，请低速操作并由操作员持有原装手柄。"
fi
"${BRIDGE_RMW[@]}" ros2 param set --no-daemon --spin-time 1 \
    /g1_cmd_vel_bridge enable_motion true
"${BRIDGE_RMW[@]}" ros2 param get --no-daemon --spin-time 1 \
    /g1_cmd_vel_bridge enable_motion
