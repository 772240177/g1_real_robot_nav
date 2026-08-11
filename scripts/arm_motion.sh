#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_g1_ros.sh" >/dev/null

for node in /amcl /controller_server /planner_server /bt_navigator \
    /velocity_smoother /collision_monitor; do
    if ! timeout --kill-after=1s 4s ros2 lifecycle get "$node" 2>/dev/null \
        | grep -q '^active '; then
        echo "错误: $node 未处于 active，拒绝解除运动锁" >&2
        exit 1
    fi
done

for topic in /scan /odom_2d; do
    if ! timeout --kill-after=1s 4s ros2 topic echo "$topic" --once --no-arr \
        >/dev/null 2>&1; then
        echo "错误: $topic 没有新数据，拒绝解除运动锁" >&2
        exit 1
    fi
done

TF_OUTPUT="$(timeout --signal=INT --kill-after=1s 5s \
    ros2 run tf2_ros tf2_echo map base_link 2>&1 || true)"
if ! grep -q '^Translation:' <<< "$TF_OUTPUT"; then
    echo "错误: map -> base_link 尚未建立；请先在 RViz 设置 2D Pose Estimate" >&2
    exit 1
fi
unset TF_OUTPUT

require_topic_counts() {
    local topic=$1
    local publishers=$2
    local subscribers=$3
    local info
    if ! info="$(timeout --kill-after=1s 4s ros2 topic info "$topic" 2>/dev/null)" \
        || [[ "$info" != *"Publisher count: $publishers"* ]] \
        || [[ "$info" != *"Subscription count: $subscribers"* ]]; then
        echo "错误: $topic 需要 $publishers 个发布者/$subscribers 个订阅者，拒绝解除运动锁" >&2
        [[ -n "${info:-}" ]] && echo "$info" >&2
        exit 1
    fi
}

require_topic_counts /cmd_vel_collision 1 1
require_topic_counts /cmd_vel_safe 1 1
# A forgotten ros2 topic pub process on the high-priority input would take over
# immediately after arming.  Start it deliberately only after the bridge is armed.
require_topic_counts /teleop_cmd_vel 0 1

# Humble behavior_server creates one /cmd_vel publisher per loaded behavior,
# even though the selected first-deployment BT never invokes spin/back-up.
# Accept only the expected Nav2 publishers and reject stray test/teleop nodes.
CMD_VEL_INFO="$(timeout --kill-after=1s 4s ros2 topic info /cmd_vel --verbose)"
CMD_VEL_PUBLISHERS="$(awk '
    /Subscription count:/ {exit}
    /Node name:/ {print $3}
' <<< "$CMD_VEL_INFO" | sort -u)"
if [[ "$CMD_VEL_PUBLISHERS" != *"velocity_smoother"* ]]; then
    echo "错误: /cmd_vel 缺少 velocity_smoother 发布者" >&2
    exit 1
fi
while IFS= read -r publisher; do
    case "$publisher" in
        behavior_server|velocity_smoother) ;;
        *)
            echo "错误: /cmd_vel 出现非预期发布者 $publisher，拒绝解除运动锁" >&2
            exit 1
            ;;
    esac
done <<< "$CMD_VEL_PUBLISHERS"
unset CMD_VEL_INFO CMD_VEL_PUBLISHERS

# The bridge ROS side intentionally uses Fast DDS. Use the same RMW for its
# parameter service because this Humble deployment showed cross-vendor service
# deserialization failures even though ordinary topics interoperate correctly.
BRIDGE_RMW=(env -u CYCLONEDDS_URI RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0)

if ! timeout --kill-after=1s 5s "${BRIDGE_RMW[@]}" \
    ros2 param get /g1_cmd_vel_bridge enable_motion >/dev/null; then
    echo "错误: 无法连接运动桥参数服务，拒绝解除运动锁" >&2
    exit 1
fi

echo "即将解除G1运动锁；确认现场清空、物理手柄急停在手。"
"${BRIDGE_RMW[@]}" ros2 param set /g1_cmd_vel_bridge enable_motion true
"${BRIDGE_RMW[@]}" ros2 param get /g1_cmd_vel_bridge enable_motion
