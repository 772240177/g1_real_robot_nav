#!/usr/bin/env bash
set -Eeuo pipefail

# Start the one persistent G1 motion bridge shared by Pad and Nav2.
# Nav2 may be started or stopped independently while this script keeps running.
# Motion remains disarmed until /emergency_stop data=false or arm_motion.sh.
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
LOG_DIR="$WORKSPACE_ROOT/logs"
PIDS=()

cleanup() {
    local status=$?
    trap - EXIT INT TERM
    for pid in "${PIDS[@]}"; do
        kill -INT -- "-$pid" 2>/dev/null || true
    done
    sleep 1
    for pid in "${PIDS[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
    exit "$status"
}
trap cleanup EXIT INT TERM

cd "$WORKSPACE_ROOT"
source "$SCRIPT_DIR/setup_g1_ros.sh"
G1_INTERFACE="$G1_NETWORK_INTERFACE"
mkdir -p "$LOG_DIR"

if pgrep -x g1_cmd_vel_brid >/dev/null 2>&1; then
    echo "错误: G1运动桥已经运行，请勿重复启动。" >&2
    exit 1
fi
if pgrep -f 'app_nav_gateway.py' >/dev/null 2>&1; then
    echo "错误: App导航网关已经运行，请先关闭旧进程。" >&2
    exit 1
fi
if [[ "$(ip route get "$G1_IP" 2>/dev/null)" != *"dev $G1_INTERFACE"* ]]; then
    echo "错误: 到 G1($G1_IP) 的路由没有经过 $G1_INTERFACE" >&2
    exit 1
fi

echo "[1/3] Pad低速选择节点..."
setsid --wait ros2 run me_nav2_bringup pad_cmd_selector.py \
    > "$LOG_DIR/pad_cmd_selector.log" 2>&1 &
PIDS+=("$!")

echo "[2/3] App目标点/Nav2 Action网关..."
setsid --wait ros2 run me_nav2_bringup app_nav_gateway.py \
    > "$LOG_DIR/app_nav_gateway.log" 2>&1 &
PIDS+=("$!")

echo "[3/3] G1共享运动桥（DISARMED）..."
setsid --wait env -u CYCLONEDDS_URI RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0 \
    ros2 launch g1_cmd_vel_bridge g1_cmd_vel_bridge_sdk2_nav.launch.py \
    network_interface:="$G1_INTERFACE" \
    > "$LOG_DIR/g1_bridge.log" 2>&1 &
PIDS+=("$!")

BRIDGE_READY=false
for _ in {1..20}; do
    output="$(timeout --kill-after=1s 5s env -u CYCLONEDDS_URI \
        RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0 \
        ros2 param get --no-daemon --spin-time 1 \
        /g1_cmd_vel_bridge enable_motion 2>/dev/null || true)"
    if grep -Fxq 'Boolean value is: False' <<< "$output"; then
        BRIDGE_READY=true
        break
    fi
    sleep 0.5
done
if [[ "$BRIDGE_READY" != true ]]; then
    echo "错误: 共享运动桥未以 enable_motion=false 启动，请检查 logs/g1_bridge.log" >&2
    exit 1
fi
if ! kill -0 "${PIDS[0]}" 2>/dev/null; then
    echo "错误: Pad命令选择节点启动失败，请检查 logs/pad_cmd_selector.log" >&2
    exit 1
fi
if ! kill -0 "${PIDS[1]}" 2>/dev/null; then
    echo "错误: App导航网关启动失败，请检查 logs/app_nav_gateway.log" >&2
    exit 1
fi

cat <<EOF

Pad/Nav2共享运动桥已启动，当前运动授权关闭。
前端连接WebBridge后调用 /emergency_stop {data:false} 完成检查并开启。
关闭授权：/emergency_stop {data:true}
现在可直接使用Pad；需要导航时另开终端运行 ./scripts/nav2_real.sh。
停止Nav2不会停止本运动桥。Pad限速和300ms断流归零始终有效。
App导航入口：/app/goal_pose；状态：/app/navigation_status。
EOF

set +e
EXITED_PID=''
wait -n -p EXITED_PID "${PIDS[@]}"
STATUS=$?
echo "共享链路子进程 $EXITED_PID 退出（状态 $STATUS），正在关闭整条App/运动入口。" >&2
exit "$STATUS"
