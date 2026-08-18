#!/usr/bin/env bash
set -Eeo pipefail

# Stop the shared ROS motion bridge without touching the G1 native handheld.
# This is the destructive process-stop path; normal App stop uses disarm_motion.sh.
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"

if (( $# != 0 )); then
    echo "用法: $0（关闭后不支持服务复位；恢复必须重启 motion_bridge_real.sh）" >&2
    exit 2
fi

source /opt/ros/humble/setup.bash
source "$WORKSPACE_ROOT/install/setup.bash"
set -u

BRIDGE_RMW=(env -u CYCLONEDDS_URI RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0)
# Linux task names are limited to 15 bytes; use the exact truncated executable
# name instead of a broad command-line regex that could match an operator shell.
BRIDGE_COMM='g1_cmd_vel_brid'

if ! pgrep -x "$BRIDGE_COMM" >/dev/null 2>&1; then
    echo "共享运动桥已经关闭；原装手柄未被修改。"
    exit 0
fi

echo "正在关闭 G1 共享运动桥（不操作原装手柄）..."

# Best effort: revoke authorization before terminating the process so an armed
# bridge sends its normal SDK stop request first. Process termination below is
# the authoritative boundary even if the parameter service is unavailable.
timeout --kill-after=1s 5s "${BRIDGE_RMW[@]}" \
    ros2 param set --no-daemon --spin-time 1 \
    /g1_cmd_vel_bridge enable_motion false >/dev/null 2>&1 || true

pkill -INT -x "$BRIDGE_COMM" 2>/dev/null || true

deadline=$((SECONDS + 5))
while (( SECONDS < deadline )); do
    if ! pgrep -x "$BRIDGE_COMM" >/dev/null 2>&1; then
        echo "共享运动桥已关闭；原装手柄保持独立。"
        echo "如需恢复ROS运动，必须重新运行 ./scripts/motion_bridge_real.sh。"
        exit 0
    fi
    sleep 0.2
done

pkill -TERM -x "$BRIDGE_COMM" 2>/dev/null || true
sleep 1

if pgrep -x "$BRIDGE_COMM" >/dev/null 2>&1; then
    echo "严重错误: 共享运动桥未能关闭；请立即按G1现场规程用原装手柄接管！" >&2
    exit 1
fi

echo "共享运动桥已关闭；原装手柄保持独立。"
echo "如需恢复ROS运动，必须重新运行 ./scripts/motion_bridge_real.sh。"
