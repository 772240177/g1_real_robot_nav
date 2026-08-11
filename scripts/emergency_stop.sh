#!/usr/bin/env bash
set -Eeuo pipefail
# G1 急停命令
# 用法: ./emergency_stop.sh        → 急停
#       ./emergency_stop.sh off    → 复位（不会自动恢复运动，需重新开门）

TOPIC="/emergency_stop"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# Make the command usable from a fresh terminal.
source "$SCRIPT_DIR/setup_g1_ros.sh" >/dev/null

publish_estop() {
  local value=$1
  # Repetition covers DDS discovery delay and transient packet loss.
  timeout --kill-after=1s 4s ros2 topic pub -r 20 --times 10 \
    "$TOPIC" std_msgs/msg/Bool "data: $value"
}

force_disarm() {
  timeout --kill-after=1s 4s env -u CYCLONEDDS_URI \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0 \
    ros2 param set /g1_cmd_vel_bridge enable_motion false
}

if [ "${1:-}" = "off" ]; then
  echo "急停复位 (运动授权不会自动恢复)"
  publish_estop false
  force_disarm
else
  echo "G1 急停!"
  ESTOP_OK=false
  DISARM_OK=false
  publish_estop true && ESTOP_OK=true
  force_disarm && DISARM_OK=true
  if [[ "$ESTOP_OK" != true && "$DISARM_OK" != true ]]; then
    echo "严重错误: ROS急停和撤销运动授权均未送达；立即使用物理手柄急停！" >&2
    exit 1
  fi
fi
