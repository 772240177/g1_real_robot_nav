#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_g1_ros.sh" >/dev/null

BRIDGE_RMW=(env -u CYCLONEDDS_URI RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=0)
"${BRIDGE_RMW[@]}" ros2 param set --no-daemon --spin-time 1 \
    /g1_cmd_vel_bridge enable_motion false
"${BRIDGE_RMW[@]}" ros2 param get --no-daemon --spin-time 1 \
    /g1_cmd_vel_bridge enable_motion
