#!/usr/bin/env bash

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
cd "$WORKSPACE_ROOT" || exit 1

# 与建图节点使用完全相同的 ROS/CycloneDDS 环境。
source "$SCRIPT_DIR/setup_g1_ros.sh"

mkdir -p "$WORKSPACE_ROOT/src/me_nav2_bringup/map/map1"
ros2 run nav2_map_server map_saver_cli -t /map \
  -f "$WORKSPACE_ROOT/src/me_nav2_bringup/map/map1/test_map"
