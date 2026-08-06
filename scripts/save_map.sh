#!/usr/bin/env bash

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
cd "$WORKSPACE_ROOT" || exit 1

# 必须和 mapping_sim.sh 同一个 domain，否则找不到 /map 话题
export ROS_DOMAIN_ID=42

ros2 run nav2_map_server map_saver_cli -f "$WORKSPACE_ROOT/src/me_nav2_bringup/map/test_map"
