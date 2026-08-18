#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
cd "$WORKSPACE_ROOT" || exit 1

# 与建图节点使用完全相同的 ROS/CycloneDDS 环境。
source "$SCRIPT_DIR/setup_g1_ros.sh"

mkdir -p "$WORKSPACE_ROOT/src/me_nav2_bringup/map/map1"
MAP_DIR="$WORKSPACE_ROOT/src/me_nav2_bringup/map/map1"
if [[ -e "$MAP_DIR/test_map.yaml" || -e "$MAP_DIR/test_map.pgm" ]]; then
  BACKUP_DIR="$MAP_DIR/backup_$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$BACKUP_DIR"
  cp -a "$MAP_DIR"/test_map.yaml "$MAP_DIR"/test_map.pgm "$BACKUP_DIR"/ 2>/dev/null || true
  echo "旧地图已备份到: $BACKUP_DIR"
fi
ros2 run nav2_map_server map_saver_cli -t /map \
  -f "$MAP_DIR/test_map"
