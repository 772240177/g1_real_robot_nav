#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
cd "$WORKSPACE_ROOT" || exit 1

# 必须与 FAST-LIO 使用同一个 RMW/CycloneDDS 配置。仅设置 Domain ID 会让
# ros2 CLI 落回默认 DDS，实现间的服务请求可能到达但响应收不到。
source "$SCRIPT_DIR/setup_g1_ros.sh"

PCD_PATH="$WORKSPACE_ROOT/test.pcd"
BEFORE_SIGNATURE="$(stat -c '%Y:%s' "$PCD_PATH" 2>/dev/null || true)"

if timeout 60 ros2 service call /map_save std_srvs/srv/Trigger; then
    CALL_STATUS=0
else
    CALL_STATUS=$?
fi

AFTER_SIGNATURE="$(stat -c '%Y:%s' "$PCD_PATH" 2>/dev/null || true)"
if [[ -s "$PCD_PATH" && "$AFTER_SIGNATURE" != "$BEFORE_SIGNATURE" ]]; then
    MAP_DIR="$WORKSPACE_ROOT/src/me_nav2_bringup/map/map1"
    mkdir -p "$MAP_DIR"
    if [[ -e "$MAP_DIR/test.pcd" ]]; then
        BACKUP_DIR="$MAP_DIR/backup_$(date +%Y%m%d_%H%M%S)"
        mkdir -p "$BACKUP_DIR"
        cp -a "$MAP_DIR/test.pcd" "$BACKUP_DIR/"
        echo "旧3D地图已备份到: $BACKUP_DIR"
    fi
    cp -a "$PCD_PATH" "$MAP_DIR/test.pcd"
    echo "3D PCD 已保存: $MAP_DIR/test.pcd ($(du -h "$MAP_DIR/test.pcd" | awk '{print $1}'))"
    exit 0
fi

if [[ $CALL_STATUS -eq 124 ]]; then
    echo "错误: /map_save 在 60 秒内没有返回，且 PCD 文件没有更新。" >&2
else
    echo "错误: /map_save 未生成新的 PCD 文件（退出码 $CALL_STATUS）。" >&2
fi
exit 1
