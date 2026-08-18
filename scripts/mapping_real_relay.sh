#!/usr/bin/env bash
set -e
PIDS=()

cleanup_children() {
    if ((${#PIDS[@]})); then
        kill "${PIDS[@]}" 2>/dev/null || true
        wait "${PIDS[@]}" 2>/dev/null || true
    fi
}
trap cleanup_children EXIT INT TERM
# ============================================================
# G1 实机建图 (简化版, 不冲突 G1 内置导航)
#
# 数据流:
#   G1雷达 → FAST-LIO → 水平化点云投影 → slam_toolbox → /map
#
# TF 树 (全部使用非冲突帧名):
#   camera_init ──→ body             (FAST-LIO 原始 6DoF TF)
#   odom_2d ──→ camera_init          (倒装 Rx(pi) 固定校正)
#   odom_2d ──→ base_link            (pc2_to_scan 发布, 仅 x/y/yaw)
#   map ──→ odom_2d                  (slam_toolbox 发布)
# ============================================================

# === 清理 ===
echo "[0] 清理旧建图进程..."
for p in $(ps aux | grep -E "fast_lio|fastlio|rviz2|slam_toolbox|pc2_to_scan|pointcloud_to_laserscan|static_transform|scan_besteffort" | grep -v grep | grep -v mapping_real | awk '{print $2}'); do
    kill -9 $p 2>/dev/null || true
done
sleep 2
# 不在数据已经连通后删除 DDS 共享内存；如确需清理，应在启动 daemon 和建图前完成。

# === 环境 ===
cd "$HOME/Lidar_nav2_ws"
source "$(dirname "$0")/setup_g1_ros.sh"
mkdir -p logs

# FAST-LIO 必须同时收到点云和 IMU。只检查点云会导致节点启动后一直没有里程计。
echo "[preflight] 等待 G1 点云和 IMU（DDS 首次发现可能需要几十秒）..."
if ! timeout --kill-after=2s 45s ros2 topic echo /utlidar/cloud_livox_mid360 --once --no-arr >/dev/null 2>&1; then
    echo "错误: 45 秒内未收到 /utlidar/cloud_livox_mid360"
    exit 1
fi
if ! timeout --kill-after=2s 45s ros2 topic echo /utlidar/imu_livox_mid360 --once --no-arr >/dev/null 2>&1; then
    echo "错误: 点云正常，但 45 秒内未收到 /utlidar/imu_livox_mid360"
    echo "FAST-LIO 需要雷达 IMU；请先恢复 G1 端 IMU 发布再重新运行。"
    exit 1
fi
echo "[preflight] 点云和 IMU 均正常。"

# === 1. FAST-LIO 里程计（节点内部过滤 G1 单点占位帧） ===
echo "[1] FAST-LIO..."
# nav2_new.rviz 已同时显示 3D 点云和 2D 地图；避免再启动一份 RViz 占用约 2 GB 内存。
ros2 launch fast_lio mapping.launch.py config_file:=mid360_relay.yaml rviz:=false > logs/fast_lio.log 2>&1 &
PIDS+=("$!")
sleep 10
if ! grep -q 'normalized=1 synthetic=0' logs/fast_lio.log; then
    echo "错误: FAST-LIO 未确认使用真实逐点时间，拒绝继续建图" >&2
    echo "请检查 logs/fast_lio.log 中的 PointXYZIRT/span_ms 输出" >&2
    exit 1
fi

# === 2. 3D点云 → 重力水平的2D激光扫描 + 平面base_link TF ===
echo "[2] 水平化投影: /cloud_registered_body + /Odometry → /scan..."
# 覆盖桌面/椅面等低于雷达的障碍，同时保持在地面之上。
python3 "$(dirname "$0")/pc2_to_scan.py" \
    --ros-args \
    -p cloud_topic:=/cloud_registered_body \
    -p cloud_in_body_frame:=true \
    -p odom_topic:=/Odometry \
    -p world_frame:=camera_init \
    -p corrected_world_frame:=odom_2d \
    -p target_frame:=base_link \
    -p upside_down_mount:=true \
    -p min_height:=-1.10 \
    -p max_height:=0.30 \
    -p angle_increment:=0.0087 \
    -p range_min:=0.30 \
    -p range_max:=30.0 \
    -p self_filter_enabled:=true \
    -p self_min_x:=-0.35 \
    -p self_max_x:=0.40 \
    -p self_min_y:=-0.38 \
    -p self_max_y:=0.38 \
    -p ground_filter_enabled:=true \
    -p ground_max_height:=-1.07 \
    -p min_cluster_beams:=3 \
    -p cluster_distance_tolerance:=0.20 \
    > logs/pointcloud2d.log 2>&1 &
PIDS+=("$!")
sleep 2

# === 3. slam_toolbox ===
echo "[3] slam_toolbox → /map..."
ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:=src/me_nav2_bringup/config/slam_toolbox_params.yaml \
    > logs/slam_toolbox.log 2>&1 &
PIDS+=("$!")
sleep 3

echo ""
echo "========================================="
echo "  建图流程已启动！"
echo "  TF: map → odom_2d → camera_init/body，odom_2d → base_link"
echo "  Scan: /cloud_registered_body → 水平化 → /scan → slam_toolbox → /map"
echo ""
echo "  打开 RViz 查看 2D 地图:"
echo "    rviz2 -d install/gld_robot_description/share/gld_robot_description/rviz/nav2_new.rviz"
echo ""
echo "  用遥控器带 G1 走一圈，然后:"
echo "    保存2D: ./scripts/save_map.sh"
echo "    保存3D: ./scripts/save_pcd.sh"
echo "========================================="

# 任一核心子进程退出都视为整条链故障，立即清理其他节点，避免只剩下
# slam_toolbox/RViz 显示一张静止旧地图却看起来像“卡死”。
set +e
wait -n "${PIDS[@]}"
STATUS=$?
echo "建图子进程已退出（状态 $STATUS），正在停止整条建图链。" >&2
exit "$STATUS"
