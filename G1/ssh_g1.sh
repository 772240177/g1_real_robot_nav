#!/usr/bin/env bash
# ============================================================
# G1 点云数据接收脚本
# 用法:
#   1. 先 SSH 到 G1 启动雷达驱动:  ssh unitree@192.168.123.164
#   2. 本地运行此脚本验证数据:     ./G1/ssh_g1.sh
# ============================================================

# 清理 DDS 共享内存缓存（防止跨版本数据残留）
rm -rf /dev/shm/fastrtps_* 2>/dev/null

# 加载环境
. ~/setup_nav2.sh

# 重启 ROS 2 daemon（确保 DDS 发现干净）
ros2 daemon stop 2>/dev/null
ros2 daemon start

echo "========================================"
echo "  检查 G1 点云话题..."
echo "========================================"

# 先列出所有话题确认连通性
echo ""
echo "[1] 发现的话题:"
ros2 topic list 2>/dev/null

echo ""
echo "[2] /utlidar/cloud_livox_mid360 发布频率:"
ros2 topic hz /utlidar/cloud_livox_mid360 2>&1 &

# 等待 5 秒采样
sleep 5
kill %1 2>/dev/null

echo ""
echo "[3] 首帧点云数据:"
ros2 topic echo /utlidar/cloud_livox_mid360 --once 2>/dev/null | head -30

echo ""
echo "========================================"
echo "  如果上面有数据输出 → 点云接收正常!"
echo "  如果只有 /parameter_events, /rosout  → G1 端雷达未启动或网络不通"
echo "========================================"
