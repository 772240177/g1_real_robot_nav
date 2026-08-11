#!/usr/bin/env bash
# ============================================================
# G1 实机建图 (纯感知, 遥控器控制行走)
# 数据流: G1雷达→FAST-LIO→slam_toolbox→2D地图 + FAST-LIO→3D PCD
# ============================================================

unset SNAP SNAP_USER_COMMON SNAP_USER_DATA SNAP_COMMON SNAP_DATA SNAP_LIBRARY_PATH
unset GTK_PATH GTK_IM_MODULE_FILE GTK_EXE_PREFIX GIO_MODULE_DIR GIO_LAUNCHED_DESKTOP_FILE
unset GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR LOCPATH VSCODE_NLS_CONFIG MXC_BIN_DIR
export XDG_DATA_DIRS=/usr/share/ubuntu:/usr/share/gnome:/usr/local/share/:/usr/share/:/var/lib/snapd/desktop
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml
export ROS_DOMAIN_ID=0

cd "$(dirname -- "$(dirname -- "${BASH_SOURCE[0]}")")" || exit 1
LOG_DIR="logs"; mkdir -p "$LOG_DIR"

pkill -9 -f 'fast_lio\|slam_toolbox\|sensor_scan\|pointcloud_to_laserscan\|gld_robot\|odom_tf_broadcaster' 2>/dev/null
sleep 1

echo "========================================="
echo "  G1 实机建图 (遥控器控制行走)"
echo "========================================="
source install/setup.bash

# 1. FAST-LIO 里程计+3D点云
echo "[1/4] FAST-LIO..."
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml > "$LOG_DIR/fast_lio.log" 2>&1 &
PID1=$!

# 2. URDF (极简 URDF (base_link)) + 动态 odom→base_link
echo "[2/4] URDF + odom TF..."
ros2 launch gld_robot_description gld_robot_description_launch.py > "$LOG_DIR/robot_desc.log" 2>&1 &
PID2=$!

ros2 run me_nav2_bringup odom_tf_broadcaster.py > "$LOG_DIR/odom_tf.log" 2>&1 &
PID2b=$!

# 3. 3D点云→2D laser scan
echo "[3/4] sensor_scan..."
ros2 launch sensor_scan_generation sensor_scan_generation_launch.py > "$LOG_DIR/sensor_scan.log" 2>&1 &
PID3=$!

# 4. SLAM (2D栅格地图)
echo "[4/4] slam_toolbox → /clean_map..."
ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:=src/me_nav2_bringup/config/slam_toolbox_params.yaml \
    map_topic:=/clean_map \
    > "$LOG_DIR/slam_toolbox.log" 2>&1 &
PID4=$!

echo ""
echo "========================================="
echo "  用遥控器带 G1 走一圈，然后保存地图:"
echo "    2D: ./save_map.sh"
echo "    3D: ./save_pcd.sh"
echo "========================================="
wait
