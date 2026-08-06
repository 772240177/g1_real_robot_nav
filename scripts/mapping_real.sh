#!/usr/bin/env bash

# 清除 snap 环境变量，防止 GLIBC 冲突
unset SNAP SNAP_USER_COMMON SNAP_USER_DATA SNAP_COMMON SNAP_DATA SNAP_LIBRARY_PATH
unset GTK_PATH GTK_IM_MODULE_FILE GTK_EXE_PREFIX
unset GIO_MODULE_DIR GIO_LAUNCHED_DESKTOP_FILE
unset GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR
unset LOCPATH
unset VSCODE_NLS_CONFIG MXC_BIN_DIR
export XDG_DATA_DIRS=/usr/share/ubuntu:/usr/share/gnome:/usr/local/share/:/usr/share/:/var/lib/snapd/desktop

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
cd "$WORKSPACE_ROOT" || exit 1

# 实机建图启动脚本
# 所有进程以后台方式启动，日志输出到 logs/ 目录

LOG_DIR="$WORKSPACE_ROOT/logs"
mkdir -p "$LOG_DIR"

# 清理旧进程
pkill -9 -f 'livox_ros_driver' 2>/dev/null
pkill -9 -f 'fast_lio' 2>/dev/null
pkill -9 -f 'lio_interface' 2>/dev/null
pkill -9 -f 'slam_toolbox' 2>/dev/null
pkill -9 -f 'sensor_scan' 2>/dev/null
pkill -9 -f 'pointcloud_to_laserscan' 2>/dev/null
sleep 1

echo "========================================="
echo "  启动实机建图 (Mapping Real)"
echo "  日志目录: $LOG_DIR"
echo "========================================="

source install/setup.bash

# 1. Livox LiDAR 驱动
echo "[1/6] 启动 Livox LiDAR 驱动..."
ros2 launch livox_ros_driver2 fast_lio_msg_MID360_launch.py > "$LOG_DIR/livox_driver.log" 2>&1 &
PID1=$!

# 2. FAST-LIO 里程计
echo "[2/6] 启动 FAST-LIO 里程计..."
ros2 launch fast_lio mapping.launch.py > "$LOG_DIR/fast_lio.log" 2>&1 &
PID2=$!

# 3. 里程计接口
echo "[3/6] 启动 lio_interface..."
ros2 launch lio_interface fastlio_lio_interface_launch.py > "$LOG_DIR/lio_interface.log" 2>&1 &
PID3=$!

# 4. 机器人描述 (URDF)
echo "[4/6] 启动机器人描述..."
ros2 launch gld_robot_description gld_robot_description_launch.py > "$LOG_DIR/robot_desc.log" 2>&1 &
PID4=$!

# 5. sensor_scan_generation + pointcloud_to_laserscan
echo "[5/6] 启动 sensor_scan_generation..."
ros2 launch sensor_scan_generation sensor_scan_generation_launch.py > "$LOG_DIR/sensor_scan.log" 2>&1 &
PID5=$!

echo "[5b/6] 启动 pointcloud_to_laserscan..."
ros2 launch me_nav2_bringup pointcloud_to_laserscan_launch.py > "$LOG_DIR/pointcloud2d.log" 2>&1 &
PID5b=$!

# 6. SLAM Toolbox 建图
echo "[6/6] 启动 SLAM Toolbox..."
ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:=${WORKSPACE_ROOT}/src/me_nav2_bringup/config/slam_toolbox_params.yaml \
    > "$LOG_DIR/slam_toolbox.log" 2>&1 &
PID6=$!

echo ""
echo "========================================="
echo "  所有进程已启动"
echo "  PID: DRIVER=$PID1 FASTLIO=$PID2 LIO_IF=$PID3 URDF=$PID4 SENSOR=$PID5 PCD2D=$PID5b SLAM=$PID6"
echo ""
echo "  查看日志: tail -f $LOG_DIR/*.log"
echo "  停止所有: pkill -f 'livox_ros_driver|fast_lio|lidar_interface|gld_robot|slam_toolbox|sensor_scan|pointcloud_to_laserscan'"
echo "========================================="

wait
