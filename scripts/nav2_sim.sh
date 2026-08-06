#!/usr/bin/env bash

# 清除 snap 环境变量，防止 GLIBC 冲突
unset SNAP SNAP_USER_COMMON SNAP_USER_DATA SNAP_COMMON SNAP_DATA SNAP_LIBRARY_PATH
unset GTK_PATH GTK_IM_MODULE_FILE GTK_EXE_PREFIX
unset GIO_MODULE_DIR GIO_LAUNCHED_DESKTOP_FILE
unset GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR
unset LOCPATH
unset VSCODE_NLS_CONFIG MXC_BIN_DIR
export XDG_DATA_DIRS=/usr/share/ubuntu:/usr/share/gnome:/usr/local/share/:/usr/share/:/var/lib/snapd/desktop

# 隔离外部 ROS 图 / Gazebo transport 串扰(当前环境存在另一个 ROS_DOMAIN_ID=0 的
# ROS 图在发布 /clock 和 /tf, 曾导致仿真时钟分裂成两个时间轴)
# 注意: 手动开终端操作本仿真(如 ros2 topic)时, 也需 export 相同的 ROS_DOMAIN_ID
export ROS_DOMAIN_ID=42
export GZ_PARTITION=lidar_nav2_sim

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
cd "$WORKSPACE_ROOT" || exit 1

# 仿真导航启动脚本
# 所有进程以后台方式启动，日志输出到 logs/ 目录

LOG_DIR="$WORKSPACE_ROOT/logs"
mkdir -p "$LOG_DIR"

# 清理旧进程
pkill -9 -f 'gz sim' 2>/dev/null
pkill -9 -f 'fast_lio' 2>/dev/null
pkill -9 -f 'lio_interface' 2>/dev/null
pkill -9 -f 'gui_teleop' 2>/dev/null
pkill -9 -f 'bt_navigator' 2>/dev/null
pkill -9 -f 'planner_server' 2>/dev/null
pkill -9 -f 'controller_server' 2>/dev/null
pkill -9 -f 'nav2_bringup' 2>/dev/null
pkill -9 -f 'map_server' 2>/dev/null
pkill -9 -f 'sensor_scan' 2>/dev/null
pkill -9 -f 'pointcloud_to_laserscan' 2>/dev/null
pkill -9 -f 'parameter_bridge' 2>/dev/null
pkill -9 -f 'robot_state_publisher' 2>/dev/null
pkill -9 -f 'rviz2' 2>/dev/null
sleep 1

echo "========================================="
echo "  启动仿真导航 (Nav Sim)"
echo "  日志目录: $LOG_DIR"
echo "========================================="

source install/setup.bash

# 1. GUI 遥控
echo "[1/7] 启动 GUI 遥控..."
ros2 run gui_teleop gui_teleop_node > "$LOG_DIR/gui_teleop.log" 2>&1 &
PID1=$!

# 2. FAST-LIO 里程计
echo "[2/7] 启动 FAST-LIO 里程计..."
ros2 launch fast_lio mapping.launch.py > "$LOG_DIR/fast_lio.log" 2>&1 &
PID2=$!

# 3. 里程计接口
echo "[3/7] 启动 lio_interface..."
ros2 launch lio_interface lio_interface_launch.py > "$LOG_DIR/lio_interface.log" 2>&1 &
PID3=$!

# 4. Gazebo 仿真环境
echo "[4/7] 启动 Gazebo 仿真..."
ros2 launch get_urdf get_urdf_launch.py > "$LOG_DIR/gazebo.log" 2>&1 &
PID4=$!

# 5. sensor_scan_generation
echo "[5/7] 启动 sensor_scan_generation..."
ros2 launch sensor_scan_generation sensor_scan_generation_launch.py > "$LOG_DIR/sensor_scan.log" 2>&1 &
PID5=$!

# 6. 3D->2D 点云转换
echo "[6/7] 启动 pointcloud_to_laserscan..."
ros2 launch me_nav2_bringup pointcloud_to_laserscan_launch.py > "$LOG_DIR/pointcloud2d.log" 2>&1 &
PID6=$!

# 7. Nav2 导航 (含重定位)
echo "[7/7] 启动 Nav2 导航..."
ros2 launch me_nav2_bringup my_nav2_launch.py > "$LOG_DIR/nav2.log" 2>&1 &
PID7=$!

echo ""
echo "========================================="
echo "  所有进程已启动"
echo "  PID: GUI=$PID1 FASTLIO=$PID2 LIO_IF=$PID3 GAZEBO=$PID4 SENSOR=$PID5 PCD2D=$PID6 NAV2=$PID7"
echo ""
echo "  查看日志: tail -f $LOG_DIR/*.log"
echo "  停止所有: pkill -f 'gz sim|fast_lio|lio_interface|gui_teleop|bt_navigator|planner_server|controller_server|parameter_bridge|robot_state_publisher|sensor_scan|pointcloud_to_laserscan|rviz2'"
echo "========================================="

wait
