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

LOG_DIR="$WORKSPACE_ROOT/logs"
mkdir -p "$LOG_DIR"

source install/setup.bash

# 删除后台 Gazebo 进程
pkill -9 -f 'gz sim' 2>/dev/null
pkill -9 -f 'fast_lio' 2>/dev/null
sleep 1

echo "========================================="
echo "  启动 3D SLAM (RUN.sh)"
echo "  日志目录: $LOG_DIR"
echo "========================================="

# Gazebo 仿真环境
echo "[1/6] 启动 Gazebo..."
ros2 launch get_urdf get_urdf_launch.py > "$LOG_DIR/gazebo.log" 2>&1 &
PID1=$!

# FAST-LIO 里程计
echo "[2/6] 启动 FAST-LIO..."
ros2 launch fast_lio mapping.launch.py use_sim_time:=true > "$LOG_DIR/fast_lio.log" 2>&1 &
PID2=$!

# lio_interface
echo "[3/6] 启动 lio_interface..."
ros2 launch lio_interface lio_interface_launch.py > "$LOG_DIR/lio_interface.log" 2>&1 &
PID3=$!

# sensor_scan_generation
echo "[4/6] 启动 sensor_scan_generation..."
ros2 launch sensor_scan_generation sensor_scan_generation_launch.py > "$LOG_DIR/sensor_scan.log" 2>&1 &
PID4=$!

# 3D->2D 点云
echo "[5/6] 启动 pointcloud_to_laserscan..."
ros2 launch me_nav2_bringup pointcloud_to_laserscan_launch.py > "$LOG_DIR/pointcloud2d.log" 2>&1 &
PID5=$!

# small_gicp_relocalization (可选)
echo "[6/6] 启动 small_gicp_relocalization..."
ros2 launch small_gicp_relocalization small_gicp_relocalization_launch.py > "$LOG_DIR/reloc.log" 2>&1 &
PID6=$!

echo ""
echo "========================================="
echo "  所有进程已启动"
echo "  PID: GAZEBO=$PID1 FASTLIO=$PID2 LIO_IF=$PID3 SENSOR=$PID4 PCD2D=$PID5 RELOC=$PID6"
echo "  查看日志: tail -f $LOG_DIR/*.log"
echo "========================================="

wait
