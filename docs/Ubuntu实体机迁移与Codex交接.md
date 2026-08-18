# G1 导航工作区迁移到 Ubuntu 实体机

> 更新时间：2026-08-12
> 目标：通过 U 盘把当前虚拟机中的真机导航工作区完整迁移到 Ubuntu 笔记本，并连接 G1。
> 当前验证平台：Ubuntu 22.04、ROS 2 Humble、x86_64。
> 安全原则：完成传感器、TF、AMCL 和代价地图验收前，绝不执行 `arm_motion.sh`。

## 1. 给下一个 Codex 的项目摘要

工作区固定放在：

```text
~/Lidar_nav2_ws
```

当前 Git 状态：

```text
branch: real_robot
base commit: 0503d35 真机导航链路与G1运动桥安全适配
remote: https://github.com/772240177/g1_navi_jazzy_sim.git
```

迁移时存在尚未提交的真机修改，因此不能只在新机器执行 `git clone`。必须复制当前工作目录，
或者先在旧机器提交并推送。本文采用 U 盘复制当前工作目录。

当前主要数据和路径：

| 内容 | 路径 |
|---|---|
| 真机导航入口 | `scripts/nav2_real.sh` |
| 真机建图入口 | `scripts/mapping_real_relay.sh` |
| DDS/ROS 环境 | `scripts/setup_g1_ros.sh` |
| 3D 点云转 2D Scan/里程计 TF | `scripts/pc2_to_scan.py` |
| FAST-LIO 参数 | `src/localization/FAST_LIO/config/mid360_relay.yaml` |
| Nav2 参数 | `src/me_nav2_bringup/config/nav2_params.yaml` |
| Nav2 launch | `src/me_nav2_bringup/launch/my_nav2_launch.py` |
| G1 运动桥 | `src/G1/g1_cmd_vel_bridge` |
| Unitree SDK2 | `src/G1/unitree_sdk2`，提交 `21d0a3b2c46ee48c8fdf2783becb6be3beb0a59b` |
| 简化导航 URDF | `src/gld_robot_description/model/gld_robot_description.urdf` |
| RViz 配置 | `src/gld_robot_description/rviz/nav2_new.rviz` |
| 2D 先验地图 | `src/me_nav2_bringup/map/map1/test_map.yaml` |
| 3D 先验地图 | `src/me_nav2_bringup/map/map1/test.pcd` |

`test.pcd` 大约 84 MB，并被顶层 `.gitignore` 忽略；只用 Git 克隆不会得到它。Unitree SDK2
还是一个嵌套 Git 仓库，顶层仓库没有完整可用的 `.gitmodules` 映射。因此 U 盘迁移必须保留
整个 `src/G1/unitree_sdk2` 目录。

当前真机数据流：

```text
G1 /utlidar/cloud_livox_mid360 + /utlidar/imu_livox_mid360
  -> FAST-LIO
  -> /cloud_registered + /Odometry
  -> scripts/pc2_to_scan.py
  -> /scan + /odom_2d + TF odom_2d -> base_link
  -> AMCL 发布 TF map -> odom_2d
  -> Nav2
  -> /cmd_vel_nav
  -> collision_monitor
  -> /cmd_vel_collision
  -> g1_cmd_vel_bridge（默认 DISARMED）
  -> Unitree SDK2
```

G1 原装手柄不接入 ROS 速度话题，也不经过 `twist_mux`。手柄与 SDK2 导航命令的最终优先级
由机器人机载控制器决定；ROS 侧的急停操作是先尽力撤销 `enable_motion`，随后关闭 bridge
进程，从而切断导航命令出口，而不向原装手柄注入速度指令。恢复必须重启导航链。

正确的导航 TF 主链是：

```text
map -> odom_2d -> base_link -> 固定 URDF 子坐标系
```

雷达倒装在 G1 头部，机器人/雷达高度约 1.3 m。倒装修正和二维投影由
`scripts/pc2_to_scan.py` 完成，不能再额外发布一条冲突的 `odom_2d -> base_link`。

已知运动约束：机器人通常低于约 0.2 m/s 不起步；Nav2 正常速度设为 0.2 m/s，运动桥
最终平移上限为 0.3 m/s，角速度上限为 0.2 rad/s。运动桥必须以
`enable_motion=false` 启动。

## 2. 新笔记本系统要求

先确认系统，不要在错误 ROS 版本上继续：

```bash
lsb_release -a
uname -m
printenv ROS_DISTRO
```

期望：

```text
Ubuntu 22.04.x LTS
x86_64
ROS_DISTRO=humble
```

如果新笔记本是 Ubuntu 24.04 + ROS 2 Jazzy，不建议直接使用当前真机链。当前项目、G1 话题
兼容性和 Nav2 参数均按 Humble 验证，应优先安装 Ubuntu 22.04 + Humble，避免再次引入
Foxy/Humble/Jazzy 跨版本 DDS 与消息类型问题。

建议的实体机网络结构：

```text
Wi-Fi：访问互联网，使用 DHCP 和默认路由
有线网卡：只连接 G1，静态 192.168.123.101/24，不设置网关和 DNS
```

这比 VMware 双虚拟网卡稳定，且不会让 G1 网络抢走互联网默认路由。

## 3. 在旧虚拟机制作 U 盘迁移包

### 3.1 确认 U 盘挂载点

插入 U 盘后执行：

```bash
lsblk -f
```

通常挂载在 `/media/$USER/卷标`。以下把实际路径写入 `USB_MOUNT`，示例：

```bash
export USB_MOUNT="/media/$USER/G1_TRANSFER"
test -d "$USB_MOUNT" && test -w "$USB_MOUNT"
```

### 3.2 记录当前状态

```bash
cd ~/Lidar_nav2_ws
git branch --show-current
git status --short | tee "$USB_MOUNT/old_workspace_git_status.txt"
git log -1 --oneline | tee "$USB_MOUNT/old_workspace_git_head.txt"
```

不要为了迁移而丢弃工作区中的未提交修改。

### 3.3 创建压缩包

旧机器产生的 `build/`、`install/`、`log/` 和运行日志不能在新机复用，应在新机重新编译。
从旧机器的主目录执行：

```bash
cd ~
tar \
  --exclude='Lidar_nav2_ws/build' \
  --exclude='Lidar_nav2_ws/install' \
  --exclude='Lidar_nav2_ws/log' \
  --exclude='Lidar_nav2_ws/logs' \
  --exclude='Lidar_nav2_ws/scripts/build' \
  --exclude='Lidar_nav2_ws/scripts/install' \
  --exclude='Lidar_nav2_ws/src/me_nav2_bringup/config/build' \
  --exclude='Lidar_nav2_ws/src/me_nav2_bringup/config/install' \
  --exclude='Lidar_nav2_ws/src/G1/unitree_sdk2/build' \
  -czf "$USB_MOUNT/Lidar_nav2_ws_real_robot_2026-08-12.tar.gz" \
  Lidar_nav2_ws
```

这个压缩包会包含：

- 顶层 Git 历史和 `real_robot` 分支；
- 所有未提交的代码修改；
- 被 Git 忽略的 `test.pcd`；
- Unitree SDK2 源码、头文件及其 x86_64 预编译库；
- 脚本执行权限和符号链接。

生成并保存校验值：

```bash
cd "$USB_MOUNT"
sha256sum Lidar_nav2_ws_real_robot_2026-08-12.tar.gz \
  | tee Lidar_nav2_ws_real_robot_2026-08-12.tar.gz.sha256
sync
```

完成 `sync` 后再从桌面安全弹出 U 盘。

## 4. 在新 Ubuntu 笔记本恢复工作区

### 4.1 校验压缩包

```bash
export USB_MOUNT="/media/$USER/G1_TRANSFER"
cd "$USB_MOUNT"
sha256sum -c Lidar_nav2_ws_real_robot_2026-08-12.tar.gz.sha256
```

必须显示 `OK`。

### 4.2 解压到固定路径

代码中仍有少量对 `~/Lidar_nav2_ws` 的假设，因此新机器也使用这个目录名。

如果新机器已经存在同名目录，先保留备份，不要覆盖：

```bash
test ! -e ~/Lidar_nav2_ws || \
  mv ~/Lidar_nav2_ws ~/Lidar_nav2_ws.before_usb_migration

cd ~
tar -xzf "$USB_MOUNT/Lidar_nav2_ws_real_robot_2026-08-12.tar.gz"
cd ~/Lidar_nav2_ws
```

检查关键内容：

```bash
git branch --show-current
git status --short
test -s src/me_nav2_bringup/map/map1/test_map.pgm
test -s src/me_nav2_bringup/map/map1/test_map.yaml
test -s src/me_nav2_bringup/map/map1/test.pcd
test -s src/G1/unitree_sdk2/lib/x86_64/libunitree_sdk2.a
test -s src/G1/unitree_sdk2/thirdparty/lib/x86_64/libddsc.so
```

分支应为 `real_robot`。`git status` 出现旧机器上的未提交修改是预期行为。

## 5. 安装 ROS 2 和项目依赖

如果 Humble 已安装，仍需补齐开发工具和运行包：

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config \
  python3-colcon-common-extensions python3-rosdep python3-vcstool \
  python3-numpy python3-pip \
  libeigen3-dev libpcl-dev libyaml-cpp-dev libboost-all-dev \
  libspdlog-dev libfmt-dev \
  ros-humble-desktop \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-twist-mux \
  ros-humble-robot-localization \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-tf2-tools ros-humble-tf-transformations \
  ros-humble-robot-state-publisher ros-humble-xacro \
  ros-humble-cv-bridge
```

初始化 rosdep；如果以前初始化过，第一条提示已存在可以忽略：

```bash
sudo rosdep init || true
rosdep update
```

针对当前真机链安装依赖：

```bash
cd ~/Lidar_nav2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths \
  src/localization/FAST_LIO \
  src/livox_ros_driver2 \
  src/gld_robot_description \
  src/me_nav2_bringup \
  src/G1/g1_cmd_vel_bridge \
  --ignore-src -r -y
```

### Livox SDK2 是否需要单独安装

当前链路中 Livox 驱动运行在 G1 上，笔记本从 DDS 订阅：

```text
/utlidar/cloud_livox_mid360
/utlidar/imu_livox_mid360
```

因此新笔记本不需要启动本地 Livox 雷达驱动。仓库中的 `livox_ros_driver2` 仍是 FAST-LIO
的编译依赖，保留并随工作区编译即可。只有未来把 MID-360 直接接到笔记本并在笔记本启动
`livox_ros_driver2` 时，才需要额外安装官方 Livox-SDK2。

未来确实改为雷达直连笔记本时，才执行以下可选安装（不要用于当前 G1 relay 验收）：

```bash
cd ~
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
sudo cmake --install build
sudo ldconfig
```

安装后还需要单独配置 MID-360 与笔记本的雷达网段和
`src/livox_ros_driver2/config/MID360_config.json`；不能与 G1 已有 `/utlidar` 发布链同时启动。

### Unitree SDK2

运动桥直接使用：

```text
~/Lidar_nav2_ws/src/G1/unitree_sdk2
```

该目录已带 x86_64 的 `libunitree_sdk2.a`、`libddsc.so` 和 `libddscxx.so`。不需要执行
`sudo make install`，也不要让系统 CycloneDDS 替换 SDK2 自带的 DDS 动态库。桥节点的 CMake
已经设置对应 RPATH。

U 盘内容缺失时的后备恢复方法是：

```bash
cd ~/Lidar_nav2_ws/src/G1
git clone https://github.com/unitreerobotics/unitree_sdk2.git
cd unitree_sdk2
git checkout 21d0a3b2c46ee48c8fdf2783becb6be3beb0a59b
```

但优先使用 U 盘中的已验证目录，因为未来上游 SDK 变化可能改变 API 或预编译库行为。

## 6. 编译

先清理旧构建结果（正常情况下压缩包已经排除）：

```bash
cd ~/Lidar_nav2_ws
rm -rf build install log
source /opt/ros/humble/setup.bash
```

此处删除的仅是可重新生成的编译产物，不删除源码、地图或 Git 历史。

先构建感知、URDF 和 Nav2：

```bash
colcon build --symlink-install \
  --packages-up-to fast_lio gld_robot_description me_nav2_bringup \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_SOPHUS_TESTS=OFF
```

再单独启用 Unitree SDK2 构建运动桥：

```bash
source install/setup.bash
colcon build --symlink-install \
  --packages-select g1_cmd_vel_bridge \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DG1_BRIDGE_WITH_SDK2=ON \
    -DUNITREE_SDK2_ROOT="$HOME/Lidar_nav2_ws/src/G1/unitree_sdk2"
```

验证安装结果：

```bash
source install/setup.bash
ros2 pkg prefix fast_lio
ros2 pkg prefix me_nav2_bringup
ros2 pkg prefix gld_robot_description
ros2 pkg prefix g1_cmd_vel_bridge

readelf -d install/g1_cmd_vel_bridge/lib/g1_cmd_vel_bridge/g1_cmd_vel_bridge_node \
  | grep -E 'RPATH|RUNPATH'
```

如果工作区内与当前任务无关的 RTAB-Map、KISS-Matcher 或其他包编译失败，不要先修整套仓库；
当前阶段只要求上述四个核心包及它们的依赖构建成功。

## 7. 创建 ROS/DDS 环境文件

`scripts/setup_g1_ros.sh` 会先加载 `~/setup_nav2.sh`，所以新机器必须创建它：

```bash
cat > ~/setup_nav2.sh <<'EOF'
#!/usr/bin/env bash
unset SNAP SNAP_USER_COMMON SNAP_USER_DATA SNAP_COMMON SNAP_DATA SNAP_LIBRARY_PATH
unset GTK_PATH GTK_IM_MODULE_FILE GTK_EXE_PREFIX GIO_MODULE_DIR
unset GIO_LAUNCHED_DESKTOP_FILE GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR
unset LOCPATH VSCODE_NLS_CONFIG MXC_BIN_DIR
export XDG_DATA_DIRS=/usr/share/ubuntu:/usr/share/gnome:/usr/local/share/:/usr/share/:/var/lib/snapd/desktop
source /opt/ros/humble/setup.bash
source "$HOME/Lidar_nav2_ws/install/setup.bash"
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/cyclonedds.xml"
echo "G1 导航环境已加载 (CycloneDDS)"
echo "  ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "  RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
EOF
chmod +x ~/setup_nav2.sh
```

创建一个后备 CycloneDDS 配置。正常真机操作时 `scripts/setup_g1_ros.sh` 会根据到 G1 的实际
路由自动生成内联配置和真实网卡名：

```bash
cat > ~/cyclonedds.xml <<'EOF'
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain>
    <Discovery>
      <ParticipantIndex>none</ParticipantIndex>
      <Peers>
        <Peer address="192.168.123.164"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
```

不要把虚拟机时代的 `ens37` 写死到实体笔记本配置中。实体机可能叫 `eno1`、`enp3s0`、
`enx...`，项目脚本会从路由自动选择。

## 8. 配置实体机有线网络

先连接 Wi-Fi以保证互联网正常，再把网线连接到 G1。识别网卡：

```bash
nmcli device status
ip -br link
```

把实际有线网卡名填入 `G1_IF`，例如：

```bash
export G1_IF="enp3s0"
```

创建专用连接；如果已经创建过 `g1-wired`，跳过 `add`，直接使用后面的 `modify`：

```bash
nmcli connection add type ethernet \
  ifname "$G1_IF" con-name g1-wired

nmcli connection modify g1-wired \
  connection.interface-name "$G1_IF" \
  connection.autoconnect yes \
  ipv4.method manual \
  ipv4.addresses 192.168.123.101/24 \
  ipv4.gateway "" \
  ipv4.routes "" \
  ipv4.never-default yes \
  ipv4.ignore-auto-dns yes \
  ipv6.method disabled

nmcli connection up g1-wired
```

检查：

```bash
ip -br address
ip route
ip route get 192.168.123.164
```

期望结果：

```text
Wi-Fi           DHCP 地址，承担 default route
G1 有线网卡     192.168.123.101/24
192.168.123.164 dev <G1有线网卡> src 192.168.123.101
```

有线连接绝不能设置默认网关或 DNS。不要反复运行 `dhclient`、`netplan apply` 或重启
NetworkManager。如果启用了 UFW，先检查 `sudo ufw status`；DDS 不通时再针对
`192.168.123.0/24` 配置规则，不要在未确认原因时长期关闭防火墙。

## 9. 配置和验证 G1

### 9.1 先只验证 IP 链路

```bash
ping -c 20 192.168.123.164
ssh unitree@192.168.123.164
```

导航前要求无持续丢包和明显周期性抖动。如果出现其他主机发送 ICMP Redirect，检查局域网
是否还有重复的 `192.168.123.101`、Windows 网络共享或网络桥。

### 9.2 核对 G1 的 CycloneDDS Peer

在 G1 上执行只读检查：

```bash
grep -n "Peer" /home/unitree/cyclonedds_ws/cyclonedds.xml
```

Peer 应指向新笔记本的 G1 有线地址：

```text
192.168.123.101
```

如果不是，先备份再编辑：

```bash
cp -a /home/unitree/cyclonedds_ws/cyclonedds.xml \
  /home/unitree/cyclonedds_ws/cyclonedds.xml.before_laptop_migration
vim /home/unitree/cyclonedds_ws/cyclonedds.xml
```

修改后，已经运行的雷达/DDS 发布进程不会因为 `ros2 daemon restart` 自动重新读取 XML。
必须按 G1 现场操作规程重启对应发布程序；若不清楚服务名，在机器人处于安全状态且获得操作
许可后再重启 G1，不要猜测并杀死机器人运动进程。

### 9.3 在新笔记本验证 DDS

每个新终端都执行：

```bash
cd ~/Lidar_nav2_ws
source scripts/setup_g1_ros.sh
ros2 daemon stop 2>/dev/null
ros2 daemon start
```

验证：

```bash
ip route get 192.168.123.164
ros2 topic list | grep '^/utlidar/'
ros2 topic hz /utlidar/cloud_livox_mid360
ros2 topic hz /utlidar/imu_livox_mid360
```

期望：

```text
点云约 10 Hz
IMU 约 200 Hz
```

持续观察至少 30 秒。一个终端有话题、另一个没有时，先在每个终端重新 source
`scripts/setup_g1_ros.sh`，不要清理 `/dev/shm` 或使用大范围 `pkill -9 -f ros`。

## 10. 分阶段验收，禁止跳级

### 阶段 A：离线软件验证

不连接运动桥，确认脚本和包：

```bash
cd ~/Lidar_nav2_ws
source scripts/setup_g1_ros.sh
bash -n scripts/nav2_real.sh
bash -n scripts/mapping_real_relay.sh
python3 -m py_compile scripts/pc2_to_scan.py
```

先验证运动桥默认 mock 模式，不能发送硬件命令：

```bash
ros2 launch g1_cmd_vel_bridge g1_cmd_vel_bridge.launch.py
```

启动日志必须显示 mock/硬件关闭/运动关闭。按 `Ctrl+C` 停止。

### 阶段 B：只读传感器和 FAST-LIO

保持机器人站稳，不启动 Nav2 运动桥：

```bash
./scripts/mapping_real_relay.sh
```

另一个已加载环境的终端检查：

```bash
ros2 topic hz /Odometry
ros2 topic hz /cloud_registered
ros2 topic hz /odom_2d
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom_2d base_link
```

建图阶段正确 TF：

```text
map -> odom_2d -> base_link
```

### 阶段 C：保存地图导航，但保持运动锁定

确认使用的地图存在：

```bash
ls -lh src/me_nav2_bringup/map/map1/test_map.{yaml,pgm}
```

先启动唯一的常驻运动桥：

```bash
./scripts/motion_bridge_real.sh
```

保持该终端运行，需要导航时在新终端启动：

```bash
./scripts/nav2_real.sh
```

脚本启动顺序：

1. 检查常驻运动桥、有线网卡、G1 路由、点云和 IMU；
2. 启动 FAST-LIO；
3. 形成 `/odom_2d`、`/scan` 和 `odom_2d -> base_link`；
4. 启动地图、AMCL 和 Nav2；
5. 等待 RViz 的 `2D Pose Estimate`；
6. 定位成功后把 Nav2 输出接入已经运行的共享运动桥。

在 RViz 设置初始位姿后检查：

```bash
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo map base_link
```

如果 RViz 显示 `Frame [map] does not exist`，不要把它当成渲染错误。依次检查：

```text
/utlidar 数据是否仍持续
/Odometry 是否持续
/scan 和 /odom_2d 是否持续
odom_2d -> base_link 是否存在
/amcl 是否 active
```

只有 AMCL 收到初始位姿、实时 `/scan` 和完整 `odom_2d -> base_link` 后，才会发布
`map -> odom_2d`。

### 阶段 D：真机运动

首次迁移验收不要执行本阶段。只有同时满足以下条件才允许继续：

- 空旷、平整场地，机器人周围无人；
- 现场人员持原装手柄并已验证人工接管；
- `/scan`、AMCL、TF 和局部/全局代价地图持续稳定；
- `g1_cmd_vel_bridge` 明确显示 `enable_motion=false`；
- 已验证 `./scripts/emergency_stop.sh`；
- `/cmd_vel_collision` 的发布端点只能是 `collision_monitor` 和常驻的
  `pad_cmd_selector`，订阅端只能是运动桥；导航存在时选择节点不会旁路避障；
- 操作员明确授权本次运动。

解除运动锁命令是：

```bash
./scripts/arm_motion.sh
```

这条命令不能由 Codex 在没有现场明确确认时自行执行。可逆暂停共享运动授权使用
`./scripts/disarm_motion.sh`；彻底关闭共享运动桥使用：

```bash
./scripts/emergency_stop.sh
```

## 11. 路径和搬迁注意事项

建议始终保持：

```text
$HOME/Lidar_nav2_ws
```

主要路径已经使用 `$HOME` 或包共享目录解析，但当前仍有一个旧用户名硬编码：

```text
src/me_nav2_bringup/config/nav2_params.yaml
  /home/flh22/Lidar_nav2_ws/src/me_nav2_bringup/map/map1/test_map.yaml
```

`my_nav2_launch.py` 会用 launch 参数覆盖 map_server 的地图路径，所以正常通过
`scripts/nav2_real.sh` 启动时通常不受影响；下一个 Codex 仍应将该参数改为可移植配置，或者
至少替换成新机器的实际用户名。不要修改地图 YAML 中的 `image: test_map.pgm`，它是相对路径，
正适合迁移。

旧机器的 `build/` 和 `install/` 含有绝对路径，绝不能复制后直接 source。迁移后必须重新
执行 colcon build。

## 12. 新机器验收记录模板

下一个 Codex 开始工作时先记录：

```bash
cd ~/Lidar_nav2_ws
date
lsb_release -ds
uname -m
printenv ROS_DISTRO
git branch --show-current
git status --short
ip -br address
ip route
ip route get 192.168.123.164
```

然后填写：

```text
Ubuntu 版本：
ROS 2 版本：
笔记本 G1 有线网卡名：
笔记本 G1 地址：192.168.123.101/24
G1 地址：192.168.123.164
G1 ping 丢包率：
点云频率：
IMU 频率：
/Odometry 频率：
/scan 频率：
odom_2d -> base_link：正常/异常
AMCL：active/inactive
map -> base_link：正常/异常
运动桥：未启动/DISARMED
```

## 13. 给下一个 Codex 的安全交接指令

1. 先完整阅读本文件、`docs/DDS连接指南.md`、`scripts/nav2_real.sh` 和
   `src/G1/g1_cmd_vel_bridge/README.md`。
2. 当前工作区可能有用户未提交修改；先运行 `git status`，不得 reset、checkout 或覆盖。
3. 优先完成实体机网络、DDS、点云、IMU、FAST-LIO、TF 和 AMCL 验收。
4. 不要因为 RViz 能显示静态地图就判断定位正常；必须验证 `map -> odom_2d -> base_link`。
5. 不要启动本地 Livox 驱动与 G1 上的 `/utlidar` 发布源竞争。
6. 不要新增第二个 `odom_2d -> base_link` TF 发布者。
7. 不得在用户未明确进行现场安全确认时运行 `arm_motion.sh`、设置
   `enable_motion=true` 或发布真实运动命令。
8. 机器人异常时优先执行 `scripts/emergency_stop.sh` 关闭导航运动桥；原装手柄按已经验证的
   现场规程人工接管。断开网线只能作为最后的物理隔离，不能替代软件 watchdog。
