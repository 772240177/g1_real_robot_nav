# G1 导航算法 VMware 部署指南

> **目标**: 在 VMware Ubuntu 22.04 虚拟机上完整部署 G1 人形机器人导航栈（FAST-LIO + slam_toolbox + Nav2），通过网线连接 G1 机器人进行实机建图与导航。

---

## 背景：为什么选择 Humble + 在机器人本机跑

### 之前的方案（失败）

最初的方案是在笔记本（ROS 2 **Jazzy** + FastRTPS）上运行感知+导航，通过网线接收 G1 机器人（ROS 2 **Foxy** + CycloneDDS）的雷达数据：

```
笔记本(Jazzy+FastRTPS)  ←─网线─→  G1机器人(Foxy+CycloneDDS)
```

### 失败原因：DDS 类型哈希不兼容（跨 ROS 大版本）

ROS 2 的消息类型在不同大版本之间不保证二进制兼容。具体表现为：

1. **`ros2 topic list` 能发现话题** — DDS 发现协议是标准的，所以笔记本能看到 G1 发布的 `/utlidar/cloud_livox_mid360` 等话题
2. **`ros2 topic echo` 收不到数据** — 消息体内部的类型哈希（TypeHash）在 Foxy 和 Jazzy 之间不同，FastRTPS 接收端校验失败后直接丢弃数据包，静默失败
3. **Critical Topic 受影响**：
   - `/utlidar/cloud_livox_mid360`（雷达点云）— 收不到，FAST-LIO 无输入
   - `/registered_scan`（FAST-LIO 输出的 2D 扫描）— 类型不匹配，slam_toolbox 无法订阅
   - `/clean_map`（slam_toolbox 输出的地图）— 同上

### 尝试过的修复（均无效）

| 方案 | 为什么不行 |
|------|------------|
| 笔记本切到 CycloneDDS | Foxy↔Jazzy 的类型哈希问题与 DDS 厂商无关，CycloneDDS 同样校验失败 |
| FastRTPS XML 网卡白名单 | 只解决网络接口选择，不解决消息类型不匹配 |
| Docker 容器跑 Humble | 容器内编译 FAST-LIO 成功，但宿主机 Jazzy 的 DDS 发现仍与容器内 Humble 冲突 |
| topic remap / 改名 | 类型哈希在消息定义层面，改名不改变类型 |

### 最终方案：全部在机器人/同版本机器上跑

```
VM (Ubuntu 22.04 + ROS 2 Humble)
  ├── FAST-LIO        ← 直接订阅 G1 雷达
  ├── slam_toolbox    ← 本地话题通信，无跨版本问题
  └── Nav2            ← 同上
```

**为什么是 Humble？**

| 考量 | 说明 |
|------|------|
| **Ubuntu 22.04 原生支持** | Humble 是 Ubuntu 22.04 的官方 ROS 2 发行版，apt 直接安装，无需 Docker |
| **与 G1 的 Foxy 兼容** | Humble 和 Foxy 同属 ROS 2 的 "中期版本"，消息类型兼容性远好于跨大版本（Foxy→Jazzy 跨了 3 个大版本） |
| **Nav2 稳定** | Humble 的 Nav2 是 LTS 级别稳定版本，行为树、插件 API 成熟 |
| **G1 本机也是候选** | G1 本身运行 Ubuntu 22.04 + ROS 2 Foxy/Humble，同版本间通信最简单 |

> **核心教训**：ROS 2 跨大版本通信不可行。要么统一版本，要么在同一台机器上运行。网线只传原始传感器数据（雷达驱动层），不做跨版本 ROS 话题桥接。

---

## 0. 前置条件

| 项目 | 说明 |
|------|------|
| 宿主机 | VMware Workstation / Fusion |
| 虚拟机 OS | **Ubuntu 22.04.5 LTS** (Jammy) |
| ROS 2 版本 | **Humble Hawksbill** |
| 网络 | 桥接模式，能与 G1 机器人 (192.168.123.164) 互通 |
| 磁盘 | ≥ 40GB（编译 workspace 需要） |
| 内存 | ≥ 8GB |
| Git 仓库 | `https://github.com/772240177/g1_navi_jazzy_sim.git` |
| 分支 | `real_robot`（实机部署） |

---

## 1. 基础环境安装

### 1.1 设置 locale

```bash
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

### 1.2 添加 ROS 2 源

```bash
sudo apt install -y software-properties-common curl gnupg lsb-release
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
```

### 1.3 安装 ROS 2 Humble（桌面版）

```bash
sudo apt install -y ros-humble-desktop
```

### 1.4 安装编译工具链

```bash
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  python3-pip \
  build-essential \
  cmake \
  git
```

### 1.5 初始化 rosdep

```bash
sudo rosdep init
rosdep update
```

### 1.6 安装 Gazebo（可选，仅仿真需要）

```bash
# 本 VM 主要用于实机部署，仿真可选
sudo apt install -y ros-humble-gazebo-ros-pkgs
```

---

## 2. 安装项目依赖

### 2.1 系统级依赖

```bash
sudo apt install -y \
  ros-humble-slam-toolbox \
  ros-humble-nav2-bringup \
  ros-humble-nav2-common \
  ros-humble-twist-mux \
  ros-humble-robot-localization \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-tf-transformations \
  libpcl-dev \
  libeigen3-dev \
  libyaml-cpp-dev \
  libboost-all-dev
```

### 2.2 Livox SDK2（雷达驱动）

```bash
cd ~
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/usr/local
make -j$(nproc)
sudo make install
```

### 2.3 Unitree SDK2（G1 运动控制桥接，仅导航时需要）

```bash
# 从仓库中已有代码编译，见第 4 节
```

---

## 3. 克隆并设置工作区

### 3.1 克隆仓库

```bash
cd ~
git clone https://github.com/772240177/g1_navi_jazzy_sim.git Lidar_nav2_ws
cd Lidar_nav2_ws
git checkout real_robot
```

### 3.2 确认目录结构

```
~/Lidar_nav2_ws/
├── src/
│   ├── gld_robot_description/     # G1 URDF 模型 (base_link, livox_frame)
│   ├── localization/
│   │   └── FAST_LIO/              # FAST-LIO 里程计
│   ├── me_nav2_bringup/           # Nav2 配置 + odom_tf_broadcaster
│   ├── sensor_scan_generation/    # 3D点云→2D激光扫描
│   └── G1/
│       ├── g1_cmd_vel_bridge/     # G1 运动控制桥接 (SDK2)
│       └── unitree_sdk2/          # Unitree SDK2 源码
├── scripts/
│   ├── mapping_real.sh            # 实机建图启动脚本
│   ├── nav2_real.sh               # 实机导航启动脚本
│   ├── save_map.sh                # 保存 2D 地图
│   └── save_pcd.sh                # 保存 3D 点云
├── docs/
└── logs/
```

---

## 4. 编译工作区

### 4.1 安装 rosdep 依赖

```bash
cd ~/Lidar_nav2_ws
rosdep install --from-paths src --ignore-src -r -y
```

### 4.2 编译（跳过需要 SDK2 的 g1_cmd_vel_bridge）

```bash
source /opt/ros/humble/setup.bash

# 如果还没有 Unitree SDK2 环境，先只编译感知相关包：
colcon build --symlink-install \
  --packages-select fast_lio gld_robot_description me_nav2_bringup sensor_scan_generation \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 4.3 编译 G1 运动桥接（需要 Unitree SDK2）

```bash
# 先编译 Unitree SDK2
cd ~/Lidar_nav2_ws/src/G1/unitree_sdk2
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=~/Lidar_nav2_ws/install
make -j$(nproc)
make install

# 再编译桥接节点
cd ~/Lidar_nav2_ws
colcon build --symlink-install \
  --packages-select g1_cmd_vel_bridge \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DG1_BRIDGE_WITH_SDK2=ON \
  -DUNITREE_SDK2_ROOT=~/Lidar_nav2_ws/
```

---

## 5. 环境配置

### 5.1 创建 setup 脚本 `~/setup_nav2.sh`

```bash
cat > ~/setup_nav2.sh << 'EOF'
#!/usr/bin/env bash
# G1 导航环境设置

# 清理 snap 变量（防止干扰）
unset SNAP SNAP_USER_COMMON SNAP_USER_DATA SNAP_COMMON SNAP_DATA SNAP_LIBRARY_PATH
unset GTK_PATH GTK_IM_MODULE_FILE GTK_EXE_PREFIX GIO_MODULE_DIR GIO_LAUNCHED_DESKTOP_FILE
unset GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR LOCPATH VSCODE_NLS_CONFIG MXC_BIN_DIR
export XDG_DATA_DIRS=/usr/share/ubuntu:/usr/share/gnome:/usr/local/share/:/usr/share/:/var/lib/snapd/desktop

# ROS 2 Humble
source /opt/ros/humble/setup.bash

# 工作区
source ~/Lidar_nav2_ws/install/setup.bash

# DDS 配置（与 G1 通信）
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/Lidar_nav2_ws/src/G1/../fastdds_unitree.xml"

# 如果 XML 文件不在仓库中，从 fast_ws 复制：
# export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fast_ws/G1/fastdds_unitree.xml"

echo "G1 导航环境已加载"
echo "  ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "  RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
EOF
chmod +x ~/setup_nav2.sh
```

### 5.2 FastRTPS XML 配置

确保 `fastdds_unitree.xml` 存在并指向正确的网络接口：

```xml
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>unitree_udp</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList>
        <address>192.168.123.100</address>  <!-- 笔记本/VM IP -->
        <address>127.0.0.1</address>
      </interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>

  <participant profile_name="unitree_wired_participant" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>unitree_udp</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
```

**注意**: `<address>` 需要改为 VM 的实际 IP 地址（与 G1 同网段）。

---

## 6. 连接 G1 机器人

### 6.1 网络连接

1. 用网线连接 G1 机器人背部以太网口到电脑
2. VM 网络设为 **桥接模式**，桥接到物理以太网卡
3. 验证连通性：

```bash
ping 192.168.123.164   # G1 机器人 IP
```

### 6.2 验证雷达数据

```bash
source ~/setup_nav2.sh

# 如果本话题能收到数据（10Hz），说明网络+DDS 正常：
ros2 topic hz /utlidar/cloud_livox_mid360
```

### 6.3 常见网络问题

| 问题 | 解决 |
|------|------|
| ping 不通 | 检查 VM 桥接模式，确认网线连接，检查 IP 段 |
| topic list 能看到但收不到数据 | `rm -rf /dev/shm/fastrtps_*` 清理共享内存缓存 |
| 雷达数据频率低 | 同上 + 检查 XML 中 IP 是否正确 |

---

## 7. 运行建图

### 7.1 启动建图流程

```bash
cd ~/Lidar_nav2_ws
source ~/setup_nav2.sh
./scripts/mapping_real.sh
```

**数据流**:
```
G1 雷达 (/utlidar/cloud_livox_mid360)
  → FAST-LIO → /Odometry + /cloud_registered
    → sensor_scan_generation → /scan (2D LaserScan)
      → slam_toolbox → /clean_map (2D 栅格地图)
    → /cloud_registered (3D 点云, 可保存)
```

### 7.2 遥控器行走建图

1. 用 G1 遥控器控制机器人缓慢行走
2. 观察 slam_toolbox 日志确认地图在更新
3. 走完后保存地图：

```bash
# 保存 2D 地图
./scripts/save_map.sh

# 保存 3D 点云
./scripts/save_pcd.sh
```

### 7.3 检查建图结果

```bash
# 查看 slam_toolbox 日志
tail -f logs/slam_toolbox.log

# 用 rviz 查看
rviz2
```

---

## 8. 运行导航

### 8.1 启动导航流程

```bash
cd ~/Lidar_nav2_ws
source ~/setup_nav2.sh
./scripts/nav2_real.sh
```

### 8.2 导航步骤

1. 在 rviz 中点击 **"2D Pose Estimate"** 设置初始位姿
2. 激光与地图匹配后，粒子收敛（绿色粒子聚集）
3. 点击 **"2D Goal Pose"** 设定目标点
4. 机器人开始自动导航

### 8.3 紧急停止

```bash
# 停止所有导航相关进程
pkill -9 -f 'fast_lio\|slam_toolbox\|sensor_scan\|nav2\|g1_cmd_vel'
```

---

## 9. 关键配置文件说明

| 文件 | 作用 | 关键参数 |
|------|------|----------|
| [mid360.yaml](../src/localization/FAST_LIO/config/mid360.yaml) | FAST-LIO 雷达配置 | `lid_topic`, `imu_topic`, `lidar_type: 5` |
| [slam_toolbox_params.yaml](../src/me_nav2_bringup/config/slam_toolbox_params.yaml) | SLAM 参数 | `odom_frame: camera_init`, `base_frame: base_link`, `scan_topic: /registered_scan` |
| [nav2_params.yaml](../src/me_nav2_bringup/config/nav2_params.yaml) | Nav2 完整配置 | 所有 `use_sim_time` 改为 `False`（实机） |
| [twist_mux.yaml](../src/me_nav2_bringup/config/twist_mux.yaml) | 速度优先级 | teleop(100) > nav(10) |
| `fastdds_unitree.xml` | DDS 网络配置 | interfaceWhiteList, useBuiltinTransports |

---

## 10. 关键修改清单（从仿真迁移到实机）

在 VM 上部署后，务必检查以下配置项：

### 10.1 use_sim_time

`nav2_params.yaml` 中 **所有** `use_sim_time: True` 改为 `use_sim_time: False`（共约 10 处）

```bash
# 快捷替换
cd ~/Lidar_nav2_ws
sed -i 's/use_sim_time: True/use_sim_time: False/g' src/me_nav2_bringup/config/nav2_params.yaml
```

### 10.2 map_server yaml 路径

[map_server 配置](../src/me_nav2_bringup/config/nav2_params.yaml#L164) 中的 `yaml_filename` 需指向实际地图文件：

```yaml
yaml_filename: "/home/ai102/Lidar_nav2_ws/src/me_nav2_bringup/map/test_map.yaml"
```

根据 VM 上的实际用户名修改路径。

### 10.3 FastRTPS XML IP

将 `interfaceWhiteList` 中的 IP 改为 VM 的实际 IP。

---

## 11. 日志与调试

### 11.1 日志位置

所有日志在 `~/Lidar_nav2_ws/logs/`:

| 日志文件 | 内容 |
|----------|------|
| `fast_lio.log` | FAST-LIO 里程计输出 |
| `slam_toolbox.log` | 建图状态与错误 |
| `sensor_scan.log` | 3D→2D 转换 |
| `robot_desc.log` | URDF 发布 |

### 11.2 常用调试命令

```bash
# 查看 TF 树
ros2 run tf2_tools view_frames

# 检查话题发布频率
ros2 topic hz /Odometry
ros2 topic hz /scan
ros2 topic hz /clean_map

# 检查话题数据
ros2 topic echo /Odometry --once
ros2 topic echo /clean_map --once

# 查看节点图
rqt_graph

# 清理 DDS 共享内存
rm -rf /dev/shm/fastrtps_*
```

### 11.3 常见故障排查

| 症状 | 可能原因 | 解决 |
|------|----------|------|
| FAST-LIO 无输出 | 雷达话题名不对 | 检查 `mid360.yaml` 中 `lid_topic` 是否为 `/utlidar/cloud_livox_mid360` |
| slam_toolbox 不发地图 | odom_frame 不匹配 | 确认 `camera_init` 帧存在（FAST-LIO 发布） |
| Nav2 不规划路径 | use_sim_time 未改 | 全部改为 `False` |
| 机器人不动 | g1_cmd_vel_bridge 未启动 | 检查 SDK2 编译和连接 |
| 雷达数据断断续续 | DDS 共享内存冲突 | `rm -rf /dev/shm/fastrtps_*` |

---

## 12. 下一步

1. 按此文档在 VM 上完成基础环境部署
2. 连上 G1 机器人验证雷达数据可达
3. 运行 `mapping_real.sh` 完成首次建图
4. 保存地图，测试导航

遇到问题随时用 Claude Code 继续排查。
