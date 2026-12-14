# Unitree G1 真机部署与调试

[返回首页](../README.md) · [English](../README_EN.md) · [停止与安全操作](#停止与安全操作) · [常用诊断](#常用诊断)

本文按仓库中的启动脚本和配置整理。目标环境为 Ubuntu 22.04 和 ROS 2 Humble。当前发布只验证了离线示例、回调测试和静态配置，完整构建与真机验收仍需在目标设备上进行。

> [!WARNING]
> 首次调试必须在空旷场地进行，由操作员持原装手柄准备接管。先阅读下方停止流程。建图和导航脚本会按进程名清理旧的 ROS 进程，可能影响同机运行的其他任务。请在独立的调试环境中运行。

[环境要求](#环境要求) · [获取代码](#获取代码) · [构建](#构建) · [建图](#真机建图) · [导航](#真机导航) · [App 与 Web](#app-与-web-接口) · [语音助手](#语音助手)

## 系统架构

FAST-LIO 为建图和导航提供同步的点云与里程计。

```text
G1 MID-360 点云 + IMU
        │
        ▼
     FAST-LIO
        │  /cloud_registered_body + /Odometry
        ▼
   pc2_to_scan.py
        ├── /odom_2d
        ├── /scan
        └── TF: odom_2d -> base_link
        │
        ├── 建图：SLAM Toolbox -> /map
        └── 导航：Map Server + AMCL + Nav2
```

Nav2 运行时，运动指令经过下列节点。

```text
Nav2 /cmd_vel_nav
        │
velocity_smoother -> /cmd_vel
        │
        ├────────────── Pad 低速指令
        ▼
pad_cmd_selector -> /cmd_vel_selected
        │
collision_monitor -> /cmd_vel_collision
        │
g1_cmd_vel_bridge
        │  限速 + 授权门 + 300 ms 看门狗
        ▼
Unitree SDK2 -> G1
```

定位时可以按以下顺序检查 TF。

```text
map -> odom_2d -> base_link -> livox_frame
```

## 环境要求

- Ubuntu 22.04
- ROS 2 Humble
- Unitree G1
- Livox MID-360
- `rmw_cyclonedds_cpp` 与 `rmw_fastrtps_cpp`
- Nav2、SLAM Toolbox、PCL、Eigen 等 ROS 依赖
- 可访问 G1 默认地址 `192.168.123.164` 的独立网卡

SDK2 以 Git submodule 形式放在 `src/G1/unitree_sdk2`。

## 获取代码

离线示例可使用任意目录。真机建图脚本和部分启动文件使用 `~/Lidar_nav2_ws`。以下命令适用于全新工作空间，已有工作空间请先核对分支和本地改动。

```bash
git clone --branch real_robot --recurse-submodules https://github.com/772240177/g1_real_robot_nav.git ~/Lidar_nav2_ws
cd ~/Lidar_nav2_ws
```

如果已有普通克隆，在仓库根目录执行以下命令来补齐依赖。要复现某个发布版本，请先检出相应标签。

```bash
git submodule update --init --recursive
git submodule status
```

## 构建

### 默认构建

先安装所选模块的 ROS 2 和系统依赖。`scripts/build.sh` 会尝试构建整个工作空间，包括实验包。全新构建时，[运动桥的 SDK2 编译选项](../src/G1/g1_cmd_vel_bridge/CMakeLists.txt) 默认关闭。

```bash
cd ~/Lidar_nav2_ws
source /opt/ros/humble/setup.bash
bash scripts/build.sh
source install/setup.bash
```

### 启用 SDK2 运动桥

`motion_bridge_real.sh` 使用 SDK2 导航配置。为真机准备运动桥时，确认子模块中的库与本机架构匹配，然后在工作空间根目录单独编译该包。下列步骤仅构建运动桥，其余工作空间依赖仍需安装和构建。

```bash
cd ~/Lidar_nav2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select g1_cmd_vel_bridge \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DG1_BRIDGE_WITH_SDK2=ON \
  -DUNITREE_SDK2_ROOT="$PWD/src/G1/unitree_sdk2"
source install/setup.bash
```

CMake 会缓存编译选项。检查 `build/g1_cmd_vel_bridge/CMakeCache.txt` 中的 `G1_BRIDGE_WITH_SDK2` 和 `UNITREE_SDK2_ROOT`，确认本次构建选用了预期的后端。运行时的运动授权由[独立配置](../src/G1/g1_cmd_vel_bridge/config/bridge_params_sdk2_nav.yaml)控制。

## ROS 与网络配置

[环境脚本](../scripts/setup_g1_ros.sh) 会读取 `~/setup_nav2.sh`。工作空间构建完成后，检查该文件是否包含以下设置，并保留本机已有的其他环境配置。

```bash
source /opt/ros/humble/setup.bash
source ~/Lidar_nav2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

脚本根据到 G1 的实际路由选择网卡。默认地址为 `192.168.123.164`，可通过 `G1_IP` 指定现场地址。在工作空间根目录检查路由、网络和环境。

```bash
ip route get "${G1_IP:-192.168.123.164}"
ping -c 3 "${G1_IP:-192.168.123.164}"
source ./scripts/setup_g1_ros.sh
```

## 真机建图

以下操作均从 `~/Lidar_nav2_ws` 开始。先确认 G1 同时发布点云和 IMU。

```bash
source ./scripts/setup_g1_ros.sh
ros2 topic echo /utlidar/cloud_livox_mid360 --once --no-arr
ros2 topic echo /utlidar/imu_livox_mid360 --once --no-arr
```

在专用终端启动建图。

```bash
cd ~/Lidar_nav2_ws
./scripts/mapping_real_relay.sh
```

该脚本依次启动 FAST-LIO、水平化投影和 SLAM Toolbox。另开终端，在工作空间根目录启动 RViz。

```bash
source /opt/ros/humble/setup.bash
source ~/Lidar_nav2_ws/install/setup.bash
rviz2 -d install/gld_robot_description/share/gld_robot_description/rviz/nav2_new.rviz
```

由现场操作员使用原装手柄低速带机器人覆盖环境，然后在已加载环境的新终端中保存地图。

```bash
./scripts/save_map.sh
./scripts/save_pcd.sh
```

默认输出文件如下。

```text
src/me_nav2_bringup/map/map1/test_map.yaml
src/me_nav2_bringup/map/map1/test_map.pgm
src/me_nav2_bringup/map/map1/test.pcd
```

保存脚本会尝试将已有文件备份到带时间戳的目录。覆盖前请另存重要地图。导航使用 `test_map.yaml` 和对应的栅格，Web 地图还需要现场生成的 `test.pcd`。

## 真机导航

停止建图，确认地图对应当前场地，并检查 [Nav2 参数](../src/me_nav2_bringup/config/nav2_params.yaml) 和传感器安装方向。请勿直接使用仓库示例地图进行现场导航。

### 1. 启动常驻运动桥

```bash
cd ~/Lidar_nav2_ws
bash scripts/motion_bridge_real.sh
```

它会启动 Pad/Nav2 命令选择节点、App 导航网关和 G1 SDK2 运动桥。运动桥默认以 `enable_motion=false` 启动，不会立即驱动机器人。此进程应在整个运行期间保持常驻。

### 2. 启动导航链

在新终端中启动导航。

```bash
cd ~/Lidar_nav2_ws
./scripts/nav2_real.sh
```

脚本会检查 G1 网络与传感器、常驻运动桥、FAST-LIO 逐点时间、里程计、扫描、TF、话题发布者以及 Nav2 生命周期。

### 3. 设置初始位姿

在 RViz 中使用 **2D Pose Estimate**，按机器人在保存地图中的实际位置和朝向拖出箭头。确认地图、激光、机器人朝向和代价地图一致。

### 4. 解除运动锁

确认场地已清空、定位正确且已验证原装手柄能接管后，在工作空间根目录打开新终端。以下脚本会在检查通过后**启用运动**。

```bash
./scripts/arm_motion.sh
```

[授权脚本](../scripts/arm_motion.sh) 根据控制器进程选择检查模式。导航模式会检查 TF、传感器话题、Nav2 生命周期、速度话题端点、Collision Monitor 和运动桥。若未检测到控制器，脚本会改用 Pad 模式。进行自主导航前务必核对输出的模式和检查结果。

### 5. 发送目标

在 RViz 中使用 **Nav2 Goal** 发送目标。按 `Ctrl+C` 停止 `nav2_real.sh` 只会退出导航链，常驻运动桥与 Pad 控制仍保持运行。

## 停止与安全操作

通过运动桥参数撤销 ROS 运动授权。

```bash
./scripts/disarm_motion.sh
```

暂停后重新执行 `arm_motion.sh` 才能恢复 ROS 运动。

若需关闭共享运动桥，请执行以下脚本。

```bash
./scripts/emergency_stop.sh
```

如需恢复桥接，重新运行 `bash scripts/motion_bridge_real.sh` 并检查授权状态。这些脚本不会控制或禁用 G1 原装手柄，现场接管仍以原装手柄和机器人安全规程为准。

下表列出 [Nav2](../src/me_nav2_bringup/config/nav2_params.yaml)、[Pad 选择器](../src/me_nav2_bringup/me_nav2_bringup/pad_cmd_selector.py) 和 [SDK2 导航配置](../src/G1/g1_cmd_vel_bridge/config/bridge_params_sdk2_nav.yaml) 中的参数。

| 项目 | 上限 |
|---|---:|
| Nav2 平移速度 | 0.20 m/s |
| G1 运动桥平移合速度 | 0.30 m/s |
| Pad 平移速度 | 0.30 m/s |
| Nav2 与 Pad 角速度 | 0.20 rad/s |
| G1 运动桥角速度 | 0.30 rad/s |
| 运动桥命令超时 | 300 ms |

以上为配置值。实际制动距离和响应时间需要在目标设备及现场环境中验证。

## App 与 Web 接口

[Web 地图桥](../scripts/web_map_bridge.sh) 使用 ROS Domain 42 和 WebSocket 端口 `9090`。需要二维地图和 `test.pcd`。它会启动 [App 接口节点](../src/me_nav2_bringup/me_nav2_bringup/app_motion_services.py)，并通过本机 UDP 将导航请求转给 [Nav2 网关](../src/me_nav2_bringup/me_nav2_bringup/app_nav_gateway.py)。请在可信网络中运行。

```bash
bash scripts/web_map_bridge.sh
```

| Web 端接口 | 类型 | 说明 |
|---|---|---|
| `/app/get_map` | `nav_msgs/srv/GetMap` | 获取二维地图 |
| `/map_cloud` | `sensor_msgs/msg/PointCloud2` | 降采样点云 |
| `/app/goal_pose` | `geometry_msgs/msg/PoseStamped` | 发送导航目标 |
| `/app/navigation_status` | `std_msgs/msg/String` | JSON 导航状态 |
| `/app/cancel_navigation` | `std_srvs/srv/Trigger` | 请求取消当前导航 |
| `/emergency_stop` | `std_srvs/srv/SetBool` | 请求暂停或恢复运动授权 |

注意同名接口的区别。Web 端 `/emergency_stop` 是服务，机器人侧的[运动桥](../src/G1/g1_cmd_vel_bridge/src/g1_cmd_vel_bridge.cpp)在 Domain 0 订阅 `std_msgs/msg/Bool` 话题。

## 语音助手

[语音助手](../src/g1_openclaw_agent_qwen3_8b.py)支持以下功能。

- 订阅 G1 ASR 话题 `rt/audio_msg`
- 使用 Ollama `qwen3:8b`，关闭 thinking 模式
- 中文及纯数字 ASR 输入过滤
- G1 内置 TTS 播报
- 唤醒、休眠和有限对话历史
- 固定地点语音导航与导航取消

当前固定导航点定义在脚本的 `NAVIGATION_POINTS` 中。导航请求经过以下处理。

```text
G1 ASR -> Qwen3 JSON 分类 -> /guard/navi
       -> guard_navi_receiver -> Nav2 NavigateToPose
       -> /guard/navi_status -> G1 TTS
```

运行前确认 Ollama 地址、模型和导航点坐标符合部署环境，然后在工作空间根目录运行。

```bash
python3 src/g1_openclaw_agent_qwen3_8b.py
```

## 关键目录

```text
.
├── scripts/                         # 构建、建图、导航和安全操作脚本
├── src/G1/g1_cmd_vel_bridge/        # Twist -> Unitree SDK2 安全运动桥
├── src/G1/unitree_sdk2/             # Unitree 官方 SDK2 子模块
├── src/localization/FAST_LIO/       # 激光惯性里程计
├── src/me_nav2_bringup/             # Nav2、AMCL、App/Web/语音导航接口
├── src/gld_robot_description/       # G1 URDF 与 RViz 配置
├── src/livox_ros_driver2/            # Livox 驱动
├── src/registration/                # 点云配准与重定位实验包
├── src/g1_openclaw_agent_qwen3_8b.py
├── docs/                             # 部署和调试记录
└── logs/                             # 运行日志，不应作为源码提交
```

## 常用诊断

检查传感器和投影输出。

```bash
ros2 topic hz /utlidar/cloud_livox_mid360
ros2 topic hz /utlidar/imu_livox_mid360
ros2 topic hz /scan
ros2 topic hz /odom_2d
```

检查 TF 变换。

```bash
ros2 run tf2_ros tf2_echo odom_2d base_link
ros2 run tf2_ros tf2_echo map base_link
```

检查 Nav2 生命周期状态。

```bash
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /collision_monitor
```

在工作空间根目录查看日志。

```bash
tail -f logs/fast_lio.log
tail -f logs/pointcloud2d.log
tail -f logs/nav2.log
tail -f logs/g1_bridge.log
```

### 常见问题

- 没有点云或 IMU：检查 G1 网卡、路由、DDS 配置和机器人端服务。
- FAST-LIO 没有里程计：点云与 IMU 缺一不可，检查时间戳及 `fast_lio.log`。
- 地图与扫描错位：重新设置 2D Pose Estimate，检查倒装参数及 TF。
- 无法解除运动锁：按 `arm_motion.sh` 输出逐项修复，不要绕过安全检查。
- G1 不移动：检查运动桥是否常驻、`enable_motion`、Collision Monitor 和目标速度。
- 重复节点或数据异常：停止旧导航链，确认关键话题只有预期发布者后重启。

## 开发原则

- 运动桥必须默认关闭授权。
- Nav2 不得绕过 Collision Monitor 直连 G1。
- 不得移除速度限幅、命令看门狗和退出停止逻辑。
- 修改导航参数后先完成无硬件或抬机验证，再进行低速真机测试。
- 不要提交 `build/`、`install/`、`log/`、运行日志或大体积临时地图。
- 真机配置和仿真配置应分离，避免测试参数进入部署入口。
