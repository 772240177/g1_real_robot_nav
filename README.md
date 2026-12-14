# G1 Real Robot Navigation

基于 ROS 2 Humble 的 Unitree G1 真机自主导航工作空间。项目使用倒装 Livox MID-360 完成激光惯性里程计、二维建图与定位，并通过 Nav2、安全速度链路和 Unitree SDK2 驱动 G1 行走。

> 本仓库面向真机调试。机器人运动具有风险，第一次运行必须在空旷场地进行，由操作员持有原装手柄并随时准备接管。

[English quick start](./README_EN.md)

## 无需机器人即可体验点云投影

在仓库根目录运行下面的示例。普通克隆即可，无需子模块或编译工作空间。
请先加载已安装的 ROS 2 环境。示例依赖 NumPy、rclpy、geometry_msgs、nav_msgs、
sensor_msgs、sensor_msgs_py、std_msgs 和 tf2_ros 的 Python 模块。
示例已在 ROS 2 Jazzy 离线测试，项目的真机目标环境为 Humble。

```bash
python3 scripts/offline_scan_demo.py
```

脚本用合成点云和一条里程计样本调用 [点云投影代码](./scripts/pc2_to_scan.py)，
在内存中生成 LaserScan，不启动 ROS 节点，也不连接机器人。
预期出现一条过期帧警告，最后一行应为

```text
Scans=1 stale=1 pending=1 beams=3 nearest=2.00m
```

以 20 ms 为匹配容差，三帧点云分别早到 30 ms、晚到 10 ms 和晚到 50 ms。
第一帧过期，第二帧匹配成功，第三帧等待后续里程计。
经过机身、地面和孤立点过滤，左前方 2 米处的障碍物占据 3 条扫描束。
这些数值来自合成测试，仅用于验证投影逻辑。下文的硬件要求适用于真机流程。

## 功能概览

- Livox MID-360 点云与 IMU 接入
- FAST-LIO 激光惯性里程计
- 倒装雷达姿态修正、点云水平化和 `LaserScan` 投影
- SLAM Toolbox 二维建图
- AMCL 保存地图定位
- Nav2 全局规划、DWB 局部规划和动态避障
- 碰撞走廊构建
- Collision Monitor 最终碰撞保护
- Pad 与 Nav2 共享的安全运动选择链路
- Unitree SDK2 G1 速度控制桥
- 运动授权、暂停、看门狗和紧急关闭
- App/Web 地图、目标点、状态与取消接口
- G1 ASR + Qwen3 语音对话和固定地点导航

## 系统架构

传感器与定位链路：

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

运动安全链路：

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

TF 主链：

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

```bash
git clone --recursive https://github.com/772240177/g1_real_robot_nav.git ~/Lidar_nav2_ws
cd ~/Lidar_nav2_ws
```

如果已经普通克隆：

```bash
git submodule update --init --recursive
```

## ROS 与网络配置

项目脚本会加载 `~/setup_nav2.sh`。该文件至少应加载 ROS 2 和当前工作空间：

```bash
source /opt/ros/humble/setup.bash
source ~/Lidar_nav2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

`scripts/setup_g1_ros.sh` 会根据到 `192.168.123.164` 的实际路由自动选择网卡，并为 CycloneDDS 和 Unitree SDK2 使用同一接口。运行前检查：

```bash
ip route get 192.168.123.164
ping -c 3 192.168.123.164
```

不要把网卡名称硬编码到脚本中；VMware 或 USB 网卡名称可能在重启后变化。

## 构建

```bash
cd ~/Lidar_nav2_ws
source /opt/ros/humble/setup.bash
./scripts/build.sh
source install/setup.bash
```

只构建核心包时可使用：

```bash
colcon build --symlink-install \
  --packages-select g1_cmd_vel_bridge me_nav2_bringup fast_lio \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 真机建图

确保 G1 点云和 IMU 正常：

```bash
source ./scripts/setup_g1_ros.sh
ros2 topic echo /utlidar/cloud_livox_mid360 --once --no-arr
ros2 topic echo /utlidar/imu_livox_mid360 --once --no-arr
```

启动建图：

```bash
cd ~/Lidar_nav2_ws
./scripts/mapping_real_relay.sh
```

该脚本依次启动 FAST-LIO、水平化投影和 SLAM Toolbox。另开终端启动 RViz：

```bash
source /opt/ros/humble/setup.bash
source ~/Lidar_nav2_ws/install/setup.bash
rviz2 -d install/gld_robot_description/share/gld_robot_description/rviz/nav2_new.rviz
```

使用原装手柄低速带机器人覆盖环境，然后保存地图：

```bash
./scripts/save_map.sh
./scripts/save_pcd.sh
```

默认输出：

```text
src/me_nav2_bringup/map/map1/test_map.yaml
src/me_nav2_bringup/map/map1/test_map.pgm
src/me_nav2_bringup/map/map1/test.pcd
```

保存脚本会在覆盖已有地图前创建带时间戳的备份目录。

## 真机导航

### 1. 启动常驻运动桥

```bash
cd ~/Lidar_nav2_ws
./scripts/motion_bridge_real.sh
```

它会启动 Pad/Nav2 命令选择节点、App 导航网关和 G1 SDK2 运动桥。运动桥默认以 `enable_motion=false` 启动，不会立即驱动机器人。此进程应在整个运行期间保持常驻。

### 2. 启动导航链

新终端执行：

```bash
cd ~/Lidar_nav2_ws
./scripts/nav2_real.sh
```

脚本会检查 G1 网络与传感器、常驻运动桥、FAST-LIO 逐点时间、里程计、扫描、TF、话题发布者以及 Nav2 生命周期。

### 3. 设置初始位姿

在 RViz 中使用 **2D Pose Estimate**，按机器人在保存地图中的实际位置和朝向拖出箭头。确认地图、激光、机器人朝向和代价地图一致。

### 4. 解除运动锁

现场清空、原装手柄接管已验证后运行：

```bash
./scripts/arm_motion.sh
```

该脚本会检查定位、Nav2 生命周期、速度话题端点、Collision Monitor 和运动桥状态。任一检查失败都会拒绝授权。

### 5. 发送目标

在 RViz 中使用 **Nav2 Goal** 发送目标。按 `Ctrl+C` 停止 `nav2_real.sh` 只会退出导航链，常驻运动桥与 Pad 控制仍保持运行。

## 停止与安全操作

可逆暂停运动：

```bash
./scripts/disarm_motion.sh
```

暂停后重新执行 `arm_motion.sh` 才能恢复 ROS 运动。

完全关闭共享运动桥：

```bash
./scripts/emergency_stop.sh
```

关闭后必须重新运行 `motion_bridge_real.sh`。这些脚本不会控制或禁用 G1 原装手柄，现场接管仍以原装手柄和机器人安全规程为准。

当前主要速度边界：

| 项目 | 上限 |
|---|---:|
| Nav2 平移速度 | 0.20 m/s |
| G1 运动桥平移合速度 | 0.30 m/s |
| Pad 平移速度 | 0.30 m/s |
| 角速度 | 0.20 rad/s |
| 运动桥命令超时 | 300 ms |

速度参数不是现场安全保障的替代品。

## App 与 Web 接口

常驻运动桥提供 App 导航入口：

| 接口 | 类型 | 说明 |
|---|---|---|
| `/app/goal_pose` | `geometry_msgs/msg/PoseStamped` | 发送导航目标 |
| `/app/navigation_status` | `std_msgs/msg/String` | JSON 导航状态 |
| `/app/cancel_navigation` | `std_srvs/srv/Trigger` | 取消当前导航 |
| `/emergency_stop` | `std_msgs/msg/Bool` | 暂停或恢复运动授权 |

启动独立 Web 地图桥：

```bash
./scripts/web_map_bridge.sh
```

默认使用 WebSocket 端口 `9090`，提供二维地图、降采样三维点云、导航目标和状态接口。该服务使用独立 ROS Domain，避免与 G1 DDS 链路互相干扰。

## 语音助手

`src/g1_openclaw_agent_qwen3_8b.py` 实现：

- 订阅 G1 ASR 话题 `rt/audio_msg`
- 使用 Ollama `qwen3:8b`，关闭 thinking 模式
- 中文及纯数字 ASR 输入过滤
- G1 内置 TTS 播报
- 唤醒、休眠和有限对话历史
- 固定地点语音导航与导航取消

当前固定导航点定义在脚本的 `NAVIGATION_POINTS` 中。语音导航链路：

```text
G1 ASR -> Qwen3 JSON 分类 -> /guard/navi
       -> guard_navi_receiver -> Nav2 NavigateToPose
       -> /guard/navi_status -> G1 TTS
```

运行前确认 Ollama 地址、模型和导航点坐标符合部署环境，然后执行：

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

检查传感器：

```bash
ros2 topic hz /utlidar/cloud_livox_mid360
ros2 topic hz /utlidar/imu_livox_mid360
ros2 topic hz /scan
ros2 topic hz /odom_2d
```

检查 TF：

```bash
ros2 run tf2_ros tf2_echo odom_2d base_link
ros2 run tf2_ros tf2_echo map base_link
```

检查 Nav2 生命周期：

```bash
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /collision_monitor
```

查看日志：

```bash
tail -f logs/fast_lio.log
tail -f logs/pointcloud2d.log
tail -f logs/nav2.log
tail -f logs/g1_bridge.log
```

常见问题：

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

## License

各第三方组件遵循其原始许可证。项目自有代码的许可证以仓库中的 `LICENSE` 文件为准。
