# g1_cmd_vel_bridge（阶段 1）

该包把 `geometry_msgs/msg/Twist` 转换为受安全约束的 G1 平面速度命令。提供默认
`mock` 后端，以及依据 Unitree 官方 `unitree::robot::g1::LocoClient` API 编写的可选
`sdk2` 后端。主机当前没有安装 SDK2，因此默认构建不链接 SDK；`sdk2` 仍可在完全不
初始化 DDS、不发送 RPC 的模式下运行。

## 已实现的安全约束

- 默认 `motion_backend=mock`、`enable_motion=false`。
- SDK2 初始化和 SDK2 命令发送使用两个额外的独立开关，默认均为 false。
- 默认配置仍执行 `vy=0.0`；真机导航专用配置显式打开受限横移。
- 真机导航对 `vx/vy` 分量限幅后，再限制平移合速度，避免斜向速度超限。
- `vx`、`vy`、`wz` 在任何发送动作前限幅。
- `cmd_vel` 超过 0.5 秒未更新时，只执行一次停止命令并记录日志。
- `/emergency_stop=true` 立即停止、拒绝速度并把运动开关复位为 false。
- 解除急停不会自动恢复运动，必须由操作员重新设置 `enable_motion=true`。
- 从 true 改为 `enable_motion=false` 时立即停止。
- 从 false 改为 true 时丢弃缓存命令，必须收到一条新的 `cmd_vel` 才会发送。
- 节点退出时执行最终停止。
- 除 `enable_motion` 和 `print_debug` 外，安全参数运行时不可修改；修改 YAML 后重启。

## 编译

在当前仓库中：

```bash
cd /home/ai102/fast_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select g1_cmd_vel_bridge g1_nav_test
source install/setup.bash
```

如果将两个包复制到单独的 `~/g1_nav_ws/src`，也可以在该工作空间根目录执行同样的
`colcon build --symlink-install`。

## 默认安全启动

```bash
ros2 launch g1_cmd_vel_bridge g1_cmd_vel_bridge.launch.py
```

启动日志必须显示：

```text
backend=mock hardware=false enable_motion=false
vx=[-0.050, 0.100] vy=[0.000, 0.000] planar_speed<=0.100 wz=[-0.200, 0.200]
MOTION DISABLED
```

## SDK2 API 与可选编译

已确认的官方 G1 API：

```cpp
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

unitree::robot::g1::LocoClient
Move(float vx, float vy, float vyaw)
SetVelocity(float vx, float vy, float omega, float duration)
StopMove()
```

阶段 1C 已将官方 SDK2 固定到项目目录：

```text
/home/ai102/fast_ws/third_party/unitree_sdk2
```

默认构建仍不需要 SDK2。只有明确验证 SDK2 模式时，才使用：

```bash
colcon build --symlink-install --packages-select g1_cmd_vel_bridge \
  --cmake-args \
  -DG1_BRIDGE_WITH_SDK2=ON \
  -DUNITREE_SDK2_ROOT=/home/ai102/fast_ws/third_party/unitree_sdk2
```

没有提供 `UNITREE_SDK2_ROOT` 时不会猜测或硬编码路径。旧参数
`G1_CMD_VEL_BRIDGE_WITH_UNITREE_SDK2` 仅作为兼容别名保留。详细证据见
`docs/stage1B_unitree_sdk2_report.md` 和 `docs/stage1C_sdk2_init_report.md`。

## SDK2 init-only（允许初始化，禁止命令）

阶段 1C 专用 launch：

```bash
ros2 launch g1_cmd_vel_bridge g1_cmd_vel_bridge_sdk2_init_only.launch.py \
  sdk2_network_interface:=已人工确认且链路正常的网卡名
```

配置文件保持：

```text
sdk2_enable_init=true
sdk2_enable_commands=false
enable_motion=false
```

网卡参数默认为空；空值会在调用 `ChannelFactory` 前安全拒绝启动。阶段 1C 已确认当前
G1 网卡为 `enp129s0`，并完成一次命令门关闭的只初始化测试。每次测试前仍必须重新检查
链路、地址、路由和 ping，不能只依赖历史网卡名。

## SDK2 dry-run（不初始化、不发送命令）

以下模式不需要本机安装 SDK2，也不会创建 Unitree `ChannelFactory`：

```bash
ros2 run g1_cmd_vel_bridge g1_cmd_vel_bridge_node --ros-args \
  -p motion_backend:=sdk2 \
  -p sdk2_enable_init:=false \
  -p sdk2_enable_commands:=false \
  -p enable_motion:=false
```

必须显示：

```text
SDK2 DRY-RUN: sdk2_enable_init=false; ChannelFactory and LocoClient are not created
backend=sdk2 hardware=false enable_motion=false
SDK2 gates: init=false commands=false
```

本轮禁止把任一开关改为 true。

## 阶段 1D 极低速运动测试配置

阶段 1D 专用配置和 launch 已与默认配置隔离：

```text
config/bridge_params_sdk2_motion_test.yaml
launch/g1_cmd_vel_bridge_sdk2_motion_test.launch.py
```

该配置允许 SDK2 命令路径，但仍以 `enable_motion=false` 启动。只有现场安全清单已由用户
逐项确认时才允许使用；不能把它作为日常启动方式，也不能跳过 disarmed 验证直接开门。

固定限速为 `vx=[-0.30, 0.30]`、`vy=0`、`wz=[-0.20, 0.20]`，watchdog 为 0.30 秒。
完整流程见 `docs/G1导航阶段0与阶段1操作指令集.md` 的阶段 1D 章节。

## Nav2 速度对应（Stage 4C）

Nav2 不绕过碰撞监控直接连接运动桥。当前固定链路为：

```text
/cmd_vel_nav
  -> velocity_smoother
  -> /cmd_vel
  -> pad_cmd_selector
  -> /cmd_vel_selected
  -> collision_monitor
  -> /cmd_vel_collision
  -> g1_cmd_vel_bridge
  -> Unitree SDK2
```

Pad 也进入同一个 `pad_cmd_selector`，导航运行时仍经过 `collision_monitor`；导航停止时，
选择节点只把有300 ms看门狗的Pad低速指令送到同一个运动桥。该链路不启动 `twist_mux`，
也不接入 `/teleop_cmd_vel`。G1 原装手柄位于 ROS 之外；
执行 `scripts/emergency_stop.sh` 会先尽力撤销 `enable_motion`，随后关闭 bridge 进程；
它不向原装手柄发布控制指令。恢复ROS运动必须重新运行
`scripts/motion_bridge_real.sh`；Nav2 可独立启动或停止。

使用 `config/bridge_params_sdk2_nav.yaml` 时，bridge 以 `enable_motion=false` 启动，
并在硬件边界再次限制 `vx=[-0.30, 0.30]`、`vy=0`、
平移合速度不超过 `0.30 m/s`、`wz=[-0.20, 0.20]`。组合入口：

```bash
bash sh_1/start_nav_motion_interface_disarmed.sh
```

该入口只建立连接，不解除急停、不打开安全门，也不打开 bridge 运动授权。

## 不连接 G1 验证限幅

另开终端并 source 工作空间：

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{
  linear: {x: 1.0, y: 0.8, z: 0.0},
  angular: {x: 0.0, y: 0.0, z: 1.0}
}" -r 5
```

bridge 应持续看到：

```text
clamped cmd_vel: vx=0.100 vy=0.000 wz=0.200
enable_motion=false; command logged but not sent to backend
```

停止 publisher 后约 0.5 秒应出现一次：

```text
cmd_vel timeout, sending stop command
[MOCK StopMove] stop requested
```

也可使用测试工具：

```bash
ros2 run g1_nav_test publish_test_cmd_vel.py forward --duration 1.0
ros2 run g1_nav_test publish_test_cmd_vel.py backward --duration 1.0
ros2 run g1_nav_test publish_test_cmd_vel.py strafe_left --duration 1.0
ros2 run g1_nav_test publish_test_cmd_vel.py strafe_right --duration 1.0
ros2 run g1_nav_test publish_test_cmd_vel.py rotate_left --duration 1.0
ros2 run g1_nav_test publish_test_cmd_vel.py rotate_right --duration 1.0
ros2 run g1_nav_test publish_test_cmd_vel.py stop
```

## 急停测试

```bash
ros2 run g1_nav_test emergency_stop.py true
ros2 param get /g1_cmd_vel_bridge enable_motion
ros2 run g1_nav_test emergency_stop.py false
ros2 param get /g1_cmd_vel_bridge enable_motion
```

两次参数查询都应为 false。急停开启时继续发布 `/cmd_vel`，日志应显示命令被拒绝。

## 关于真实低速运动

前向 SDK2 运动链已经完成历史实机验收；本次新增的倒退和横移尚未实机验收。所有 SDK2
安全门仍默认关闭，必须逐轴完成短距离测试后才能用于组合导航。

现场条件确认后使用以下门控流程：

```bash
# 机器人端环境与安全条件全部确认后才可使用
ros2 launch g1_cmd_vel_bridge g1_cmd_vel_bridge.launch.py \
  params_file:=/path/to/verified_sdk_params.yaml
ros2 param set /g1_cmd_vel_bridge enable_motion true
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{
  linear: {x: 0.03, y: 0.0, z: 0.0},
  angular: {x: 0.0, y: 0.0, z: 0.0}
}" -r 10
```

必须在平整空旷区域、有人持遥控器接管、急停已验证的情况下执行。

## 阶段 1 验收标准

- [ ] 默认启动明确显示 mock、硬件 false、运动 false。
- [ ] `x=1.0, y=0.8, wz=1.0` 被限制为 `0.10, 0.00, 0.20`。
- [ ] 停止发布后 watchdog 在超时后停止且不重复刷屏。
- [ ] 急停立即停止并将 `enable_motion` 复位为 false。
- [ ] 解除急停后 `enable_motion` 仍为 false。
- [ ] 节点退出时出现最终停止日志。
- [ ] 旧名称 `motion_backend=sdk` 被安全拒绝，避免误以为存在旧 SDK 后端。
- [ ] `motion_backend=sdk2` 且初始化/命令门关闭时不创建 SDK 通道、不发送 RPC。

## 回滚

本轮新增内容与已有 FAST-LIVO2 源码隔离。确认没有需要保留的报告后，删除以下新增
目录即可回滚：

```text
src/g1_cmd_vel_bridge/
src/g1_nav_test/
docs/system_report/
```

不要使用 `git reset --hard`，以免丢失仓库中已有的用户修改。
