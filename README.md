# Unitree G1 自主导航

[![Navigation checks](https://github.com/772240177/g1_real_robot_nav/actions/workflows/navigation-checks.yml/badge.svg?branch=real_robot)](https://github.com/772240177/g1_real_robot_nav/actions/workflows/navigation-checks.yml)
[English](./README_EN.md) · [离线快速开始](#离线快速开始) · [真机部署](./docs/g1-deployment.md) · [版本下载](https://github.com/772240177/g1_real_robot_nav/releases) · [反馈问题](https://github.com/772240177/g1_real_robot_nav/issues)

这个 ROS 2 工作空间把 G1 上倒装的 Livox MID-360 点云转换成 Nav2 可用的二维扫描。你可以用 SLAM Toolbox 建图，用 AMCL 在已保存的地图上定位，再从 RViz、App 或语音助手发送导航目标。

## G1 导航 App 实测界面

留意左侧墙角。重定位后，红色激光回波与黑色栅格地图的墙面轮廓对齐。

![G1 导航 App 实测录屏。重定位前后，激光回波和位姿标记在局部栅格地图上更新。](./docs/g1-app-relocalization.gif)

*局部录屏，1.25 倍速，已剪去等待片段。彩色坐标轴的跳变表示位姿估计更新，画面中没有机身行走实拍。*

## 离线快速开始

**没有机器人也能试。** 下面的示例使用项目的点云投影代码和合成数据。在装有 **ROS 2 Jazzy** 的终端中执行以下命令。普通克隆即可，无需拉取子模块、编译工作空间或连接 G1。

```bash
git clone --depth 1 --branch real_robot https://github.com/772240177/g1_real_robot_nav.git
cd g1_real_robot_nav
source /opt/ros/jazzy/setup.bash
python3 scripts/offline_scan_demo.py
```

示例会打印一条过期点云警告，最后一行应为

```text
Scans=1 stale=1 pending=1 beams=3 nearest=2.00m
```

三帧点云相对同一条里程计的时间差分别为 −30、+10 和 +50 ms。匹配容差为 ±20 ms，第一帧过期丢弃，第二帧生成 `LaserScan`，第三帧等待下一条里程计。第二帧中的机身、地面和孤立回波被过滤，最近的障碍物位于左前方 2 米处。

[![离线投影示意图。左前方 2 米处保留三条扫描束。匹配窗口为正负 20 毫秒，三帧点云分别过期、匹配和等待。](./docs/scan-projection.svg)](./scripts/offline_scan_demo.py)

<details>
<summary>缺少 Python 模块或想固定版本？</summary>

示例使用 NumPy、`rclpy`、`geometry_msgs`、`nav_msgs`、`sensor_msgs`、`sensor_msgs_py`、`std_msgs` 和 `tf2_ros`。若出现 `ModuleNotFoundError`，先确认已加载当前 ROS 2 发行版的环境，并使用与之匹配的 Python 解释器。

若要复现某次发布，把克隆命令中的 `real_robot` 换成 [Releases](https://github.com/772240177/g1_real_robot_nav/releases) 中对应的标签。脚本在内存中处理消息，不启动 ROS 节点，也不发送运动指令。

</details>

## 从传感器到导航目标

| 任务 | 数据流 | 从这里读代码 |
| --- | --- | --- |
| 生成二维扫描 | FAST-LIO 输出 `/cloud_registered_body` 和 `/Odometry`。投影节点校正倒装方向、水平化点云，输出 `/scan` 和 `/odom_2d` | [投影与时间匹配](./scripts/pc2_to_scan.py) |
| 建图与定位 | SLAM Toolbox 建图。保存地图后，由 Map Server 和 AMCL 提供地图与定位 | [建图脚本](./scripts/mapping_real_relay.sh) · [导航启动文件](./src/me_nav2_bringup/launch/my_nav2_launch.py) |
| 规划与避障 | Nav2 规划路径，DWB 生成局部速度，Collision Monitor 处理选中的速度指令 | [Nav2 参数](./src/me_nav2_bringup/config/nav2_params.yaml) |
| 接入 G1 | Pad 与导航共用速度选择器。运动桥检查授权、速度上限和命令超时，再调用 Unitree SDK2 | [选择器](./src/me_nav2_bringup/me_nav2_bringup/pad_cmd_selector.py) · [运动桥](./src/G1/g1_cmd_vel_bridge/) |
| 发送目标 | App 支持目标、状态和取消。语音入口通过 ASR 和 Qwen3 选择预设地点 | [App 网关](./src/me_nav2_bringup/me_nav2_bringup/app_nav_gateway.py) · [语音助手](./src/g1_openclaw_agent_qwen3_8b.py) |

## 真机部署

目标环境为 **Ubuntu 22.04、ROS 2 Humble、Unitree G1 和 Livox MID-360**。默认构建关闭 SDK2 适配器。硬件部署需要单独编译运动桥，并准备现场地图和网络配置。

> [!WARNING]
> 运动桥启动时默认关闭运动授权。首次调试请清空场地，由操作员持原装手柄准备接管。退出导航进程后，常驻运动桥仍可能运行。请先阅读[停止与安全操作](./docs/g1-deployment.md#停止与安全操作)。

[构建与 SDK2](./docs/g1-deployment.md#构建) · [建图](./docs/g1-deployment.md#真机建图) · [导航](./docs/g1-deployment.md#真机导航) · [App 与 Web](./docs/g1-deployment.md#app-与-web-接口) · [语音助手](./docs/g1-deployment.md#语音助手) · [故障排查](./docs/g1-deployment.md#常用诊断)

## 验证与贡献

| 检查 | 如何复现 | 覆盖范围 |
| --- | --- | --- |
| [GitHub Actions](./.github/workflows/navigation-checks.yml) | 推送到 `real_robot`、`develop` 或提交 PR | 子模块映射、脚本语法和 5 项导航配置检查 |
| [速度选择器测试](./tests/test_pad_cmd_selector.py) | 加载 ROS 2 后执行 `python3 tests/test_pad_cmd_selector.py -v` | 异常值处理、横向限幅和 Pad 优先级 |
| [离线投影示例](./scripts/offline_scan_demo.py) | `python3 scripts/offline_scan_demo.py` | 合成点云、时间匹配、过滤和扫描束位置 |

本版在 ROS 2 Jazzy 上完成了上述离线示例和速度选择器测试。Humble 全工作空间构建和 G1 真机导航需要单独验证。

欢迎提交 [Issue](https://github.com/772240177/g1_real_robot_nav/issues) 或 PR。请注明版本或提交号、ROS 2 发行版、复现命令、预期结果和实际输出，并区分合成数据、录包回放和真机测试。涉及运动控制的改动请附上回归测试，分享日志前请移除敏感信息。

## 许可证

仓库根目录采用 [MIT 许可证](./LICENSE)。第三方依赖和各子模块遵循各自的许可证。
