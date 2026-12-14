# Unitree G1 Navigation

[![Navigation checks](https://github.com/772240177/g1_real_robot_nav/actions/workflows/navigation-checks.yml/badge.svg?branch=real_robot)](https://github.com/772240177/g1_real_robot_nav/actions/workflows/navigation-checks.yml)
[中文](./README.md) · [Offline demo](#run-the-offline-demo) · [G1 deployment guide (中文)](./docs/g1-deployment.md) · [Releases](https://github.com/772240177/g1_real_robot_nav/releases) · [Issues](https://github.com/772240177/g1_real_robot_nav/issues)

This ROS 2 workspace converts point clouds from an inverted Livox MID-360 on the Unitree G1 into 2D scans for Nav2. Use SLAM Toolbox to build a map, localize with AMCL, and send goals from RViz, an app or a voice interface.

## G1 navigation app · Field recording

Watch the corner on the left. As the app updates the estimated pose during relocalization, the red LiDAR returns line up with the black walls on the map.

![G1 navigation app recording showing a pose update and the alignment of LiDAR returns on a local occupancy grid.](./docs/g1-app-relocalization.gif)

*Cropped screen recording at 1.25× speed with a wait removed. The jump in the marker shows a pose correction. The robot itself is off camera.*

## Run the offline demo

**No robot required.** The example runs the project’s scan projector on synthetic data. Start in a terminal with ROS 2 Jazzy installed. The example runs in memory without submodules, a workspace build, a ROS node or a hardware connection.

```bash
git clone --depth 1 --branch real_robot https://github.com/772240177/g1_real_robot_nav.git
cd g1_real_robot_nav
source /opt/ros/jazzy/setup.bash
python3 scripts/offline_scan_demo.py
```

Expect one warning about a stale cloud, followed by

```text
Scans=1 stale=1 pending=1 beams=3 nearest=2.00m
```

The projector drops the cloud at −30 ms, matches the one at +10 ms and queues the one at +50 ms for later odometry. The match window is ±20 ms. After removing body, ground and isolated returns, the scan contains three adjacent beams from an obstacle 2 m ahead and to the left.

[![Synthetic scan with three beams at 2 m. Of three clouds, one is stale, one matches within 20 ms, and one awaits new odometry.](./docs/scan-projection.svg)](./scripts/offline_scan_demo.py)

The example needs NumPy, `rclpy`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `sensor_msgs_py`, `std_msgs` and `tf2_ros`. For a reproducible checkout, replace `real_robot` in the clone command with a [release tag](https://github.com/772240177/g1_real_robot_nav/releases).

## Explore the stack

| Component | What it does |
| --- | --- |
| [Scan projection](./scripts/pc2_to_scan.py) | Matches FAST-LIO body clouds to odometry, corrects the inverted mount and produces `/scan` and `/odom_2d`. |
| [Mapping](./scripts/mapping_real_relay.sh) and [navigation](./src/me_nav2_bringup/launch/my_nav2_launch.py) | Uses SLAM Toolbox for mapping, AMCL for localization and Nav2 with DWB for local control. |
| [Velocity selection](./src/me_nav2_bringup/me_nav2_bringup/pad_cmd_selector.py) and [G1 bridge](./src/G1/g1_cmd_vel_bridge/) | Selects between Pad and Nav2 input. The autonomous path passes through Collision Monitor before reaching the SDK2 bridge. |
| [App gateway](./src/me_nav2_bringup/me_nav2_bringup/app_nav_gateway.py) and [voice assistant](./src/g1_openclaw_agent_qwen3_8b.py) | Forwards app requests to Nav2 and maps spoken requests to configured destinations. |

## Hardware and validation

The deployment target is Ubuntu 22.04 with ROS 2 Humble, a Unitree G1 and a Livox MID-360. The SDK2 adapter is disabled in a fresh default build. See the [build instructions](./docs/g1-deployment.md#构建) for the SDK2 option and submodule path.

> [!WARNING]
> The motion bridge starts disarmed and can stay active after Nav2 exits. Read the [stop procedure](./docs/g1-deployment.md#停止与安全操作) before hardware tests. Keep the test area clear and have an operator ready with the original controller.

[CI](./.github/workflows/navigation-checks.yml) checks submodule mappings, script syntax and five configuration tests. Run `python3 tests/test_pad_cmd_selector.py -v` in a sourced ROS 2 environment to check invalid input, lateral limits and manual priority. The demo and selector tests have run offline on Jazzy. A full Humble build and G1 hardware validation remain separate steps.

Include the commit, ROS distribution, reproduction steps and expected and observed outputs when [reporting an issue](https://github.com/772240177/g1_real_robot_nav/issues). Indicate whether you used synthetic data, a recording or a robot.

[MIT license](./LICENSE) · [Archived four-wheel platform notes](./docs/four-wheel-archive.md)
