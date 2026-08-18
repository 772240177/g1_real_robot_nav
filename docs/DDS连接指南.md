# G1 DDS 连接指南（VMware 双网卡）

## 固定网络分工

- `ens33`：VMware NAT（VMnet8），只获取 `192.168.112.x`，负责互联网。
- `ens37`：桥接到电脑的物理有线网卡，固定为 `192.168.123.101/24`，只连接 G1。
- G1：`192.168.123.164`。

两块虚拟网卡绝不能同时拥有 `192.168.123.101`。否则 Linux 的路由可能看似正确，DDS/ARP 回包仍会在两块网卡之间漂移，表现为“一个终端有数据，另一个终端没有数据”。

当前 NetworkManager 配置已经修正。重启虚拟机后先检查：

```bash
ip -br address
ip route get 192.168.123.164
```

必须类似：

```text
ens33  UP  192.168.112.x/24
ens37  UP  192.168.123.101/24
192.168.123.164 dev ens37 src 192.168.123.101
```

如果 ens33 再次出现 `192.168.123.101`，执行：

```bash
nmcli connection modify netplan-ens33 \
  ipv4.method auto ipv4.addresses '' ipv4.gateway '' ipv4.routes '' \
  ipv4.never-default no

nmcli connection modify 'Profile 1' \
  connection.interface-name ens37 ipv4.method manual \
  ipv4.addresses 192.168.123.101/24 ipv4.gateway '' ipv4.routes '' \
  ipv4.never-default yes

nmcli connection up netplan-ens33
nmcli connection up 'Profile 1'
```

不要再手动执行 `dhclient ens33`、`netplan apply`、重启 NetworkManager 或反复关闭网卡。NetworkManager 会自动为 ens33 获取 NAT 地址。

## G1 的 CycloneDDS Peer

G1 上的 Peer 地址应指向虚拟机的 G1 网卡：

```bash
ssh unitree@192.168.123.164
grep -n "Peer" /home/unitree/cyclonedds_ws/cyclonedds.xml
```

应看到 `192.168.123.101`。如果不是，修改 XML，并重启真正的雷达/DDS 发布程序；只重启 `ros2 daemon` 不会让已运行的发布程序重新读取 XML。

## 每次连接 G1

每一个新终端都执行同一套环境，不能依赖某个旧 VSCode 终端残留的环境变量：

```bash
cd ~/Lidar_nav2_ws
source scripts/setup_g1_ros.sh
ros2 daemon stop 2>/dev/null
ros2 daemon start
```

验证：

```bash
ip route get 192.168.123.164
ros2 topic list | grep utlidar
ros2 topic hz /utlidar/cloud_livox_mid360   # 约 10 Hz
ros2 topic hz /utlidar/imu_livox_mid360     # 约 200 Hz
```

如果一个终端能收到而另一个不能，先在两个终端重新执行 `source scripts/setup_g1_ros.sh`，再检查 `ip -br address`。不要通过清理 `/dev/shm` 或 `pkill -9 -f ros` 掩盖双网卡配置错误。

## 建图

```bash
cd ~/Lidar_nav2_ws
./scripts/mapping_real_relay.sh
```

新终端：

```bash
cd ~/Lidar_nav2_ws
source scripts/setup_g1_ros.sh

rviz2 -d install/gld_robot_description/share/gld_robot_description/rviz/nav2_new.rviz
```

## 保存地图导航

```bash
cd ~/Lidar_nav2_ws
./scripts/motion_bridge_real.sh
```

保持上述终端运行，需要导航时在新终端执行：

```bash
cd ~/Lidar_nav2_ws
./scripts/nav2_real.sh
```

`motion_bridge_real.sh` 持有唯一的 Pad/Nav2 共享运动桥。`nav2_real.sh` 只启动 FAST-LIO、二维投影、地图、AMCL、避障和导航，然后等待在 RViz 中设置 `2D Pose Estimate`；它不会创建或关闭运动桥。完成 TF、定位和代价地图检查前，不要在导航模式执行 `arm_motion.sh`。

在 `nav2_real.sh` 终端按 `Ctrl+C` 只停止导航，Pad 仍可使用；在 `motion_bridge_real.sh` 终端按 `Ctrl+C` 才会关闭共享运动桥。
