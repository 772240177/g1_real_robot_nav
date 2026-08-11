以后按“两个网卡各管一个网络”的方式连接最稳定。
一次性配置
VMware：
网卡 1 → NAT（VMnet8），对应虚拟机 ens33
网卡 2 → 桥接到电脑的物理有线网卡，对应 ens37
不要使用“自动桥接”
虚拟机 Netplan 推荐配置，假设为 G1 保留 192.168.123.110：
network:
  version: 2
  renderer: NetworkManager
  ethernets:
    ens33:
      dhcp4: true
    ens37:
      dhcp4: false
      addresses:
        - 192.168.123.110/24
      optional: true
注意：
.110 只是示例，必须先和同事确认这个 IP 永久留给你。
ens37 不配置网关和 DNS。
ens33 必须删除现在的 192.168.123.101，只保留 NAT 的 192.168.112.x。
配置后执行一次：
sudo netplan generate
sudo netplan apply
G1 的 CycloneDDS Peer 改成虚拟机的新固定地址：
ssh unitree@192.168.123.164
sed -i 's|192.168.123.100|192.168.123.110|g' \
  /home/unitree/cyclonedds_ws/cyclonedds.xml
修改后需要重启真正的雷达/DDS发布程序；不知道具体服务名时，直接重启 G1 最可靠。仅执行 ros2 daemon restart 不会让已经运行的雷达发布程序重新读取 XML。
以后每次连接
插好 G1 网线，确认 VMware 两张虚拟网卡均为“已连接”。

检查路由：

ip route get 192.168.123.164
必须显示类似：
192.168.123.164 dev ens37 src 192.168.123.110
检查通信：
ping 192.168.123.164
ssh unitree@192.168.123.164
加载 ROS 环境：
source ~/Lidar_nav2_ws/scripts/setup_g1_ros.sh
ros2 daemon stop 2>/dev/null
ros2 daemon start
验证数据：
ros2 topic hz /utlidar/cloud_livox_mid360
ros2 topic hz /utlidar/imu_livox_mid360
应分别稳定在约 10 Hz 和 200 Hz，连续观察至少一分钟。
启动建图：
./scripts/mapping_real_relay.sh
新终端：
rviz2 -d ~/Lidar_nav2_ws/install/gld_robot_description/share/gld_robot_description/rviz/nav2_new.rviz
建图过程中不要再执行 netplan apply、systemctl restart NetworkManager、dhclient 或关闭网卡，否则 DDS 和 FAST-LIO 都需要重新启动。





# 重启ens33网卡
sudo ip link set ens33 down
sudo ip link set ens33 up
# 调用DHCP自动从VMnet8(NAT)获取IP
sudo dhclient ens33


# 只执行一次
sudo systemctl restart NetworkManager
sudo netplan apply
sudo dhclient ens33

ssh unitree@192.168.123.164

核心：
# VM本地
source ~/Lidar_nav2_ws/scripts/setup_g1_ros.sh
ros2 daemon stop 2>/dev/null && ros2 daemon start

# G1 (SSH)
sed -i 's|<旧IP>|192.168.123.100|g' /home/unitree/cyclonedds_ws/cyclonedds.xml
ros2 daemon stop && ros2 daemon start

# 验证
ros2 topic list | grep utlidar


ros2 topic hz /utlidar/cloud_livox_mid360
ros2 topic hz /utlidar/imu_livox_mid360






oh my zsh











# 清理
pkill -9 -f "ros|fast_lio|slam|rviz|relay|lio_interface|sensor_scan|robot_desc|odom_tf" 2>/dev/null
sleep 2
rm -rf /dev/shm/cyclonedds_*
source ~/Lidar_nav2_ws/scripts/setup_g1_ros.sh
ros2 daemon stop 2>/dev/null && ros2 daemon start

# 验证能收到 G1 数据（topic 名要对）
ros2 topic hz /utlidar/cloud_livox_mid360
# 应该是 ~10Hz

ros2 topic hz /utlidar/imu_livox_mid360
# 也必须持续输出频率

# Ctrl-C 退出后启动建图
./scripts/mapping_real_relay.sh



pkill -9 -f "fast_lio|slam|rviz|static_transform|pc2_to_scan" 2>/dev/null
sleep 2; rm -rf /dev/shm/cyclonedds_*
source ~/Lidar_nav2_ws/scripts/setup_g1_ros.sh
ros2 daemon stop 2>/dev/null && ros2 daemon start
./scripts/mapping_real_relay.sh




# 新终端
rviz2 -d ~/Lidar_nav2_ws/install/gld_robot_description/share/gld_robot_description/rviz/nav2_new.rviz
