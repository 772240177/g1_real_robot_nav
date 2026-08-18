先启动唯一的常驻共享运动桥（不要在切换导航时关闭）：

```bash
cd ~/Lidar_nav2_ws
./scripts/motion_bridge_real.sh
```

需要导航时在新终端运行：

```bash
cd ~/Lidar_nav2_ws
./scripts/nav2_real.sh
```


RViz 打开后：
用 2D Pose Estimate 精确设置机器人实际位置和朝向。
确认激光、地图、局部代价地图和机器人位置一致。
现场清空人员，原装手柄由操作员持有，并已验证人工接管流程。

新终端执行：
cd ~/Lidar_nav2_ws
./scripts/arm_motion.sh



之后再发送 Nav2 目标点。停止 `nav2_real.sh` 只退出导航，Pad 和共享桥保持运行。
可逆暂停与彻底关闭分别为：
./scripts/disarm_motion.sh
./scripts/emergency_stop.sh

速度配置：
- Nav2 正常线速度上限：0.20 m/s（低于该速度 G1 可能不迈步）。
- 运动桥绝对线速度上限：0.30 m/s。
- Pad 线速度上限：0.30 m/s。
- 正常测试和导航使用 0.20 m/s，不要一开始就使用 0.30 m/s。
- 角速度上限保持 0.20 rad/s。

验证结果：三个相关 ROS 包构建成功，21 项测试全部通过；URDF、YAML、Shell 语法也都通过。第一次必须在空旷区域、扶持机器人并保持低速测试，原装手柄人工接管仍然是现场保障。
