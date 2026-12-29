# 行迹 Xingji VIO

## X5 启动定位

首次使用先[编译部署](tools/x5/README.md)。把 `x5-XXXXXXXX` 换成部署时显示的目录名。

```bash
cd ~/xingji-releases/x5-XXXXXXXX && ./start-bench
```

## 电脑查看实时位置

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
ros2 topic echo /xingji/odomimu --field pose.pose.position
```

## 电脑查看三维轨迹

在仓库根目录执行。

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 rviz2 -d tools/x5/realtime/x5-live-path.rviz
```

## X5 停止定位

```bash
systemctl --user stop x5-xingji-rt.service
```

[ROS 2 启动、日志与轨迹回放](tools/x5/FOREGROUND.md) · [录包](tools/x5/RECORD-LONG.md) · [E26 离线运行](tools/x5/stereo_ab/README.md) · [重复回位测试](tools/x5/repeatability/README.md)

[架构](docs/migration.md) · [上游来源与修改记录](NOTICE.md) · [GPL v3](LICENSE)
