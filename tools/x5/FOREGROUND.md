# X5 定位与轨迹回放

## X5 启动定位

将 `x5-XXXXXXXX` 换成部署目录名。以下 X5 命令均在此目录执行。

```bash
cd ~/xingji-releases/x5-XXXXXXXX && ./start-bench
```

## X5 查看日志

```bash
journalctl --user -b -u x5-xingji-rt -n 50 -f -o cat
```

## X5 查看里程计

```bash
source ./env.bash
ROS_DOMAIN_ID=0 ros2 topic echo /xingji/odomimu --no-arr
```

## X5 手动启动 ROS 2 节点

相机和 IMU 已运行时使用，与 `start-bench` 二选一。

```bash
source ./env.bash
ROS_DOMAIN_ID=0 ros2 launch xingji_vio stereo.launch.py
```

## X5 开启特征预览

后台定位运行时执行，按 `Ctrl+C` 停止。

```bash
systemctl --user stop x5-xingji-rt.service
./run-live --diagnose
```

在 RViz 勾选「前端特征点」。

## 电脑查看实时轨迹

电脑命令在仓库根目录执行。

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 rviz2 -d tools/x5/realtime/x5-live-path.rviz
```

## 电脑回放最近一次轨迹

```bash
./tools/x5/realtime/replay-trajectory
```

## 电脑回放本地轨迹，2 倍速

```bash
./tools/x5/realtime/replay-trajectory /实际路径/trajectory.bin --speed 2
```

## X5 停止后台定位、相机和 IMU 代理

```bash
systemctl --user stop x5-xingji-rt.service
systemctl --user stop x5-stereo-camera.service x5-px4-dds-agent.service
```
