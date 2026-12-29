# X5 录包

将 `x5-XXXXXXXX` 换成部署目录名。每次只选一种录制方式。

## X5 只启动相机和 IMU

已启动定位时跳过。

```bash
if ! systemctl --user is-active --quiet x5-px4-dds-agent.service; then
  systemd-run --user --unit=x5-px4-dds-agent --collect "$HOME/uav-usb-dds/start-agent"
fi
systemctl --user start x5-stereo-camera.service
```

## X5 短录 12 秒，含定位结果

先启动定位，等里程计持续输出。

```bash
cd ~/xingji-releases/x5-XXXXXXXX && ./record-shake 12
```

## X5 长录双目和 IMU

```bash
cd ~/xingji-releases/x5-XXXXXXXX && ./record-long check && ./record-long start
```

查看状态

```bash
./record-long status
```

停止并保存

```bash
./record-long stop
```

## 电脑直录双目和 IMU

在仓库根目录执行，按 `Ctrl+C` 停止。

```bash
X5_RELEASE=/home/sunrise/xingji-releases/x5-XXXXXXXX ./tools/x5/realtime/record-to-pc
```

长录和直录默认保存到录制端的 `~/xingji-recordings/`。要录下初始化，等「订阅已就绪」后再在 X5 启动定位。

## 电脑解码 JPEG 录包

```bash
./tools/x5/realtime/record-to-pc --decode ~/xingji-recordings/实际目录名
```

## X5 采集联合标定数据

先启动双目和 IMU，使用已安装的标定脚本。

```bash
source /opt/ros/humble/setup.bash
source ~/uav-usb-dds/install/local_setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 OPENBLAS_NUM_THREADS=1
python3 -u ~/x5-kalibr/record_joint.py "$HOME/imucam-$(date +%Y%m%d-%H%M%S)" 60
```
