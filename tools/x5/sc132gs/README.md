# RDK X5 双目 SC132GS：固定 1 ms，自动调增益

仅适用于本机两路 `sc132gs-1280p`、LINEAR、84 000 行/秒、LPWM 30 Hz 和 TROS Humble `mipi_cam` 2.5.2。插件只由[相机启动脚本](../realtime/run-camera)加载，不替换系统库或改动 OpenVINS。**本机已部署，不需要重装。**

## 板端复查

以 `sunrise` 登录 X5，飞控未解锁，保持相机和场景静止。已在定位时不必重启；如未启动，按[实机说明](../FOREGROUND.md)操作。板端当前版本说明位于 `/home/sunrise/openvins-releases/README.md`。不要和录包同时运行。执行：

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=0 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 /home/sunrise/x5-stereo-camera/sc132gs-1ms/check_1ms.py
```

检查程序先核对传感器配置，再读曝光寄存器；采样 60 帧左右图像，结束后再读一次曝光，不保存图像。两路都应为 **84 行 / 1.000 ms**。若型号、地址、曝光或图像格式不符，或采样超时，程序报错退出。查看本次相机启动日志：

```bash
journalctl --user _SYSTEMD_INVOCATION_ID="$(systemctl --user show x5-stereo-camera -p InvocationID --value)" -o cat --no-pager | grep SC132GS-1ms
```

两路应有 `ready=1`。日志的 `ISP_us` 是 ISP 设置读回，**不是传感器行数换算值**。本机请求 1000 µs 读回 82 行，请求 1024 µs 读回 84 行，因此使用后者。换驱动或相机后需重新验证。`gain` 依次为启动时模拟、传感器数字和 ISP 增益；测光目标 65，先调模拟增益（上限设为 12×，量化约 12.07×），传感器数字增益 1×，ISP 上限 2×。

**补光：** 用无频闪常亮灯均匀照亮有纹理的场景，避免直射镜头。在同一机位加灯前后复查，比较暗部占比和静态波动，同时避免高光大片饱和。静态波动是去掉各帧平均灰度后，各采样像素时间标准差的中位数；场景运动也会增大该值。不要只看平均灰度或位姿频率。补光后用[新的晃动录包](../FOREGROUND.md)检查动态跟踪；旧包不会因更改曝光而改变。

## 仅在需要重建插件时

在 X5 上准备原厂 [hobot_mipi_cam](https://github.com/D-Robotics/hobot_mipi_cam/tree/tros_2.5.2) 源码、TROS Humble、X5 相机开发库和 colcon。以下在新目录中构建，不会切换运行中的相机。使用本机已保存的补丁：

```bash
(
  set -eo pipefail
  source /opt/tros/humble/setup.bash
  work=$(mktemp -d)
  echo "构建目录：$work"
  cd "$work"
  git clone --depth 1 --branch tros_2.5.2 https://github.com/D-Robotics/hobot_mipi_cam.git src/mipi_cam
  test "$(git -C src/mipi_cam rev-parse HEAD)" = f14f6c021bc923254783a77af1f3ae1e7e958b67
  git -C src/mipi_cam apply "$HOME/x5-stereo-camera/sc132gs-1ms/stereo-1ms.patch"
  MAKEFLAGS=-j1 colcon build --merge-install --executor sequential --cmake-args \
    -DPLATFORM_X5=ON -DCMAKE_CXX_FLAGS_DEBUG=-g0 -DCMAKE_C_FLAGS_DEBUG=-g0 \
    -DCMAKE_SHARED_LINKER_FLAGS=-L/usr/hobot/lib -DCMAKE_EXE_LINKER_FLAGS=-L/usr/hobot/lib
  ldd -r install/lib/libmipi_cam_plugin.so
)
```

确认没有 `not found` 或 `undefined symbol`。如确需替换，确认飞控未解锁、设备静止、无前台定位或录制任务，按下节顺序停定位和相机。备份现用插件，再把构建目录下的 `install/lib/libmipi_cam_plugin.so` 放入 `/home/sunrise/x5-stereo-camera/sc132gs-1ms/`，**不要覆盖**相机原有的 `install/lib/`。确认相机目录下的 `run-camera` 使用本仓库的版本，再用原 `start-bench` 启动和复查。只重新启动 OpenVINS 不会让已在运行的相机重新加载插件。

## 本机回退原厂曝光（会中断定位）

确认飞控未解锁、设备静止、无前台定位或录制任务。**仅在要回退时**在 X5 执行以下命令，恢复已备份的启动脚本，保留 1 ms 插件但不再加载：

```bash
(
  set -e
  cd /home/sunrise/x5-stereo-camera
  echo '617135053294c074da4fc090a5b6def89e0b1b200e6c0a02e1e65f10ded0f6a0  run-camera.before-1ms' | sha256sum -c -
  systemctl --user stop x5-openvins-rt
  systemctl --user stop x5-stereo-camera
  install -m 755 run-camera.before-1ms run-camera
  /home/sunrise/openvins-releases/x5-E16-JXDMBkW8/start-bench
)
```

回退后曝光由原厂策略决定，不保证固定 10 ms；本次启动日志不应再出现 `SC132GS-1ms`。要重新启用，按相同停机步骤用 `sc132gs-1ms/run-camera` 替换 `run-camera`，再启动并复查。
