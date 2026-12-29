# 行迹 Xingji VIO · RDK X5 交叉编译

[架构和迁移说明](../../docs/migration.md) · [E26 回放验收](stereo_ab/E26_REPORT.md)

新构建的 ROS 2 包名是 `xingji_vio`，可执行文件为 `bin/xingji_node`。已有 X5 系统使用 `run-live` 或 `start-bench` 即可继续沿用原来的话题、锁和日志路径。直接用 `ros2 launch xingji_vio stereo.launch.py` 时默认使用 `/xingji` 命名空间。两种入口不能同时启动。

[E16 优化方案与论文详解](stereo_ab/E16_OPTIMIZATION.md) · [板端启动与旧版恢复](E16_DEPLOYMENT.md) · [定位、录制和回放](FOREGROUND.md)

目标：Ubuntu 22.04 ARM64、`/opt/ros/humble`、系统 GCC 11 开发文件。PC 上使用 Clang/LLD 生成 ARM64 指令，使用从这块板读取的头文件和库链接；不在板上运行编译器，不依赖 Docker、QEMU 或主机的 ROS 安装。产物是 ROS 2 订阅节点和启动配置，不是用于其他包二次开发的完整 colcon overlay；不包含 `ov_eval`、仿真程序或传感器驱动。

## 本地准备（首次或板子刷机后）

以下从仓库根目录执行。PC 需要 `clang++`、`ld.lld`、CMake、Ninja、Python 3、rsync、ssh、curl、dpkg-deb 和 file。SSH 应能非交互登录。默认目标为 `sunrise@192.168.0.102`；可用 `X5_SSH` 覆盖。

```bash
./tools/x5/prepare.sh
./tools/x5/build.sh
```

首次 `prepare.sh` 读板上的系统与 ROS 开发文件，并在 PC 上下载与板端 APT 索引匹配的 ARM64 Ceres 包，校验摘要后解包；不在板子上运行 apt install。所有缓存及产物默认在 `~/.cache/openvins-x5`，可用 `X5_WORK` 指定另一个绝对目录。刷机、切换板型或 ROS 版本时，使用新的缓存目录，不混用旧 sysroot。下载 Ubuntu Ports 有困难时，可设 `X5_PORTS_MIRROR` 为提供 `pool/` 的 Ubuntu Ports 镜像根地址。

X5 交叉编译使用板上 `~/uav-usb-dds/install` 的 `px4_msgs`。已有旧 sysroot 或更新板端消息包后，在 PC 运行一次 `./tools/x5/prepare-px4.sh` 即可单独同步消息头和类型支持库。

## 改代码后的日常操作（PC）

```bash
./tools/x5/build.sh       # 只编译有改动的部分；JOBS=2 可降低内存占用
./tools/x5/deploy.sh      # 可选：上传到新的 ~/openvins-releases/x5-XXXXXXXX/
```

产物在 `$X5_WORK/bundle-x5-live`（默认 `~/.cache/openvins-x5/bundle-x5-live`）。部署只创建新目录，不会启动节点。切换版本时先停止原有服务，再在 X5 上执行新发布目录中的 `start-bench`。操作见[后台启动、停止与轨迹回放](FOREGROUND.md)，将示例中的发布目录替换为本次部署路径。

实机配置 `config/x5_fc_rt` 适配 1280×640 灰度双目、旋转参数 90° 和 PX4 FRD IMU。相机与 IMU 的外参和时间偏差共同来自 `imucam-20261213-142352-kalibr/kalibr_imucam_chain.yaml`，请成套使用。板端联合录制入口为 `/home/sunrise/x5-kalibr/record_joint.py`，源码见 [record_joint.py](kalibr/record_joint.py)。

当前版本的启动、时延、静态零偏验证与局限见 [E16 验证报告](stereo_ab/E16_REPORT.md)。高速跟踪与前一版的验证细节见 [E15N 验证报告](stereo_ab/E15_REPORT.md)。在电脑上检查已结束的定位日志可运行 `python3 -B tools/x5/stereo_ab/check_live.py /路径/ov-shake-XXXXXX`。日志目录可从板端 `journalctl --user -b -u x5-openvins-rt -o cat` 中的“本次定位日志”找到。将该目录下的 `frames.csv`、`frames.csv.drift.csv`、`frames.csv.publish.csv` 一起复制到电脑即可，无需录制视频。默认筛选传播峰值角速度至少 4 rad/s 的已发布帧，加 `--gyro 0` 检查全部位姿。

## 重复回位测试

已有 `odomimu` 话题后，可使用[重复回位测试工具](repeatability/README.md)手动标记基准和各次实际回位，统计位置偏差、姿态差、重复性及窗口内漂移。实时定位与 bag 回放使用同一个订阅入口，工具仅在本地电脑运行；退出后生成含全程轨迹的 `report.png`，不修改或启动定位节点。
