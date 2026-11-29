# 在 PC 上为 RDK X5 构建 OpenVINS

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

本地 `bundle/` 含可执行文件、私有 Ceres 库、示例配置及 ROS 启动文件。部署不会替换板上的已有版本，也不会启动节点。只加载准备运行的那个版本。

## 板端检查和启动

```bash
# 使用 deploy.sh 最后一行打印的实际命令来加载环境，例如 source /home/sunrise/openvins-releases/x5-XXXXXXXX/env.bash
ros2 pkg prefix ov_msckf
ros2 pkg executables ov_msckf
ros2 launch ov_msckf subscribe.launch.py --show-args
```

第一条应指向刚上传的目录；第二条应列出 `run_subscribe_msckf`。

飞控 DDS Agent 已在线时，可以在 X5 用以下命令检查 OpenVINS 的飞控 IMU 输入。

```bash
export ROS_DOMAIN_ID=0
ros2 launch ov_msckf subscribe.launch.py use_px4_imu:=true
```

出现 `Received first PX4 IMU sample` 表示估计器已收到首帧。按 `Ctrl+C` 退出。不传 `use_px4_imu` 时，节点使用配置里的标准 ROS IMU 话题。PX4 模式保留消息的采样戳和前、右、下（FRD）机体系。运行双目定位前，将左右图像戳与 IMU 戳统一到同一时基，使用相对该 FRD 坐标系的相机外参。准备好实机配置后运行以下命令。

```bash
ros2 launch ov_msckf subscribe.launch.py \
  use_px4_imu:=true config_path:="$HOME/vio_config/x5_fc/estimator_config.yaml" rviz_enable:=false
```

该实机 YAML 不由编译生成；随包的 EuRoC 参数只能作启动检查，不能替代实机标定。
