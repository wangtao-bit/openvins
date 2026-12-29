# 行迹 Xingji VIO

面向 RDK X5 的双目视觉惯性定位工程。相机提供带时间戳的左右图像，PX4 通过 uXRCE-DDS 提供 IMU 数据。桌面回放和板端 ROS 2 节点使用同一套 C++17 估计代码。

[构建与部署](tools/x5/README.md) · [架构与迁移](docs/migration.md) · [E26 复测](tools/x5/stereo_ab/E26_REPORT.md) · [来源与许可](NOTICE.md)

## 在电脑上回放

依赖 CMake、Ninja、C++17、Eigen、Ceres、OpenCV（含 ArUco）、Boost 与 Python 3。回放不要求连接相机或安装 ROS。建议在仓库根目录使用独立的构建目录。

```bash
cmake -S . -B build/host -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS_RELEASE='-O1 -DNDEBUG'
cmake --build build/host -j3
ctest --test-dir build/host --output-on-failure
build/host/xingji_replay --help
```

将 `DATASET` 指向已解码的 X5 双目录包目录。每组数据包含 `cam0/<纳秒>.bmp`、`cam1/<纳秒>.bmp` 和 `imu0.csv`。七列 IMU 输入为测量时间戳、三轴角速度和三轴比力。可选的 PX4 字段及实验分组见[回放指南](tools/x5/stereo_ab/README.md)。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
output=$(mktemp -d)
build/host/xingji_replay config/x5_fc_rt/estimator_config.yaml "${DATASET:?请设置录包目录}" E26 "$output/E26"
```

使用与采集硬件匹配的 YAML。对过山车 OAK-D 数据使用该录包自己的标定，不能移植 X5 的时差或外参。

| 文件 | 用途 |
|---|---|
| `travel.tum`、`travel.csv` | 相机频率的运动位姿和修正来源 |
| `local.tum`、`local.csv` | 低速局部位姿 |
| `drift.csv` | 滤波状态、观测、停发与重置记录 |
| `frames.csv`、`matches.csv` | 前端匹配与各阶段耗时 |

## X5 实机

从仓库根目录运行 `bash tools/x5/build.sh` 交叉编译。首次使用请先按[板端构建说明](tools/x5/README.md)准备 sysroot。构建与部署分开。ROS 2 软件包为 `xingji_vio`，可执行文件为 `xingji_node`。

- 新 ROS 2 入口为 `ros2 launch xingji_vio stereo.launch.py`，默认命名空间为 `/xingji`。使用 `namespace:=ov_msckf` 可对接旧话题。
- 已有设备可继续使用发布目录里的 `start-bench` 和 `run-live`，其中的服务、互斥锁、话题和日志目录与现有工具兼容。两种入口选一种运行。
- 回放指定 E26 会选择实验功能。板端仍以原 YAML 开关为准，不会自动切换飞控输入。

## 来源

行迹基于 [OpenVINS](https://github.com/rpng/open_vins) 开发，采用 [GNU GPL v3](LICENSE)。上游作者、论文和修改记录见 [NOTICE.md](NOTICE.md)。
