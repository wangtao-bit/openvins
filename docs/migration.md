# 行迹架构与迁移

以仓库提交 `9fb60f6` 的 E26 为对照。工程保留原来的视觉与惯性数学模型，重新组织代码与程序边界。旧报告的源码相对路径和板端版本号只描述当时的版本。原三个 ROS 包的清单和旧版项目说明可从上述提交查阅。

## 运行路径

```mermaid
flowchart LR
  A[ROS 2 图像和惯性回调] --> C[有序测量]
  B[桌面录包读取] --> C
  C --> D[视觉前端]
  D --> E[初始化]
  E --> F[惯性传播与观测更新]
  F --> G[低速恢复与运动位姿]
  G --> H[ROS 2 发布]
  G --> I[回放文件与诊断]
```

头文件位于 `include/xingji/`，实现位于 `src/`。目录按职责组织，CMake 在 [Engine.cmake](../cmake/Engine.cmake) 列出各模块的源文件。新增实现只登记一次。桌面回放和板端使用不同的平台依赖与编译开关，不共享二进制对象。

| 编译模块 | 主要职责 | 关键入口 |
|---|---|---|
| foundation | 惯性预积分、状态块、基础日志 | `imu/`、`model/`、`diagnostics/` |
| tracking | 相机模型、角点、双目和跨帧关联、三角化 | [OpticalFlowTracker](../src/tracking/optical_flow_tracker.cpp)、[Triangulator](../src/tracking/triangulator.cpp) |
| bootstrap | 静止或动态启动、初始姿态和偏置、Ceres 因子 | [Bootstrapper](../src/bootstrap/bootstrapper.cpp) |
| filter | 状态增广与边缘化、惯性传播、MSCKF、SLAM 和零速更新 | [FilterMath](../src/filter/filter_math.cpp)、[ConstraintUpdate](../src/observation/constraint_update.cpp) |
| motion | 视觉支持、静止证据、运动与航向估计 | [ObservationMonitor](../src/motion/observation_monitor.cpp)、[MotionPoseTracker](../src/motion/local_pose_tracker.cpp) |
| pipeline | 管理时序、调用各阶段、组织输出 | [FusionEngine](../include/xingji/pipeline/fusion_engine.hpp) |
| simulation | 仿真器、样条和初始化仿真 | [simulation](../src/simulation/) |

## C++ 接入

| 旧入口 | 当前入口 |
|---|---|
| `ov_core` | `xingji::sensing` |
| `ov_type` | `xingji::model` |
| `ov_init` | `xingji::bootstrap` |
| `ov_msckf` | `xingji::fusion` |
| `VioManagerOptions`、`VioManager` | `PipelineConfig`、`FusionEngine` |
| `feed_measurement_imu` | `ingest_imu` |
| `prepare_ordered_camera`、`feed_measurement_camera` | `prepare_stereo`、`process_images` |
| `FeatureDatabase`、`FeatureInitializer` | `TrackStore`、`Triangulator` |
| `State`、`StateHelper`、`Propagator` | `FilterState`、`FilterMath`、`ImuIntegrator` |

C++ 接口有变，外部代码需更新包含路径并重新编译。配置项、标定矩阵方向、测量单位、帧时间和结果文件格式沿用 E26。定位代码统一使用小写下划线文件名、`.hpp` 头文件、四空格缩进和 C++17 嵌套命名空间。第三方头文件不参与格式化。

[输入分发](../src/pipeline/input_dispatch.cpp) 负责存放 IMU 样本及准备有序图像。[视觉前端](../src/pipeline/visual_frontend.cpp) 选择跟踪方法、预测旋转并判断启动条件。[滤波周期](../src/pipeline/filter_cycle.cpp) 负责传播和观测更新。[位姿恢复](../src/pipeline/pose_recovery.cpp) 按时间顺序处理失效保护、局部位姿与运动位姿。相关的双目观测仍遵守原来的去重规则，运动位姿不替代飞控接收的原始话题。

## 应用入口与兼容性

- [回放应用](../apps/replay/) 分开处理文件读取、实验设置、校验和轨迹导出。[Profile](../include/xingji/replay/profile.hpp) 统一选择 A～D、E1G、E1～E15、E18～E26。E16、E17 为部署版本，复测沿用 E15。诊断对象仅在一次回放的当前线程有效，退出后自动解绑。
- [ROS 2 应用](../apps/ros2/) 拆分订阅、工作线程、帧处理、位姿发布、场景显示和诊断。原始输入继续使用相机和 PX4 的测量时间。运行时以有序工作线程为唯一滤波写入者。
- 兼容旧的 `cmake -S tools/x5/stereo_ab`、构建目标 `stereo_ab` 和同名可执行入口。新脚本推荐使用 `xingji_replay`。两个入口均指向同一程序。
- 发布目录提供 `ov_msckf` 包与 `run_subscribe_msckf` 的兼容入口，旧版 `subscribe.launch.py` 继续接受 `ov_enable`。环境变量优先使用 `XINGJI_CONSOLE_LANG` 和 `XINGJI_DRIFT_TRACE`，已有的 `OV_CONSOLE_LANG` 与 `OV_DRIFT_TRACE` 仍然有效。板端现有服务和目录沿用旧名，避免形成两套可同时启动的进程。
- `apps/ros2/package.xml` 仅用于独立发布目录的 ament 索引。维护者邮箱留作不可投递的占位地址，正式向 ROS 软件仓库发布前需由项目维护者填写。没有更改远程仓库地址或 Git 历史。

## 回归验收

2026-12-29 在本机使用相同标定、时间戳和 E26 实验模式复测。每组对照 `init.txt`、`pre_update.txt`、`drift.csv`、`local.tum`、`travel.tum`，共 80 份结果，内容逐字节一致。处理耗时、线程编号和运行环境信息不属于等价性判断。

| 输入 | 回放条件 | 有效位姿 |
|---|---|---:|
| X5 144857、170635、215738、214141 | 原采集标定 | 3,303 |
| 创极速光轮 | +9.5、+10、+10.5、+11、+12、+14 ms | 26,003 |
| 七个小矮人矿山车 | 同上 | 37,608 |
| 合计 | 16 组 | 66,914 |

复查任意两次 E26 运行时，将输出目录分别赋给 `BASELINE` 和 `CANDIDATE`。

```bash
python3 -Bs tools/x5/stereo_ab/verify_migration.py "$BASELINE" "$CANDIDATE"
```

主机 CTest 19 项通过，单独运行的录包工具 6 项测试通过。根目录与旧回放目录都可以构建，ARM64 节点已用本机 sysroot 链接。使用本机 Humble 解析两个启动文件，节点与 RViz 处于禁用状态。未部署、未做板端调度及飞控闭环验证。上述结果说明已测输入上的数值行为一致，不能据此推断定位精度提高。
