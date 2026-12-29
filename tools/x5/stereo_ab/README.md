# 行迹 Xingji VIO · 双目定位回放

[架构与回归验收](../../../docs/migration.md) · 新程序为 `xingji_replay`，旧命令 `stereo_ab` 仍可用。

[E26 自适应运动恢复](E26_REPORT.md) 复核过山车停靠、重新起步与高速纵向速度修正。回放组为 `E26`，ROS 2 新开关 `stereo_adaptive_motion` 默认关闭。

[E25 快速转动后的定位恢复](E25_REPORT.md) 在 X5 原录包上核对高速补点、关键帧双目重匹配和低速航向修正。

[E24 高速弱纹理跟踪与在线航向估计](E24_REPORT.md) 在 E23 上增加可选的方向约束与低动态陀螺零偏跟踪。回放组为 `E24`，默认不影响原有配置。

[E23 运动段在线定位与累计漂移](E23_REPORT.md) 新增可选的 `pose_travel`，回放输出 `travel.csv` 和 `travel.tum`，保留 E22 局部位姿。

[E22 减速后在线局部定位](E22_REPORT.md) 使用当前和历史双目图像，输出 `local.csv` 和 `local.tum`。ROS 2 可选 `pose_local`，原 EKF 输出保持不变。

[E21 低速漂移修正与复测](E21_REPORT.md) 在 E20 基础上加了一项可选的在线速度恢复，另提供已校正双目回放的离线位置优化。

[E20 暗区遮挡对照](E20_REPORT.md) 使用原 X5 录包。回放参数组 `E20` 在 E19 基础上读取 `stereo_adaptive_equalization`，开启时由左右目共用一个原图权重，写入 `frames.csv` 的 `raw_weight`。0 表示全局均衡，1 表示使用原图。E19 和更早的参数组强制关闭。按下面的构建方法生成程序后，用同一输入分别运行 E19、E20 并执行 `compare.py`。图像预处理也作用于启动阶段，若初始化快照不同，对照脚本会拒绝汇总。

高速转动后的首尾偏差和相邻位姿对照见 [E19 验证报告](E19_REPORT.md)。静止恢复和 IMU 标定对照见 [E18 验证报告](E18_REPORT.md)。本次长包由板端 E17 录制，E18 与 E19 均在本机离线验证。

先读 [E16 优化方案与论文详解](E16_OPTIMIZATION.md) 和[当前板端操作](../E16_DEPLOYMENT.md)。历史报告按实验日期原样保留，其中的旧版板端路径在 2026 年 12 月 15 日清理后已失效。复测 E16 使用 E16 源码和配置，离线程序的高速前端参数组名仍为 `E15`。

在本机仓库根目录执行。需要 C++17、CMake、Ninja、Ceres、OpenCV（含 aruco）、Boost 和 Python 3。这个目标不依赖 ROS，不替换板端程序。

```bash
cmake -S . -B /tmp/xingji-host -G Ninja -DCMAKE_CXX_COMPILER=g++ \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE='-O1 -DNDEBUG'
cmake --build /tmp/xingji-host -j3
ctest --test-dir /tmp/xingji-host --output-on-failure
```

输入为同一目录下的 `cam0/<纳秒>.bmp`、`cam1/<纳秒>.bmp` 和 `imu0.csv`（首行表头，之后为时间戳 ns、三轴角速度 rad/s、三轴加速度 m/s²）。可以在七列之后按顺序追加 `gyro_dt_us,accel_dt_us,gyro_cal,accel_cal`，表头需带这四个列名。前两列是 PX4 陀螺仪和加速度计的积分周期（微秒），后两列为相应标定计数。旧七列文件仍可回放，无法据此识别积分周期或计数变化。按时间排序后一一配对，左右帧数不同或时间差超过 1 ms 时拒绝运行。按左图时间加标定时差送入 IMU，跳过 IMU 范围外的图像。以下示例中，只有 20:21 的录制方向相对当前标定旋转了 180°，因此两目都要转正。

```bash
set -e
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$(mktemp -d)
echo "$out"
bin=/tmp/xingji-host/xingji_replay
cfg=config/x5_fc_rt/estimator_config.yaml
for group in A B C D; do
  "$bin" "$cfg" "$HOME/x5-kalibr/imucam-20261211-202132" "$group" "$out/202132/$group" --rotate180
  "$bin" "$cfg" "$HOME/x5-kalibr/imucam-20261211-204321" "$group" "$out/204321/$group"
done
python3 tools/x5/stereo_ab/compare.py "$out/202132" "$out/204321" -o "$out/summary.csv"
```

各组同步补点，OpenCV 和动态初始化求解器都设为单线程，初始化期间前端均按 A 运行。从首次 `initialized()` 成立的下一帧开始统计。`pre_update.txt` 和 `init.txt` 分别记录首次完整视觉更新前和更新后的时刻、IMU 状态、历史位姿和协方差。含 E1G、E10～E15、E18 或 E19 时，各组必须有完全相同的更新前记录，更新后的记录在同样处理的组内仍须一致。所有对照都检查逐帧时间戳、遮挡标记和 IMU 进度。动态初始化可能存在浮点末位差异，校验失败时检查并重跑对应组。重复运行会覆盖该组输出。

## 双目恢复对照

沿用上面的 `bin`、`cfg`、`out` 和单线程环境。分别比较原始输入和右图短暂遮挡。`--right-blackout` 在统计开始后每 100 帧将序号 50 至 54（从 0 开始）的右图在内存中置黑，不改原文件、左图或 IMU。该实验检验右目失配后的恢复能力，不能模拟快速旋转的所有影响，也不能评估 X5 异步补点的实时性。

```bash
for mode in normal blackout; do
  flags=()
  if [ "$mode" = blackout ]; then flags=(--right-blackout); fi
  dst="$out/$mode"
  for group in D E1 E2; do
    "$bin" "$cfg" "$HOME/x5-kalibr/imucam-20261211-202132" "$group" "$dst/202132/$group" --rotate180 "${flags[@]}"
    "$bin" "$cfg" "$HOME/x5-kalibr/imucam-20261211-204321" "$group" "$dst/204321/$group" "${flags[@]}"
  done
  python3 tools/x5/stereo_ab/compare.py "$dst/202132" "$dst/204321" -o "$dst/summary.csv"
done
```

E1 保留 D 的两次极线检查。双目不足 10 对时启动恢复，达到 20 对停止。每帧轮选最多 15 个连续跟踪至少 3 帧、右目缺失的左目点，用当前帧双向 LK 找回。要求往返和极线误差各 ≤1 px、两目正深度、掩膜和右目间距合格。找回点用原 ID 写入当前帧，不回填历史。A 到 D 均关闭恢复，不受 YAML 默认开关影响。

E2 在 E1 基础上，对新点和恢复候选沿标定极线按逆深度搜索，用 11×11 图块的归一化相关性筛掉弱纹理和多解，再用 LK 精化。恢复允许刚完成一次跨帧跟踪的左点。跨帧 LK 使用 15×15 窗口，往返误差须 ≤1.5 px，再做原几何检查。左目剩余点少于配额一半时，暂时将两目检测配额翻倍，FAST 阈值上限为 12。仅对上一帧新检测且本帧仍存活的 ID 记录实测的首帧像素，不给找回的右点虚构历史。E2 的 `matches.csv` 只含相关性和 LK 精化筛选后的候选，不宜单看候选保留率。

E3 在 E2 基础上允许仅右目存活的 ID 反向找回左目，两个方向合计每帧最多尝试 15 次。上一帧已有至少 20 对、本帧突然跌到 10 对以下且左目候选足够补到 20 对时，首帧仍优先用 E2 的候选；持续不足时再双向搜索。

E4 在 E3 基础上限制恢复期的新增地标修正。MSCKF 内点和已用旧地标连续为零达 0.20 秒后启动，连续一个克隆窗口每帧至少有 3 个上述约束后退出，零速更新成功时重置。每帧所有新地标共享 0.02 m 位置修正预算。先做原卡方检验，超预算时降低更新权重，仍超限则拒绝该地标。预算不限制 IMU 传播、MSCKF 或旧地标的修正。

## 快速旋转后的视觉更新

对比 E1、E5、E7、E8，分别检查双目恢复、提前融合、速度恢复和高速传播。用 E1 对 E1G、E8 对 E10 隔离启动零偏保护的效果，E9 是延后一帧修正的对照。E6 用于单独测试前端组合，不是 E7 的前置步骤。

- **E5 = E1 + 提前融合**。上一帧 MSCKF 内点与已用旧地标之和不足 3 个时，从最近两个相机时刻都有左右实测的存活轨迹中，按 ID 升序补充最多 8 条。常规 MSCKF 和 SLAM 优先，总数不超过 `max_msckf_in_update`。只复制最近两帧的 4 个观测，沿用三角化、优化和卡方检验。接收后清除原轨迹的已用历史；拒绝不影响原轨迹。
- **E6 = E4 + 提前融合**。保留 E4 按连续缺少视觉支持启动的地标保护。
- **E7 = E5 + 双目运动检查和有条件的恢复**。用相邻 IMU 姿态补偿旋转及相机杆臂，用双目点估计平移，与传播位移比较。只检查间隔 10–50 ms、相对旋转不超过 0.12 rad 的帧对。每帧要求至少 6 个内点、内点率 ≥70%、覆盖 4×3 网格中至少 4 格、距离分位比 ≥1.25。运动分歧须大于 0.30 m/s 和 4 倍最大单轴速度标准差，且小于 4 m/s。

E7 要求连续 3 帧的分歧向量相对首帧变化不超过 30%。首帧及至少另一帧须有 ≥3 条提前轨迹被卡方拒绝且占比 ≥50%；其余帧若未送检，仍需有可靠双目运动且支持数 <3。这里的支持数含 MSCKF、旧地标和新增地标，每帧须 <6，三帧合计 <9。触发后只沿分歧方向增加速度协方差，附加标准差为分歧的一半、最多 0.6 m/s，冷却 0.33 秒。不直接写速度，不放宽全局卡方门限。下一帧起才启用 E4 的新地标预算，短暂遮挡本身不启动保护。双目缺失或大面积动态遮挡时不能保证恢复。

**E8 = E7 + 高速旋转附加过程噪声**。首次完整视觉更新后启用 `rapid_rotation_noise: true`。在每个 IMU 积分区间按校正后的平均角速度计算 `u = clamp(‖ω‖ - 4, 0, 16)`（rad/s）。陀螺仪和加速度计分别增加独立噪声密度 `0.001 * u` 和 `0.0005 * u * min(‖a‖, 40)`，平方后按原过程模型离散化。常规和快速预测一致，不改积分均值、零偏随机游走、视觉门限或标定。系数来自 X5 晃动回放对照，不是传感器标定结果。对照时同时检查运动中的跨帧内点、拒绝数、外部参考位置差和停稳后位移，不能只看终点离原点有多近。

**E9 = E8 + 启动加速度零偏保护**。`startup_bias_guard` 默认关闭。仅在首次完整视觉更新后的下一帧、跟踪和传播前检查一次。静态初始化和外部种子不修正。对动态初始化，令 `b` 为当前加速度零偏与 `init_dyn_bias_a` 之差的模长，`s` 为协方差沿该方向的标准差，单位均为 m/s²。只有 `s > 0.20`、`b > 0.60` 且 `b > 2 * hypot(s, 0.20)` 时才尝试更新。

以配置零偏为中心、每轴标准差 0.20 m/s² 做一次 EKF 软约束，同步更新相关状态、克隆和协方差。协方差检查失败，或预计位置、速度、姿态误差状态、陀螺零偏增量分别超过 2 cm、0.20 m/s、0.10 rad、0.02 rad/s 中任一限制时跳过。初始化已用过这一先验，这是经验性正则化，不是独立测量或 IMU 标定。它不能防止首次视觉更新本身的跳变，也不保证短时相对运动或遮挡表现改善。

仅 E9 输出 `startup.csv`。唯一一行对应首个统计帧，`dynamic` 表示动态初始化，`applied` 表示执行修正。`before_mps2`、`after_mps2` 是检查前后相对先验的偏差，`sigma_dir_mps2` 是方向标准差，`proposed_*` 是预计修正量，未计算项记为 0。它们不包括当帧后续传播和视觉更新。`compare.py` 汇总 `startup_applied`，并核对检查次数、时刻和触发条件。

**E10 = E8 + 首次有效更新的加速度计零偏保护**。E1G 在 E1 上使用同一保护。`startup_bias_regularization` 和 E9 的 `startup_bias_guard` 互斥。只检查首次实际执行 EKF 的 MSCKF 更新；无内点的帧不消耗这次机会。须同时满足动态初始化、仅 1 或 2 个通过筛选的特征、拟修正向量模长 > 0.60 m/s²、更新前沿修正方向的标准差 > 0.40 m/s²。静态初始化、外部种子和后续更新不受此保护影响。

触发时，以更新前零偏为中心，用动态初始化的 0.10 m/s² 尺度约束增量。协方差和所有相关状态一起计算，通过数值检查后才注入一次。该约束不是新观测，也不冻结后续零偏估计。`bias.csv` 中的 `proposed_step_mps2` 和 `used_step_mps2` 是拟修正和实际修正的向量模长，不是零偏值。`prior_sigma_dir_mps2` 未计算时为 0。整段没有 MSCKF 更新时仅有表头。首帧干预发生在统计段之前，必须结合两个快照检查，不能只看 `drift.csv`。

**E11 在 E10 上增加旋转后的加速度过程噪声**。本地台架默认关闭 `rotation_recovery_noise`。开启时需要同时启用 `rapid_rotation_noise` 和有序双目极线过滤。两条预测路径都用 IMU 时间，快速预测独立维护推演历史。

每次校正后的平均角速度模长超过 4 rad/s 时，重新开始计时。统计每帧通过更新的跨帧 MSCKF 特征与已有 SLAM 地标数量，排除单帧双目点和新建地标。前 120 ms 内须有一帧合计至少 6 个，否则本次旋转沿用 E10。距最近一次超阈值的时间 `t` 满足 `0.12 < t < 3` 秒，且最近一次双目更新距当前积分终点不超过 100 ms、该帧合计至少 3 个时，加速度计附加噪声密度为 `0.03 * (1 - t / 3)` m/s²/√Hz。零速更新会清除当前帧的视觉支持。此项只改变传播协方差，不直接改写位置、速度、姿态或零偏。

**E12 = E10 + 旋转辅助图块**。仅有序双目初始化后、固定标定、D 组检查启用、引导恢复关闭、两帧间隔不超过 50 ms、有有效 IMU 预测且转角超过 0.13 rad 时启用。用相机模型计算局部形变，对 15×15 图块做逆组合 LK，补偿亮度偏移。只有刚补入的 ID 在上一帧两眼都有实测点，两条跨帧轨迹和本帧极线检查也通过时，才补记上一帧的左右观测。每眼有至少 32 个候选且 OpenCV 线程数至少为 4 时，将该眼分两批并行处理，再按原顺序筛选。

**E13 = E12 + 较强的首次零偏保护**。`startup_bias_sigma` 从 0.10 调到 0.04 m/s²，保持后续更新自由。

**E14 = E13 + 单特征修正保护**。首次完整更新后，若 MSCKF 只保留一个特征且预计位置修正超过 `single_track_step_m`（0.05 m），量测协方差每次乘 4，最多六次，仍超限就拒绝。它不限制多特征联合修正、传播和旧地标更新。

**E15 = E14 + 首次修正触发门限调整**。`startup_bias_min_step` 从 0.60 降到 0.40 m/s²，保留 E10 其他触发条件。动态初始化求解器用单线程，X5 跟踪仍用 4 线程。外部 `--initial-state` 种子现在也在初始化后切到每眼 70 点的跟踪配额。旧版每眼 25 点的种子报告需重新生成。

**复测 E16** 时，使用当前源码、`config/x5_fc_rt/estimator_config.yaml` 和参数组 `E15`。参数组选择高速跟踪策略，初始化求解器由源码版本决定。新增的 `init_static_gyro_sigma` 仅在完整静止窗通过检查后生效。设为 0 可单独关闭合并均值与陀螺先验，时间换算、动态求解和零速保护仍保留。完整回退需使用旧程序及其配置。参见 [E16 验证报告](E16_REPORT.md)。

**E15N 使用 E15 配置**。它在 ARM64 上采用 NEON 加速旋转图块的双线性插值。插值索引不连续时回退标量实现。使用同一组回放参数 `E15`，不需要增加 YAML 开关。初始标量版和试验版头文件在旧版 E15N 交付包 `evidence/neon/` 中。

**X5 安装版共用的启动配置。** E10 对照和 E15 采用相同的相机标定、20° 窗口累计转角门限、0.45 秒 Ceres 求解预算及 1 个求解线程。动态初始化恢复的姿态、速度、陀螺零偏、加速度零偏协方差放大系数依次为 10、10、10、1。静态初始化没有累计角度要求。协方差恢复成功后才向滤波器提交初始化状态。

有序 ROS 2 入口按取图时的后续待处理对数判断积压。未初始化且后面还有 2 对或更多时，保留静态启动，推迟动态求解。启动追赶时只用 LK 成功点做几何拟合，RANSAC 上限 64 次。该跟踪策略持续到求解成功，成功后的首帧恢复正常路径。动态求解预算不包含协方差恢复和队列等待。实际部署以 `start-bench` 启动并静置，等首条连续位姿再做手持动作。

详见 [E15N 验证报告](E15_REPORT.md)。板上 `done_ms` 包含预处理和等待，基于原速离线流水线。正式 ROS 入口的收发另行统计。不要用离线光流耗时推算端到端发布频率。

## 直接检查板端日志

停止定位后将同一轮的 `frames.csv`、`frames.csv.drift.csv`、`frames.csv.publish.csv` 放在同一目录。电脑只需 Python 3.8 或更高版本。下例在仓库根目录执行，将 `run` 改为已下载的日志目录。

```bash
run=$HOME/ov-shake-XXXXXX
python3 -B tools/x5/stereo_ab/check_live.py "$run" --details
python3 -B tools/x5/stereo_ab/check_live.py "$run" --gyro 0 --json
```

默认严格核对每条应发位姿。只有当同一轮节点退出统计明确写出“跳过过期实时帧”时，才能用 `--expected-skips N` 指定整轮精确数量，默认 0。该值不随 `--start` 或 `--stop` 改变。保护停发单独统计，不计入过期帧。JSON 的 `protection_recorded` 为 `false` 表示旧日志缺少保护字段。

默认筛选传播峰值角速度至少 4 rad/s 的已发布帧。`--start` 包含起点，`--stop` 不含终点，按首对图像起算秒数。`--details` 显示没有跨帧视觉支持的各帧和 MSCKF 轨迹去向。过短、几何病态、深度异常和三角化成功合计等于候选数。基线、优化、门限和同时刻内点属于三角化成功之后的阶段。加计零偏变化量取相邻发布帧的估计之差，即使上一帧角速度低于门限也会使用它。这个数不能给出真实零偏。

同时显示同一时间窗内不限角速度的空档总帧数 `window_missing` 和最长连续段 `window_longest`。后者给出日志帧号、帧数和首尾图像时间差，单帧时间差为零。没有空档时为 `null`。零速更新和未发布帧会打断连续段。可借此发现急转之前的遮挡。若所选时间窗完全没有高速帧，使用 `--gyro 0`。

`--details` 还会列出所选帧中传播间隔大于 3.75 ms 的帧号和间隔，按 X5 的 400 Hz 输入取 1.5 个周期。用 `--gyro 0 --details` 检查低速段。相机边界插值可能拆分间隔，零速分支也可能跳过传播。即使没有报警，仍要核对节点接收的 IMU 总数和最大原始间隔。

参数来自 X5 晃动录包实验。对照 E10 和 E11 时，分别核对旋转中、旋转后的局部位移、停稳后游移及遮挡表现。同包双目参考与滤波器共用图像和标定，无法测出绝对定位精度。

## 真实晃动回放

沿用之前的 `bin`、`out` 和单线程环境。将 `data` 换成已提取的双目和 IMU 目录，不是原始 db3 目录。`cfg` 要指向录制时的估计器配置及配套标定，尤其不要混用重新标定前后的时间偏差。此例使用原图，不旋转、不模拟遮挡。

```bash
data=/path/to/extracted-stereo-imu
cfg=/path/to/recording-config/estimator_config.yaml
for group in E1 E1G E5 E7 E8 E9 E10 E11 E12 E13 E14 E15; do
  "$bin" "$cfg" "$data" "$group" "$out/shake/$group"
done
python3 tools/x5/stereo_ab/compare.py "$out/shake" -o "$out/shake/summary.csv"
```

可选：在每组回放命令末尾加 `--initial-state /path/to/seed.txt`，用同一帧的外部 IMU 状态替代动态初始化。文件一行 18 个空格分隔的数，依次为 `左图序号 相机时间 qx qy qz qw px py pz vx vy vz bgx bgy bgz bax bay baz`。序号按配对后的左图从 0 开始，时间单位秒，须与该图时间相差不超过 1 μs。四元数为世界系到 IMU 系的 JPL 单位四元数，位置、速度、陀螺零偏、加速度零偏分别用 m、m/s、rad/s、m/s²。回放从下一帧输入图像，不恢复历史地标、克隆或原协方差。板端估计值不是真值。

也可用 `--start-frame N` 错开图像起点，同时保留此前的 IMU 历史。`N` 是配对后从 0 开始的相机帧号，不一定是原包左图帧号；不能与 `--initial-state` 同用。不同起点分目录运行，同一起点的各组使用相同参数。比较轨迹时使用相同的参考帧和相同的有效时刻；同时检查高速段内的相对位移，避免把进入高速段前的差异当成高速段新增漂移。

`E18` 和 `E19` 沿用 `E15` 的高速前端，并读取 `stationary_recovery` 设置。当前 `config/x5_fc_rt` 已开启，早于 E18 的回放组强制关闭。用相同的配置和输入分别跑 `E15`、`E18` 即可隔离此项改动。`drift.csv` 的 `pose_valid=0` 表示暂停输出，`imu_change` 的 0、1、2 分别表示无事件、积分时序变化、标定计数变化。`stationary_reset=1` 表示双目和 IMU 确认静止后完成局部恢复。`unsupported_s` 和 `still_s` 分别记录缺少有效约束、连续静止的时间。有效约束包含跨帧 MSCKF、已使用的 SLAM 地标或零速更新。

`E19` 额外读取 `stereo_rotation_check`。X5 随包配置开启，旧配置缺少该项时默认关闭，`E18` 及更早的组强制关闭。需要 `rapid_rotation_noise` 和固定标定的有序双目跟踪。用同一份 X5 配置和输入分别跑 `E18` 和 `E19` 即可隔离这项改动。`drift.csv` 的 `rotation_points`、`rotation_inliers`、`rotation_cells` 分别记录候选点、重投影内点和内点覆盖的网格数。`rotation_residual_deg` 为拟合的旋转差角度。`rotation_disagreement=1` 表示近期有多帧分歧达到门限，只有传播角速度超过 4 rad/s 的部分才增加陀螺仪过程噪声。

历史回放按组覆盖开关。切回本次 E10 基线需同时设 `stereo_rotation_patch: false`、`single_track_step_m: 0.0`、`startup_bias_sigma: 0.10`、`startup_bias_min_step: 0.60`，其余配置保持不变。再关闭 `startup_bias_regularization` 可复现 E8。E11 的 `rotation_recovery_noise` 在 E15 中关闭。

含 E3 至 E15、E18 或 E19 任一组的对照要求各组均使用新版 `drift.csv`。汇总脚本检查时间、逐阶段计数及保护帧实际修正量，超限时报错。`max_new_step_m` 是全段 `new_landmarks` 相对 `slam`（没有该阶段时取 `msckf`）的位置差最大值，包含未保护帧，并非定位误差。`guarded_frames` 统计保护帧数，`limited` 和 `jump_rejected` 分别统计降权后接收和超预算拒绝的地标数。`active_mean_ms` 不含补点的匹配和跨帧校验，不能当作整帧耗时。

在 `drift.csv` 中按顺序检查 MSCKF 特征，以下阈值对应 X5 默认三维三角化配置：

- 初始失败 = `triangulation_bad_condition`（条件数超过 10000）+ `tri_bad_depth`（其余深度不在 0.1 至 60 m 或解无效）。前者中，旋转补偿后相对锚点的最大视线夹角小于 1° 记为 `tri_low_angle`，其中纯单目轨迹记为 `tri_low_angle_mono`。这些子集不能重复相加。
- 初始成功 `triangulated_count` = 优化后深度异常 `refine_bad_depth` + 有效横向基线不足 `refine_low_baseline`（距离与基线之比超过 40 或基线为零）+ `reprojection_tested`。
- `reprojection_tested - reprojection_passed` 是重投影 RMS 超过 2 px 的特征数，仅作诊断。实际卡方剔除 `ms_gate_rejected` 与它可能重叠；`reprojection_tested = ms_gate_rejected + msckf_used`。

## 可选：返回历史场景时修正地图位置

沿用真实晃动回放的 `bin`、`cfg`、`data` 和 `out`。要求固定内外参、固定时差和两目 `radtan` 模型。此功能默认关闭。使用新目录，避免与原始 E8 结果混用。

```bash
"$bin" "$cfg" "$data" E8 "$out/shake-map/E8" --map-relocalization
```

`map.tum` 输出时间（秒）、地图位置（m）和原始四元数 `qx qy qz qw`。`map.csv` 逐帧记录原始位置 `odom_*`、地图位置 `map_*`、两者之差 `offset_*`（m）、本帧修正量 `step_m`、原因 `reason`、通过检查的历史帧数、最少内点数和耗时 `elapsed_ms`。原始 `drift.csv` 和 `compare.py` 的统计仍是里程计结果。

角速度超过 4 rad/s 后，待其降到 1 rad/s 以下且距最后一次高速旋转至少 0.2 秒，再用当前双目图匹配旋转前的历史帧。至少两张历史帧通过双向几何检查，且连续两次采样结果一致才开始修正。每帧最多 5 mm，速率不超过 8 cm/s。未重见历史场景时不启动；匹配失效、右目遮挡、零速更新或明显静止时保持已有偏移。查看 `step_m` 判断是否发生修正，不能只看是否生成了轨迹文件。

修正只平移地图位置，不反馈给滤波器。**不要对地图位置差分求物理速度**，请使用 `drift.csv` 的 `end_v*_mps`。重定位在离线回放中同步计算，单次匹配可能超过 30 Hz 的一帧时间，尚未接入板端。

## 统计口径

- `attempted`、`recovered` 是恢复尝试和成功次数，不计入新点 `matches.csv`。`tracked` 包含找回的点，`tracked_checked = tracked - recovered + tracked_rejected`。`active_mean_ms` 仅统计有尝试的帧，含遮挡时的尝试。`longest_no_update` 只统计视觉分支中 MSCKF 内点、SLAM 使用数和新增地标数均为零的最长连续帧数。
- `longest_no_correction` 是视觉分支相对于 IMU 传播，位置修正模长 <1e-6 m 且速度修正模长 <1e-6 m/s 的最长连续帧数。有内点也可能没有可测的位置或速度修正；有修正也不代表修正正确。
- `early_candidates`、`early_used`、`early_gate_rejected` 分别统计提前送检、接收、卡方拒绝的轨迹次数。`temporal_msckf` 只统计跨不同相机时刻的 MSCKF 内点。`motion_recoveries` 统计 `recovery_sigma_mps` 非零的帧数。查看触发前后的 `motion_inliers`、`motion_disagreement_mps`、`velocity_sigma_mps` 和下一帧的实际状态修正；`select_ms` 与 `msckf_ms` 仅覆盖选点和 MSCKF 更新。
- `blackouts` 统计结束后还有图像的遮挡次数。`reached10` 为下次遮挡或录制结束前重新达到 10 对的次数，`median_frames10`、`worst_frames10` 仅统计成功事件，右图恢复首帧记为 1。`zero_pairs` 包括遮挡帧，`zero_visible` 排除遮挡帧。

- `matches.csv`：左右 LK 成功且通过原有边界检查的新匹配，计数在右目网格去重前，`update_ns` 为消费该批匹配的帧时间（常规补点使用上一帧）。A 全保留；B 在去畸变归一化坐标上用本质矩阵计算右点到极线的距离，按右相机焦距换算为像素，保留 ≤2 px；C 再从右图反向 LK，要求成功、未越界且往返误差 ≤1 px。被拒点保留左目单目观测。
- D 的新匹配与 B 相同，不做反向 LK。每次跨帧跟踪后，对当前左右共享 ID 的点再次检查极线误差。超过 2 px 或误差无效时，保留左目，剔除当前右目观测并停止其后续跟踪，不删除历史观测。`tracked_checked` 是复查前的双目观测次数，`tracked_rejected` 是剔除次数，`tracked` 和 `tracked_over2_pct` 为过滤后的数量和超限比例。汇总脚本兼容旧的 A/B/C 结果，若任一录制包含 D，则所有录制均须包含 D。
- `dlt_ok_pct`：保留匹配中，两视图 DLT 能得到有限三维点、两目深度均为正且重投影有限的比例。`dlt_reproj_median_px` 是成功点在左右原图上的双目 RMS 误差中位数。这是独立诊断，不参与过滤。
- `frames.csv`：跨帧共享 ID 的双目观测和实际 MSCKF 更新。`msckf_tri_pct` 为多帧初始三角化成功次数占尝试次数的比例，含单目轨迹；`msckf_rms_px` 按优化后、卡方门限前的每个二维观测汇总；`msckf_inliers` 统计通过门限的特征次数。无真值时这些指标不能替代轨迹误差。
