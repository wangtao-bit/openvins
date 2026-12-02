# X5 实录复核工具

正式启动及中文逐帧日志见 [前台操作说明](../FOREGROUND.md)。以下工具用于已有数据，不参与实时估计。

## 在板上回放已经准备好的窗口

若已经有转换好的回放输入（`cam0/`、`cam1/` 中按曝光纳秒命名的 PNG、`imu0.csv`、估计器及其引用的标定 YAML），可把本目录的 `run-case` 复制到 X5。`CASE` 指转换后的目录，不是只有逐帧日志的 `ov-shake-*`。`RUN` 必须是尚不存在的输出目录。停止同板实时定位以免争用 CPU；以下回放只使用本机的隔离 ROS 域：

```bash
RELEASE=/home/sunrise/openvins-releases/x5-rt-4l44kv
./run-case "$RELEASE" "$RELEASE/bin/run_subscribe_msckf" "$RELEASE/player-1x.py" "$CASE" "$RUN"
```

回放保留 `pose.csv`、收发时序、程序与输入配置指纹。需要检查原始 ROS 2 sqlite3 包而非回放时，在已加载 ROS 2 和 `px4_msgs` 的环境运行 `python3 tools/x5/profile/audit-recorded-bag.py "$BAG" "$OUT"`；`OUT` 为新的输出目录。这项检查只核对输入，不给定位精度打分。

## 对已有实录做原速复核（无需重新录制）

以下命令在本机仓库根目录执行。`WINDOW` 指板端 `--diagnose` 保存的现场目录，`RUN` 指同一窗口 **1×** 回放的结果目录，二者不是同一个目录。需要系统 Python 的 NumPy、SciPy。各命令只读输入，不修改标定。

```bash
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
p=tools/x5/profile
/usr/bin/python3 "$p/check-fault-window.py" "$WINDOW" "$RUN" --max-latency-ms 100
/usr/bin/python3 "$p/queue-budget.py" "$WINDOW/frames.csv" --last 30 --target-hz 30
/usr/bin/python3 "$p/compare-fault-queue.py" "$WINDOW" "$RUN"
```

- 第一条核对现场实段的每一个双目曝光、IMU 原始时间戳、接收数量、位姿实际写出与独立订阅。除了 P95，还检查尾帧延迟；不通过返回非零。截取运动中段后人工补的静止前导只用于让节点启动，不会恢复现场的初速、倾角或偏置。即使只看短窗内的**相对位移**，也不能据此给现场精度打分。验定位精度需从真实初始化历史连续回放，并对齐独立参考；吞吐和延迟可用故障窗单独验。不要给在线估时差的版本传固定时差。历史固定时差程序的回顾结果不能代替新版本验收。
- 第二条要求原先**串行补点**的 `frames.csv` 和旁边的 `frames.csv.stages.csv`。`dequeue_hz` 是实测；`original_schedule_model` 是假设补点与上一帧重叠的估算，不是改造后的板端吞吐。
- 第三条要求 `WINDOW` 保留原始溢出的 `complete.txt`、`pairs.csv` 和 `frames.csv`。它按左目曝光时间匹配溢出前最后处理的 30 对，要求 `RUN` 包含按原顺序处理的整个实录窗口。将 `incident` 与 `replay_same_exposures` 的队列深度、等待时间（每 10 帧的中位数）对照；`replay_final_30` 是回放末尾，不能代替原故障区间。退出码 0 **只表示数据可比**；板端原速、不跳帧及延迟仍用第一条检查。

若已有棋盘 PnP 参考，`LEFT`、`RIGHT` 必须是同一静止棋盘坐标系下的 IMU 位姿，`IMU_CSV` 中是同一时钟下的 `timestamp_ns,wx,wy,wz`（rad/s）。`RUN_A`、`RUN_B` 需含 `player-1x.py` 写出的 `cam-stages.csv`、`pose.csv` 和估计器的逐帧及实际 DDS 写出记录：

```bash
/usr/bin/python3 "$p/check-target-clock.py" "$IMU_CSV" "$LEFT" --offsets-ms 0 6.573 10 14 18
/usr/bin/python3 "$p/compare-stereo-target.py" "$LEFT" "$RIGHT" "$RUN_A" "$RUN_B"
```

时差符号是 `t_IMU = t_camera + offset`。第一条按候选时差比较视觉转角与陀螺积分的残差；弱激励、匀速旋转或缺口不能用来选定时差。联合标定的 6.573 ms 初值与实验先验标准差 2.5 ms 不是同一参数；后者不是实测的 IMU 噪声。第二条取各次回放共有的曝光：左目对估计曝光差小于 1 µs、右对左小于 1 ms。只用首个共同曝光后的 1 秒做刚体对齐，不拟合尺度，分别按两目报告后续误差和样本数。
