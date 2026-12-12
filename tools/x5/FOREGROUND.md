# X5 实机：OpenVINS 后台定位与轨迹回放

## 启动、停止与重启（X5）

给 X5 和 PX4 上电，保持飞控未解锁。放稳设备，镜头朝向有纹理的静止场景。用一个 SSH 终端以 `sunrise` 登录 X5（`192.168.0.102`），确认没有前台进程占用相机或飞控串口。

**首次启动或已全部停止：** 只执行最后一行。**停止：** 只执行前两行，先停定位以写完轨迹，再停相机和 IMU 代理。**完整重启：** 依次执行全部三行。

```bash
systemctl --user stop x5-openvins-rt.service
systemctl --user stop x5-stereo-camera.service x5-px4-dds-agent.service
/home/sunrise/openvins-releases/x5-fLkMBtV3/start-bench
ros2 topic echo /ov_msckf/poseimu --no-arr --qos-reliability best_effort | grep -E "position:|orientation:|linear:|angular:|x:|y:|z:"

```

检查期间不要断开 SSH。`start-bench` 先启动 IMU 代理和相机，收到连续 10 对新鲜的 1280×640 灰度图、左右时间差不超过 1 ms 后，才启动定位。每次最多等图 20 秒，失败后停相机、等 2 秒重启，共尝试 3 次。若相机服务原本就在运行，只重试检查，不重启它。检查进程在定位前退出，不保存图像。

三次失败会退出，停止本次新启动的相机和 IMU 代理，不启动定位。用 `journalctl --user -b -u x5-stereo-camera -n 80 -o cat` 查看相机日志；`ret -217` 表示传感器上电失败。

**确认定位成功。** 双目检查通过后，在同一个 SSH 终端查看定位日志：

```bash
journalctl --user -b -u x5-openvins-rt -n 50 -f -o cat
```

看到本次 `定位初始化成功` 和持续更新的位姿后再移动。只看到 `已收到首条 PX4 惯性数据` 还不表示定位已开始。**在日志窗口按 `Ctrl+C` 只退出查看，不会停止定位。** 当前 X5 已启用用户服务驻留（`loginctl show-user sunrise -p Linger` 输出 `Linger=yes`），此时可以断开 SSH，后台继续定位和记录。

每次启动定位都会在 `/home/sunrise/openvins-bags/ov-shake-*/trajectory.bin` 新建一份记录，不需要开 RViz。文件含 IMU 时间戳、全局位置和四元数，不含图像；按 30 Hz 约 6.9 MB/小时，另有逐帧日志。程序按批写入，异常中断可能丢失末尾记录。查看[轨迹回放](#轨迹回放)。

## 在电脑本地查看 RViz2

在电脑上另开一个终端，执行以下命令。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
rviz2 -d /home/wt/open_vins/tools/x5/realtime/x5-live-path.rviz
```

绿色线条显示最近 256 个轨迹采样点，每秒最多更新 4 次。`/ov_msckf/poseimu` 正常时跟随定位帧率（目标 30 Hz）。`IMU Axes` 显示飞控 IMU 的位置和朝向，红、绿、蓝分别对应 X、Y、Z 轴。定位初始化后可看到坐标轴随设备平移和转动。

**断网后怎么确认还在定位？** 电脑上的 RViz 会停止刷新。实时发布拥堵时，X5 只保留最新待发帧，不补发所有旧位姿；离线回放用板端的 `trajectory.bin`。重新连上 SSH 后，先看本次日志的位姿是否持续更新，再检查本次目录里的 `trajectory.bin` 大小是否持续增长。仅看到服务 `active` 不能证明定位正常。若出现 `【定位故障】`，检查相机和 IMU 输入，放稳设备后按文首步骤完整重启。

“前端特征点”面板订阅 `/ov_msckf/trackhist/compressed`，以最高 10 Hz 显示 960×240 双目预览。绿点是当前跟踪点，短线连接该点在相邻预览帧中的位置。定位程序按需在后台绘制和发送 JPEG；关闭面板后停止生成预览。已打开 RViz 时，可用 `File → Open Config` 加载上方配置。

## 定位日志与故障诊断（X5）

正式版默认打印中文并按次保存逐帧日志，不用加参数，也不缓存原始图像。启动时显示本次目录；长期运行请用 `df -h /home/sunrise/openvins-bags` 留意剩余空间，程序不会自动删除历史记录。`【零速更新】接受静止判断` 表示估计器认为设备接近静止；`【位姿】` 中的“累计估计路程”不是当前位置误差。

首次处理有序双目图像时会显示 `【特征补点】后台补点：开启`，冷启动仍然同步找点。之后每 30 次常规补点报告一次：“复用后台结果”加“同步补点”等于 30；“取结果平均耗时”和“最长”指估计线程等待并取回后台结果的时间，不是后台找点总耗时。

`【实时处理】` 每处理 120 对图像打印一次。“估计最长”和“可视化发布最长”是最近 120 对的最大耗时。“取图时最大积压时间差”指取出的图像与最新入队图像的最大时间差，不是端到端延迟。若出现 `【定位故障】`，保留故障原因和退出统计中的“队列峰值”。使用 `--diagnose` 时，逐帧 CSV 字段和故障记录里的标识保持原样，供回放工具读取。

**仅用于复现 `stereo queue full`。** 在 `start-bench` 已通过双目检查后，只停止后台定位，保留相机和 IMU 代理，再前台运行诊断。诊断期间保持 SSH 连接。

```bash
systemctl --user stop x5-openvins-rt.service
/home/sunrise/openvins-releases/x5-fLkMBtV3/run-live --diagnose
```

本版 `--diagnose` 和普通启动使用同一个 `bin/run_subscribe_msckf`，额外启用队列故障原始窗口缓存。两种启动打印的程序指纹应相同；若不同，不要把诊断结果当作普通版本的验收。诊断启动时会打印程序指纹和 `/home/sunrise/openvins-bags/ov-shake-*` 下的本次目录。出现 `已停止输出位姿` 后按一次 `Ctrl+C`，等终端提示 `故障窗口已保存至` 并返回命令行。`complete.txt` 记录故障原因和写完的数量。`pairs.csv` 和灰度 PGM 保存最近最多 96 对已同步图像及左右曝光时间戳，`imu0.csv` 保存最近最多 2048 条传入估计器的 IMU 测量。`frames.csv` 和 `frames.csv.stages.csv` 保存逐帧耗时，`build.sha256` 标识程序和配置。未触发故障窗口或启动时提示空间不足时，仍有默认逐帧日志与指纹。

## 复现放稳后位置仍然漂移（只记日志）

保持飞控未解锁。按文首步骤启动或完整重启，查看本次定位日志，无需开启 `--diagnose`。

在桌面标记起点与朝向。定位初始化后先放稳约 5 秒，做要复现的手持动作，再放回标记、对齐朝向，松手静置约 10 秒。看到位置继续跑也先保留这段静止记录。按 `Ctrl+C` 退出日志查看，再执行文首两条停止命令。启动日志中的 `本次定位日志` 指向本次记录目录。

- `frames.csv.drift.log`：终端 `【漂移诊断】` 的中文摘要；约每 30 帧一条，零速判定改变时可提前打印。末行报告诊断队列丢弃数。
- `frames.csv.drift.csv`：每一条成功写出的估计帧一行。用 `frame` 检查断号，用 `cam_s` 与 `frames.csv` 的 `timestamp` 对齐，不用终端显示的墙钟时间。`pose_stamp_ns=-1` 表示该帧没有记录到发布位姿时间戳。
- `start/zupt/prop/msckf/slam/new_landmarks/end` 分别是帧初、零速检查、惯性传播、短轨迹更新、已有地标批量更新、新地标初始化、帧末。坐标为全局系中 IMU 的位置（米）与速度（米/秒）。未执行的阶段用 `nan`；执行但没有修正，不等于未执行。与上一个有值阶段相减得到本阶段净改变量；这是估计值变化，不是定位误差。
- `msckf_used`、`slam_used` 统计实际进入滤波更新的点数。`*_pass_peak_id` 是通过门限的点中卡方值/门限最大的编号，不等于误匹配。`zupt` 写明是否接受及拒绝原因；`disparity_n` 是两时刻的共同图像观测数，`disparity_pass=-1` 表示没检查。`prop_max_*` 取自惯性传播实际选用的样本（含边界插值），不是原始 PX4 丢包或饱和计数。
- `frames.csv` 保留队列、耗时、左右跟踪点数、三角化与门控拒绝数；`build.sha256` 标识本次二进制和标定。诊断模式不录原始图像，也不自动判断“已漂移”。仅凭内部日志不能测量绝对误差。

### 看懂中文摘要里的「视觉约束」

双目跨帧跟踪 → 前端保留的轨迹 → 被选为短轨迹候选 → 三角化与细化 → 重投影残差 → 卡方门控 → MSCKF 更新。**这些不是同一批点在同一帧逐级递减**：前端按本帧左右图统计，后端使用一段时间的观测，且也会选择未结束、即将边缘化或够长的轨迹。地标和零速更新另计。

| 逐帧漂移 CSV 列 | 如何读 |
|---|---|
| `tracked_count_left/right`、`geometric_inliers_left/right` | 左右眼分别计数：跨帧 KLT 成功数，及实际 RANSAC 拟合后同时通过光流和几何掩码的数量。`-1` 表示没执行该项（如冷启动、点太少、仅旋转验证），不是全部被拒绝。 |
| `active_tracks`、`terminated_tracks` | 本帧双目合并去重后的保留 ID 数；上一帧保留、本帧两眼都不再保留的 ID 数。不是后端候选数。 |
| `occupied_cells_left/right` | 每眼把图像分成 4×4 格，统计保留点占几格；占格少支持分布局部集中，不代表点一定错。 |
| `triangulated_count`、`triangulation_bad_condition` | MSCKF 成功得到线性三角化初值的点数（细化前）；三维三角化拒绝中条件数超过当前配置上限的点数，后者不覆盖所有深度异常。 |
| `mean_max_anchor_angle_deg`、`anchor_angle_n` | 对每条尝试三维三角化的轨迹，用估计相机姿态将各观测射线转入锚相机方向，取相对锚射线的最大夹角，再对有有效值的轨迹求均值（度）；含左右相机基线，非单纯帧间像素运动。无样本为 `nan`。 |
| `reprojection_passed`、`reprojection_tested` | 在线性化处、零空间投影前，逐轨迹统计二维像素误差 RMS ≤ 2 像素的数量，以及有残差可检查的轨迹数；**只作诊断，不是新的滤波门限**。实际的创新卡方拒绝数见同期 `frames.csv` 的 `msckf_gate_reject`。 |
| `msckf_update_count`、`update_dimension` | 实际进入短轨迹 EKF 更新的特征数（与 `msckf_used` 相同），及压缩后的观测行数。后者不是特征数或滤波状态维数。后端是否执行见 `msckf_state_s`（`nan` 为未执行）；没执行时本帧事件计数为零。 |

## 轨迹回放

**电脑回放。** 恢复到 X5 的网络连接后，在电脑执行：

```bash
/home/wt/open_vins/tools/x5/realtime/replay-trajectory
```

命令通过 SSH 下载最近修改且至少含一条完整位姿的轨迹，在独立的本机 ROS 域 96 打开 RViz。若定位仍在运行，只回放下载时的快照；新一轮尚未输出位姿时，可能选中上一次记录。核对终端显示的文件名和时长。蓝线为轨迹，三色坐标轴为 IMU 位姿。结束后保留画面，关闭窗口退出。

本地副本在 `/home/wt/openvins-trajectories/`。把下方文件名换成实际名称，后续无需连接 X5；省略 `--speed 2` 则按原速回放。

```bash
/home/wt/open_vins/tools/x5/realtime/replay-trajectory /home/wt/openvins-trajectories/ov-shake-XXXXXX.bin --speed 2
```

## 在 X5 上录包，离线分析定位漂移

录以下四个话题。前三个用于离线重跑 OpenVINS，第四个保存当时板端算出的轨迹，方便按时间戳对比。

| 话题 | 内容 | 预期频率 |
|---|---|---|
| `/image_left_raw` | 左目原始灰度图 | 30 Hz |
| `/image_right_raw` | 右目原始灰度图 | 30 Hz |
| `/fmu/out/sensor_combined` | PX4 原始陀螺仪、加速度计和采样时间 | 约 400 Hz |
| `/ov_msckf/poseimu` | 板端估计的位置、姿态和协方差 | 初始化后约 30 Hz |

**开始录制。** 如已在定位，先按文首两条停止命令停掉服务。在 X5 上先执行下面的录包命令，等它开始等待话题，再另开一个 SSH 终端执行文首的 `start-bench` 并查看定位日志。这样可以录到初始化前的静止数据。当前双目灰度图按 1280×640、每秒 30 对估算，每分钟约 3 GB，先用 `df` 查看可用空间。

```bash
source /home/sunrise/openvins-releases/x5-fLkMBtV3/env.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
mkdir -p /home/sunrise/openvins-bags
df -h /home/sunrise/openvins-bags
bag="/home/sunrise/openvins-bags/vio-$(date +%Y%m%d-%H%M%S)"
ros2 bag record -s sqlite3 --max-cache-size 67108864 -o "$bag" \
  /image_left_raw /image_right_raw /fmu/out/sensor_combined /ov_msckf/poseimu
```

**采集动作。** 在桌面标记起点和朝向。等录包终端显示已订阅四个话题、定位日志显示 `定位初始化成功`，静置约 5 秒，再做想复现的运动。最后放回同一标记、对齐朝向，松手静置约 10 秒。这样可以分别测量回到起点时的位置误差和放稳后轨迹继续移动的距离。

**停止并检查。** 在录包终端按 `Ctrl+C`，等写盘结束、命令提示符恢复，在同一终端查看包信息。

```bash
ros2 bag info "$bag"
```

确认四个话题都有消息，左右目数量接近。订阅稳定后，每 10 秒应各有约 300 张左右目图像、4,000 条 IMU 和 300 条位姿。位姿数从初始化后开始累计。离线分析时复制整个 `$bag` 目录，保留 `metadata.yaml` 和 `.db3` 文件。重跑估计器时只回放前三个输入话题，把包里的 `/ov_msckf/poseimu` 留作原始板端结果。
