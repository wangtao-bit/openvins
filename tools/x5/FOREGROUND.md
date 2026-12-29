# 行迹 Xingji VIO · X5 后台定位与轨迹回放

本页的绝对路径对应历史发布目录。使用新构建包时改用实际发布路径及其中的 `start-bench` 或 `run-live`。新程序名为 `bin/xingji_node`，板端脚本仍使用 `/ov_msckf` 话题及原有服务名。下列历史命令不会自动切换版本。

## 启动、停止与重启（X5）

给 X5 和 PX4 上电，保持飞控未解锁。放稳设备，镜头朝向有纹理的静止场景。用一个 SSH 终端以 `sunrise` 登录 X5（`192.168.0.102`），确认没有前台进程占用相机或飞控串口。

**首次启动或已全部停止：** 只执行最后一行。**停止：** 只执行前两行，先停定位以写完轨迹，再停相机和 IMU 代理。**完整重启：** 依次执行全部三行。

```bash
systemctl --user stop x5-openvins-rt.service
systemctl --user stop x5-stereo-camera.service x5-px4-dds-agent.service
/home/sunrise/openvins-releases/x5-E16-JXDMBkW8/start-bench
```

以上命令启动 2026-12-15 固化的 E16。板端只保留这一个发布目录，八个旧版本已在电脑校验备份。旧报告和历史归档里的 E15N、E15 及更早版启动路径已失效。需要回退时，先按[当前版本记录与恢复步骤](E16_DEPLOYMENT.md)恢复所需版本。板端同一份说明位于 `/home/sunrise/openvins-releases/README.md`。

`start-bench` 发现后台定位已运行时会直接返回。切换版本前要先停定位。执行 `systemctl --user show x5-openvins-rt -p ExecStart` 核对本次运行路径。如果要保留 DDS 代理，停机时将第二行改为只停止 `x5-stereo-camera.service`。

E16 在急转时用陀螺仪预测图块形变，保留双目极线检查。只有动态初始化后第一次有内点的 MSCKF 更新同时满足内点稀少、修正量大和不确定度高，才会触发 `【启动零偏保护】`。数值表示加速度零偏修正量的模长。静态初始化不触发。使用实物时先在未解锁的台架检查图像质量、位姿连续性和队列积压。

E16 使用分块 QR 加速动态初始化。静止启动时，图像和两段连续 IMU 数据都通过静止检查才会合并两段均值，并采用 `init_static_gyro_sigma=0.002` rad/s 的初始陀螺零偏标准差。日志级别允许时可见 `pooled stationary gyro prior`。若不满足合并条件，会保留原先的半窗估计或继续等待。零速更新还会检查预计更新后的速度，超过当前 0.03 m/s 门限时继续走视觉传播。

**怎么开始测试。** 启动后继续静置，给静态初始化留出至少 2 秒观测。等日志显示初始化成功且有连续位姿，再开始手持动作。若启动时已经移动，动态初始化需在窗口内累积至少 20° 转角，且满足特征和运动条件。静态启动无需刻意旋转。动态求解的 0.45 秒预算不含协方差恢复，队列积压期间会推迟下一次动态求解。

**时延限制。** 30 Hz 是目标输入频率。高速转动时，即使位姿连续，相机配对回调到发布的延迟也可能超过 33.3 ms。日志里的单帧计算时间没有包含全部排队等待。当前版本经 X5 隔离录包回放验证，实物使用先做未解锁台架复核。

检查期间不要断开 SSH。`start-bench` 先启动 IMU 代理和相机，收到连续 10 对新鲜的 1280×640 灰度图、左右时间差不超过 1 ms 后，才启动定位。每次最多等图 20 秒，失败后停相机、等 2 秒重启，共尝试 3 次。若相机服务原本就在运行，只重试检查，不重启它。检查进程在定位前退出，不保存图像。

三次失败会退出，停止本次新启动的相机和 IMU 代理，不启动定位。用 `journalctl --user -b -u x5-stereo-camera -n 80 -o cat` 查看相机日志；`ret -217` 表示传感器上电失败。

**确认定位成功。** 双目检查通过后，在同一个 SSH 终端查看定位日志：

```bash
journalctl --user -b -u x5-openvins-rt -n 50 -f -o cat
```

也可以在已加载 ROS 2 环境的终端查看位姿：

```bash
ros2 topic echo /ov_msckf/poseimu --no-arr --qos-reliability best_effort | grep -E "position:|orientation:|linear:|angular:|x:|y:|z:"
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

D 组在固定标定的有序双目 KLT 模式下启用 `stereo_epipolar_filter`。首次完成视觉更新后，从下一帧开始检查新增匹配，并逐帧复查相同 ID 的左右观测。极线距离超过 2 px 或无效时，只剔除右目观测并停止该右目轨迹。静置启动时零速更新可能先发布位姿，以 `frames.csv` 中的 `stereo_filter_active=1` 为启用依据。`stereo_new_checked` 和 `stereo_new_rejected` 是新增检查和剔除数。

E1 在 D 的基础上开启 `stereo_recovery`。双目不足 10 对时，每帧最多为 15 个连续跟踪至少 3 帧的左目点重新找右目，达到 20 对即停。只接受往返误差和极线误差各不超过 1 px、两目正深度、不被掩膜遮挡且不与右目已有点冲突的匹配，沿用原 ID。`stereo_recovery_attempted`、`stereo_recovered` 和 `stereo_recovery_ms` 分别是本帧尝试数、成功数和耗时（已包含在 `track_merge_ms` 中）。`stereo_observed_pairs` 包含找回的点，跨帧复查数为 `stereo_observed_pairs - stereo_recovered + stereo_tracked_rejected`。保留极线过滤并关闭两个恢复开关即回到 D 组。

E2 在 E1 基础上设 `stereo_guided_recovery: true`，启用标定极线搜索、跨帧往返检查、稀疏时加密补点和首帧观测保留。默认关闭。台架测试时同时看 `replenish_ms`、`klt_wall_ms`、`frame_total_ms` 和队列等待；只看 `stereo_recovery_ms` 会漏掉补点与跟踪的额外开销。

正式版默认打印中文并按次保存逐帧日志，不用加参数，也不缓存原始图像。启动时显示本次目录；长期运行请用 `df -h /home/sunrise/openvins-bags` 留意剩余空间，程序不会自动删除历史记录。`【零速更新】接受静止判断` 表示估计器认为设备接近静止；`【位姿】` 中的“累计估计路程”不是当前位置误差。

首次处理有序双目图像时会显示 `【特征补点】后台补点：开启`，冷启动仍然同步找点。之后每 30 次常规补点报告一次：“复用后台结果”加“同步补点”等于 30；“取结果平均耗时”和“最长”指估计线程等待并取回后台结果的时间，不是后台找点总耗时。

`【实时处理】` 每处理 120 对图像打印一次。“估计最长”和“可视化发布最长”是最近 120 对的最大耗时。“取图时最大积压时间差”指取出的图像与最新入队图像的最大时间差，不是端到端延迟。若出现 `【定位故障】`，保留故障原因和退出统计中的“队列峰值”。使用 `--diagnose` 时，逐帧 CSV 字段和故障记录里的标识保持原样，供回放工具读取。

**仅用于复现 `stereo queue full`。** 在 `start-bench` 已通过双目检查后，只停止后台定位，保留相机和 IMU 代理，再前台运行诊断。诊断期间保持 SSH 连接。

```bash
systemctl --user stop x5-openvins-rt.service
/home/sunrise/openvins-releases/x5-E16-JXDMBkW8/run-live --diagnose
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

录以下四个话题。前三个用于离线重跑行迹定位，第四个保存当时板端算出的轨迹，方便按时间戳对比。

| 话题 | 内容 | 预期频率 |
|---|---|---|
| `/image_left_raw` | 左目原始灰度图 | 30 Hz |
| `/image_right_raw` | 右目原始灰度图 | 30 Hz |
| `/fmu/out/sensor_combined` | PX4 原始陀螺仪、加速度计和采样时间 | 约 400 Hz |
| `/ov_msckf/poseimu` | 板端估计的位置、姿态和协方差 | 初始化后约 30 Hz |

**短时晃动录制。** 保持飞控未解锁，确认定位已初始化且位姿持续更新。在 X5 的另一个 SSH 终端执行下面一行。不要同时运行其他录包程序。双目原图约 49 MB/s，直接边录边写卡曾出现录包丢消息和定位队列溢出。

```bash
/home/sunrise/openvins-releases/x5-E16-JXDMBkW8/record-shake 12
```

工具等四路数据到齐后自动计时，默认 12 秒，可指定 2～20 秒。12 秒约占 590 MB 原始数据，20 秒约占 984 MB。这里只录已运行的定位节点，开头静置供离线重新初始化，不含板端节点的原始启动过程。

录 20 秒前可执行 `/home/sunrise/openvins-releases/x5-E16-JXDMBkW8/record-shake 20 --check`，只检查空间，不录制。需至少 1784 MiB 可用内存和主目录所在磁盘的 1208 MiB 可用空间。通过后去掉 `--check` 开始录制；不足时释放对应空间或缩短时长。

**采集动作。** 标记起点和朝向。看到“开始录制”后，前 3 秒静止，接着手持转动约 3 秒，停 2 秒，再缓慢平移并放回原位，最后 2 秒静止。

**自动保存和检查。** 采集时先缓存在内存中，结束后才写入板端主目录 `/home/sunrise/shake-年月日-时分秒/`，同名时自动追加序号。保存和检查结束前不要断电、断开 SSH 或按 `Ctrl+C`。工具自动读回四路消息，检查原始时间戳、最大间隔、共同覆盖时长和左右同步。未通过也保留数据，请按提示检查对应话题。若缺位姿，先检查定位日志是否出现 `【定位故障】`。

**保存完成后，正常重启仍会保留录包。** 在 X5 执行 `ls -dt ~/shake-*/` 查看录包目录。如需下载，在电脑终端运行工具打印的 `rsync` 命令。确认电脑上的包完整后再按需清理板端旧包。

离线分析时复制整个录包目录，保留 `metadata.yaml` 和 `.db3` 文件。重跑估计器时只回放前三个输入话题，把包里的 `/ov_msckf/poseimu` 留作原始板端结果。

## 相机与 IMU 联合标定（X5 采集，电脑解算）

用 `record_joint.py` 同步采集双目图像和 PX4 IMU，供 Kalibr 估计相机与 IMU 的外参和时间偏移。**固定棋盘格，移动整机**，不要只移动棋盘格。这里不需要定位输出，也不要同时运行 `record-shake`。

**1. 准备棋盘格和服务。** 保持飞控未解锁，确保相机和 IMU 固定牢靠。使用 12×9 格、每格边长 30 mm 的平整棋盘格（11×8 个内角点），光照充足、无反光。相机距棋盘格约 40～70 cm，以左右画面都能完整看到棋盘格为准。

以 `sunrise` 登录 X5，执行以下命令。确认相机和 IMU 代理各输出一行 `active` 后再录制；若未运行，先按文档开头的启动流程启动服务。

```bash
systemctl --user is-active x5-stereo-camera.service x5-px4-dds-agent.service
```

**2. 在 X5 录制 60 秒。** 使用板端已安装的 `/home/sunrise/x5-kalibr/` 脚本。程序先检查内存、共享内存和磁盘空间；若提示空间不足，先释放空间再重试。

```bash
source /opt/ros/humble/setup.bash
source /home/sunrise/uav-usb-dds/install/local_setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 OPENBLAS_NUM_THREADS=1
out="/home/sunrise/imucam-$(date +%Y%m%d-%H%M%S)"
python3 -u /home/sunrise/x5-kalibr/record_joint.py "$out" 60 && echo "录制成功：$out"
```

看到 `Recording starts in 12 seconds` 后有 **12 秒准备时间**。倒计时结束后按下表操作。各轴可从 ±20°～30° 开始，平稳往复、适当变速；若棋盘格出画或模糊，减小幅度或放慢动作。

| 录制时间 | 整机动作 |
|---|---|
| 0～5 秒 | 对准棋盘格，保持静止 |
| 5～15 秒 | 左右转头（偏航） |
| 15～25 秒 | 上下点头（俯仰） |
| 25～35 秒 | 左右侧倾（横滚） |
| 35～45 秒 | 分别沿前后、左右、上下方向平移 |
| 45～55 秒 | 三轴组合旋转，配合少量平移 |
| 55～60 秒 | 保持静止 |

**3. 等待保存并验收。** 60 秒通常约为 720 对图像（12 对/秒）、24,000 条 IMU 数据（400 Hz），共约 1.2 GB。`Joint:` 会显示采样率、左右最大时间差、相机最大帧间隔和共同覆盖时长。

看到 `Saving from RAM` 只是开始写盘，**不要断电、断开 SSH 或按 `Ctrl+C`**。等终端打印 `录制成功` 和目录名。失败时也可能保存不完整的数据；若报时间戳、采样间隔或同步错误，排查后重录，不要仅凭目录存在判断成功。

**4. 下载到电脑并标定。** 在电脑终端执行，将 `name` 换成本次成功输出的目录名。整目录复制，保留 `cam0/`、`cam1/` 和 `imu0.csv`。

```bash
name=imucam-20261211-204321  # 示例，替换为本次目录名
rsync -av --progress "sunrise@192.168.0.102:/home/sunrise/$name/" "/home/wt/x5-kalibr/$name/"
```

录制检查通过不代表棋盘格可用。先检查双目角点检出情况和三轴运动覆盖，再将本次数据转为 Kalibr 使用的 ROS 1 bag。保持与当前驱动旋转方向一致的相机内参和双目相对外参不变，用 `/home/wt/x5-kalibr/target.yaml` 指定棋盘格，运行 `kalibr_calibrate_imu_camera`。检查重投影误差，并与现用配置对比旋转、平移和时间偏移；验证通过后再更新 `config/x5_fc_rt/kalibr_imucam_chain.yaml`。其中 `T_cam_imu` 从 IMU 坐标系变换到相机坐标系，时间约定为 `t_imu = t_cam + timeshift_cam_imu`（秒）。
