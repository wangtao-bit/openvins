# X5 实机：三个终端前台启动 OpenVINS

给 X5 和 PX4 上电，保持飞控未解锁。打开三个终端，分别以 `sunrise` 登录同一块 X5（`192.168.0.102`）。先确认没有同名后台服务或旧进程占用设备，再按下列顺序执行。每个命令独占一个窗口，日志直接显示在该窗口。

**终端 1 · 连接飞控 IMU**

```bash
/home/sunrise/uav-usb-dds/start-agent
```

**终端 2 · 启动双目相机**

```bash
/home/sunrise/x5-stereo-camera/run-camera
```

相机以 `gray` 格式输出原生灰度图给 OpenVINS，分辨率为 1280×640，双目每秒 30 对。

**终端 3 · 启动 OpenVINS 定位**

```bash
/home/sunrise/openvins-releases/x5-rt-4l44kv/run-live
```

先把整套设备放稳，镜头朝向有纹理的静止场景。在终端 3 看到 `定位初始化成功` 后再移动；只看到 `已收到首条 PX4 惯性数据` 还不表示定位已开始。

**终端 4 · 在电脑本地查看 RViz2**

在电脑上另开一个终端，执行以下命令。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
rviz2 -d /home/wt/open_vins/tools/x5/realtime/x5-live-path.rviz
```

绿色线条显示最近 256 个轨迹采样点，每秒最多更新 4 次。`/ov_msckf/poseimu` 按实际定位帧率输出，当前视觉处理目标为 30 Hz，可用于记录完整轨迹。`IMU Axes` 显示飞控 IMU 的位置和朝向，红、绿、蓝分别对应 X、Y、Z 轴。定位初始化后可看到坐标轴随设备平移和转动。若已打开带左目画面的旧窗口，先关闭它，再运行上方命令加载新配置。

只重启定位：在终端 3 按 `Ctrl+C`，再执行第三条命令。全部停止：按终端 **3 → 2 → 1** 的顺序分别按 `Ctrl+C`。

正式版默认打印中文并按次保存逐帧日志，不用加参数，也不缓存原始图像。启动时显示本次目录；长期运行请用 `df -h /home/sunrise/openvins-bags` 留意剩余空间，程序不会自动删除历史记录。`【零速更新】接受静止判断` 表示估计器认为设备接近静止；`【位姿】` 中的“累计估计路程”不是当前位置误差。

首次处理有序双目图像时会显示 `【特征补点】后台补点：开启`，冷启动仍然同步找点。之后每 30 次常规补点报告一次：“复用后台结果”加“同步补点”等于 30；“取结果平均耗时”和“最长”指估计线程等待并取回后台结果的时间，不是后台找点总耗时。

`【实时处理】` 每处理 120 对图像打印一次。“估计最长”和“可视化发布最长”是最近 120 对的最大耗时。“取图时最大积压时间差”指取出的图像与最新入队图像的最大时间差，不是端到端延迟。若出现 `【定位故障】`，保留故障原因和退出统计中的“队列峰值”。使用 `--diagnose` 时，逐帧 CSV 字段和故障记录里的标识保持原样，供回放工具读取。

若要复现 `stereo queue full`，先在定位终端按 `Ctrl+C`，再用同一份实机配置前台采样。

```bash
/home/sunrise/openvins-releases/x5-rt-4l44kv/run-live --diagnose
```

本版 `--diagnose` 和普通启动使用同一个 `bin/run_subscribe_msckf`，额外启用队列故障原始窗口缓存。两种启动打印的程序指纹应相同；若不同，不要把诊断结果当作普通版本的验收。诊断启动时会打印程序指纹和 `/home/sunrise/openvins-bags/ov-shake-*` 下的本次目录。出现 `已停止输出位姿` 后按一次 `Ctrl+C`，等终端提示 `故障窗口已保存至` 并返回命令行。`complete.txt` 记录故障原因和写完的数量。`pairs.csv` 和灰度 PGM 保存最近最多 96 对已同步图像及左右曝光时间戳，`imu0.csv` 保存最近最多 2048 条传入估计器的 IMU 测量。`frames.csv` 和 `frames.csv.stages.csv` 保存逐帧耗时，`build.sha256` 标识程序和配置。未触发故障窗口或启动时提示空间不足时，仍有默认逐帧日志与指纹。

## 复现放稳后位置仍然漂移（只记日志）

保持飞控未解锁。IMU 和相机沿用终端 1、2。若定位已在运行，仅在终端 3 按 `Ctrl+C`，等它退出。在 X5 的终端 3 用正式版普通命令即可，无需单独的诊断安装：

```bash
/home/sunrise/openvins-releases/x5-rt-4l44kv/run-live
```

在桌面标记起点与朝向。定位初始化后先放稳约 5 秒，做要复现的手持动作，再放回标记、对齐朝向，松手静置约 10 秒。看到位置继续跑也先保留这段静止记录。按一次 `Ctrl+C`，等待返回命令行。启动时会显示本次唯一目录，不用复制终端文字。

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

## 在 X5 上录包，离线分析定位漂移

录以下四个话题。前三个用于离线重跑 OpenVINS，第四个保存当时板端算出的轨迹，方便按时间戳对比。

| 话题 | 内容 | 预期频率 |
|---|---|---|
| `/image_left_raw` | 左目原始灰度图 | 30 Hz |
| `/image_right_raw` | 右目原始灰度图 | 30 Hz |
| `/fmu/out/sensor_combined` | PX4 原始陀螺仪、加速度计和采样时间 | 约 400 Hz |
| `/ov_msckf/poseimu` | 板端估计的位置、姿态和协方差 | 初始化后约 30 Hz |

**开始录制。** 先启动飞控代理和相机，在 X5 上另开一个终端执行下面的命令，再启动终端 3 的定位程序。这样包里也有初始化前的静止数据。当前双目灰度图按 1280×640、每秒 30 对估算，每分钟约 3 GB，先用 `df` 查看可用空间。

```bash
source /home/sunrise/openvins-releases/x5-rt-4l44kv/env.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
mkdir -p /home/sunrise/openvins-bags
df -h /home/sunrise/openvins-bags
bag="/home/sunrise/openvins-bags/vio-$(date +%Y%m%d-%H%M%S)"
ros2 bag record -s sqlite3 --max-cache-size 67108864 -o "$bag" \
  /image_left_raw /image_right_raw /fmu/out/sensor_combined /ov_msckf/poseimu
```

**采集动作。** 在桌面标记起点和朝向。等录包终端显示已订阅四个话题、定位终端显示 `定位初始化成功`，静置约 5 秒，再做想复现的运动。最后放回同一标记、对齐朝向，松手静置约 10 秒。这样可以分别测量回到起点时的位置误差和放稳后轨迹继续移动的距离。

**停止并检查。** 在录包终端按 `Ctrl+C`，等写盘结束、命令提示符恢复，在同一终端查看包信息。

```bash
ros2 bag info "$bag"
```

确认四个话题都有消息，左右目数量接近。订阅稳定后，每 10 秒应各有约 300 张左右目图像、4,000 条 IMU 和 300 条位姿。位姿数从初始化后开始累计。离线分析时复制整个 `$bag` 目录，保留 `metadata.yaml` 和 `.db3` 文件。重跑估计器时只回放前三个输入话题，把包里的 `/ov_msckf/poseimu` 留作原始板端结果。
