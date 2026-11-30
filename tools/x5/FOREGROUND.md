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

**终端 3 · 启动 OpenVINS 定位**

```bash
/home/sunrise/openvins-releases/x5-rt-4l44kv/run-live
```

先把整套设备放稳，镜头朝向有纹理的静止场景。在终端 3 看到 `successful initialization` 后再移动；只看到 `Received first PX4 IMU sample` 还不表示定位已开始。

**终端 4 · 在电脑本地查看 RViz2**

在电脑上另开一个终端，执行以下命令。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
rviz2 -d /home/wt/open_vins/tools/x5/realtime/x5-live-path.rviz
```

绿色线条显示最近 256 个轨迹采样点，每秒最多更新 4 次。`/ov_msckf/poseimu` 按定位帧率（约 12 Hz）输出，可用于记录完整轨迹。`IMU Axes` 显示飞控 IMU 的位置和朝向，红、绿、蓝分别对应 X、Y、Z 轴。定位初始化后可看到坐标轴随设备平移和转动。若已打开带左目画面的旧窗口，先关闭它，再运行上方命令加载新配置。

只重启定位：在终端 3 按 `Ctrl+C`，再执行第三条命令。全部停止：按终端 **3 → 2 → 1** 的顺序分别按 `Ctrl+C`。

定位终端每处理 120 帧会打印一行 `ordered: frames=...`。`window_max_est_ms` 和 `window_max_viz_ms` 分别是这段时间里估计和可视化发布的最大单帧耗时。`window_max_cam_backlog_ms` 是取帧时该帧与最新已入队双目帧的最大时间差。若出现 `stopping estimator output`，保留报错前几行统计和按 `Ctrl+C` 后的 `queue_peak`，用于定位积压环节。
