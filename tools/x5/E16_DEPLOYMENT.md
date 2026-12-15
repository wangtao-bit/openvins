# RDK X5 · E16 实机操作与版本记录

2026 年 12 月 15 日，`main` 的基线提交为 `c480630596ccf832598dadc9d8340567f90f035c`，本地 Git 标签为 `E16`。板端发布目录只保留 `x5-E16-JXDMBkW8`。早期报告、归档与发布目录内的 `FOREGROUND.md` 记录的是清理前的安装情况，其中直接启动 E15N、E15 或更早版本的命令已失效。**板端当前操作以本文件为准。**

## 启动与确认

在 X5 上使用 `sunrise`，保持设备未解锁、静止，双目面向有纹理、照明充足的区域。若定位已运行，`start-bench` 会保留该实例。先查服务实际路径，避免把旧进程当成新版本。

```bash
cd /home/sunrise/openvins-releases/x5-E16-JXDMBkW8
sha256sum --quiet -c SHA256SUMS && ./start-bench
systemctl --user show x5-openvins-rt -p ExecStart -p MainPID
journalctl --user -b -u x5-openvins-rt -n 50 -f -o cat
```

确认 `ExecStart` 指向本版 `run-live`。启动过程会检查连续 10 对双目和左右时间差。保持静止至少 2 秒，等到本次初始化成功、位姿连续再做手持测试。按 Ctrl+C 只退出日志查看。**本基线通过了录包回放和实机静置检查，尚无飞行验收。**

## 停止和记录

先停定位，让轨迹写完。若相机无其他使用者，再停相机。下列两行保留 DDS 代理。

```bash
systemctl --user stop x5-openvins-rt.service
systemctl --user stop x5-stereo-camera.service
```

每次运行的目录可在定位日志中搜索“本次定位日志”。保存 `build.sha256`、`frames.csv*` 和 `trajectory.bin`。单独记录位姿与逐帧日志即可检查时延，重新跑算法还需要图像和 IMU。录制前可在定位运行时用下列命令先检查空间，去掉 `--check` 才实际录制。

```bash
/home/sunrise/openvins-releases/x5-E16-JXDMBkW8/record-shake 15 --check
```

## 仅在需要回退时恢复一个旧版

电脑备份保存了清理前的八个旧发布目录，包括早期标定副本。本次只删除板端旧发布目录，原始数据、相机插件、DDS 和标定工作目录仍保留。下面以同标定的 E15N 为例，在**电脑**上执行。它会上传到板端全新的目录，校验后打印启动路径，不会切换当前进程。

```bash
(
  set -e
  cd /home/wt/x5-releases-backup-20261215-PYjUalaK
  sha256sum -c previous.tar.gz.sha256
  old=x5-E15N-5QQ28IBb
  local_dir=$(mktemp -d)
  tar -xzf previous.tar.gz -C "$local_dir" "$old"
  (cd "$local_dir/$old" && sha256sum --quiet -c SHA256SUMS)
  host=sunrise@192.168.0.102
  target=$(ssh "$host" 'mktemp -d /home/sunrise/openvins-releases/x5-E15N-XXXXXXXX')
  rsync -a "$local_dir/$old/" "$host:$target/"
  ssh "$host" "cd '$target' && sha256sum --quiet -c SHA256SUMS && test -x start-bench"
  printf '恢复成功，在板端使用 %s/start-bench\n' "$target"
)
```

若校验失败，请保留 E16 运行目录，勿启动该副本。切换时，确认设备未解锁、静止且没有录制任务，在板端先执行 `systemctl --user stop x5-openvins-rt.service`，再运行刚才打印的完整路径。切回 E16 也需要先停定位。每次都核实 `ExecStart`、初始化日志与新记录的 `build.sha256`。
