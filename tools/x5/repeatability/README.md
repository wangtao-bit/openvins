# 重复回位测试

在电脑仓库根目录执行。

## 首次安装

```bash
python3 -m pip install -r tools/x5/repeatability/requirements.txt
```

## 开始测试

先启动 X5 定位。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
out="$HOME/repeatability-$(date +%Y%m%d-%H%M%S)"
python3 tools/x5/repeatability/repeatability.py collect --topic /xingji/odomimu --output "$out"
```

输入后按回车。每次采样保持静止 3 秒。

- `b` 记录起点
- `s` 每次回到起点时采样
- `q` 保存报告并退出

## 重新生成报告

```bash
python3 tools/x5/repeatability/repeatability.py report --input "$out"
```
