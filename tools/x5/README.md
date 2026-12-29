# X5 编译部署

在电脑仓库根目录执行。默认连接 `sunrise@192.168.0.102`。

## 首次准备或刷机后

```bash
./tools/x5/prepare.sh
```

## 编译并上传

```bash
./tools/x5/build.sh && ./tools/x5/deploy.sh
```

## X5 启动新版

将 `x5-XXXXXXXX` 换成上一步 `Release` 显示的目录名。切换版本前用 `systemctl --user stop x5-xingji-rt.service` 停止当前定位。更早版本按启动提示停服。

```bash
cd ~/xingji-releases/x5-XXXXXXXX && ./start-bench
```

[定位与回放](FOREGROUND.md) · [录包](RECORD-LONG.md) · [回位测试](repeatability/README.md)
