# E26 离线回放

在电脑仓库根目录执行。

## 编译

```bash
cmake -S . -B build/host -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE='-O1 -DNDEBUG'
cmake --build build/host -j3
```

## 运行 X5 数据

将 `data` 换成含 `cam0/*.bmp`、`cam1/*.bmp` 和 `imu0.csv` 的目录。

```bash
data=/实际路径/双目录包
cfg=config/x5_fc_rt/estimator_config.yaml
out=$(mktemp -d)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
build/host/xingji_replay "$cfg" "$data" E26 "$out/E26" && echo "$out/E26/travel.tum"
```

## 对比 E25 和 E26

在同一终端继续执行。

```bash
build/host/xingji_replay "$cfg" "$data" E25 "$out/E25"
python3 tools/x5/stereo_ab/compare.py "$out" -o "$out/summary.csv"
```

## 检查板端日志

```bash
python3 tools/x5/stereo_ab/check_live.py /实际路径/xingji-run-XXXXXX --details
```

## 运行测试

```bash
ctest --test-dir build/host --output-on-failure
```
