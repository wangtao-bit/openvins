# 行迹 Xingji VIO · 来源与许可

本工程是 [OpenVINS](https://github.com/rpng/open_vins) 的衍生工程，面向 RDK X5 双目相机、PX4 IMU 和 ROS 2 Humble。原作者及贡献者保有各自的版权。原文件中的版权、许可和免责说明随源代码保留。

- 上游作者包括 Patrick Geneva、Kevin Eckenhoff、Woosik Lee、Yulin Yang、Guoquan Huang 及其他 OpenVINS 贡献者。
- 本仓库沿用 GNU General Public License v3。完整条款在 [LICENSE](LICENSE)。各文件中关于适用版本的原声明仍然有效。
- 2026-12-29 的架构迁移以本仓库 `9fb60f6` 为起点。改动包括模块划分、C++ 接口、构建清单、回放实验配置、ROS 2 适配、打包与回归测试。原有滤波、线性化与预积分方法延续上游工作。本仓库还包含 X5 与 PX4 接入和 E 系列定位优化。
- 旧版元数据见提交 `9fb60f6`。当前工程不再包含未使用的 matplotlib-cpp 绘图库。
- 发布派生版本时保留版权、修改说明、许可及相应源码信息。编译包中包含本说明和许可证，构建脚本不会上传代码或代为发布。

## 上游论文

```bibtex
@Conference{Geneva2020ICRA,
  Title      = {{OpenVINS}: A Research Platform for Visual-Inertial Estimation},
  Author     = {Patrick Geneva and Kevin Eckenhoff and Woosik Lee and Yulin Yang and Guoquan Huang},
  Booktitle  = {Proc. of the IEEE International Conference on Robotics and Automation},
  Year       = {2020},
  Address    = {Paris, France},
  Url        = {https://github.com/rpng/open_vins}
}
```
