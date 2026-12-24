# 智能救援车 · Rescue Robot

当前机械版本为 **R02N ShopB**，配 33.5 mm 电机支架、两轮差速、后万向轮、椭圆翻框和复用的 K230 云台。

[P0–P3 单取回归与限制](docs/ShopB单取复验.md) · [上一版首趟闭环与转向后复核](docs/ShopB转向复核.md) · [模拟录像](simulation/results/Turn/闭环TurnNominal.gif)

![ShopB 发车状态](mechanical/ShopB/StartB.png)

| 模块 | 入口 | 内容 |
|---|---|---|
| 机械 | [ShopB](mechanical/ShopB/) | SolidWorks 总装、STEP、15 件 STL、紧固件清单和复核记录 |
| 电控 | [STM32](embedded/stm32/) | F407、D24A、编码器、舵机及任务控制 |
| 相机 | [K230](embedded/k230/) | 现场视觉程序与串口联调 |
| 台架 | [单项测试](embedded/bench/) | 多种硬件独立测试工程 |
| 视觉 | [训练与部署](vision/) | 图像、标注、训练脚本、权重及 KModel |
| 仿真 | [闭环验证](simulation/) | 实验控制器、ONNX、MuJoCo 和 28 组历史记录 |
| 回归 | [主机测试](tests/) | C 测试桩、Python 回放与样本 |
| 文档 | [进度与赛规](docs/) | [当前进度与交接](docs/当前进度与交接.md)、[设计审查与验证建议](docs/智能救援小车设计审查与验证建议.md)、[赛规参考](docs/赛规参考/) |
| 历史 | [接线资料](docs/legacy/) | 旧车布局与接线记录 |

## 使用边界

机械和软件处于不同验证阶段。ShopB 发车尺寸 278.50 × 206.47 × 192.49 mm，两个静态姿态已通过几何复核。本分支使用 ShopB 两轮候选固件。D24A 左轮接 M1（TIM1），右轮接 M4（TIM3），M2、M3 空置。串口仍按 M1 到 M4 报四个轮速，中间两项恒为零。轮径 65 mm、每圈 1562 计数和方向符号沿用旧前轮参数，须架空实测。搜索时首次堵转可能自动倒车脱困，测试时需留出后方空间。闭环实验的参数只在主机测试桩中生效。仓库中的 Wi-Fi 密码是测试示例，部署前要更换。

## 主机回归

在仓库根目录运行 `python -m unittest discover -s tests`。需要 Python、Pillow、NumPy、opencv-python-headless 和 GCC。此命令不烧录、不发车。先阅读 [模块说明](simulation/README.md) 再运行闭环实验。

本仓库为工程快照。保留当前开发所需的源文件与验证资料，省略历史机械迭代、重复压缩包、编译器及本机依赖目录。

## 分支与验证

稳定版放在 `main`。机械、电控、视觉、仿真分别在 `codex/mechanical`、`codex/firmware`、`codex/vision`、`codex/simulation` 开发。模块通过拉取请求汇入 `codex/integration`，联调通过后再提到 `main`。保留提交历史，避免强推共享分支。

每次推送和拉取请求都在 GitHub Actions 执行上面的主机回归，也可手动运行 Robot regression。合并前查看 host 结果，并在请求中记录涉及的硬件、接线、未验证项。主机测试不包含 Keil 构建、实车验收或打印。

[ShopB 翻框、云台和视觉联调记录](docs/ShopB联调.md)
