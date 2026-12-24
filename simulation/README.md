# 闭环实验

[首趟单绿成功与失败对照](results/NativeContrast/README.md) 收录最新 108 组原生测试、四张放大图及车载回放。严格通过从 2 组增加到 7 组，基础回归 9/9。仍有 51 组未进入接近阶段。

[原生视觉选块与返航验收](results/NativePickup/README.md) 收录 108 组密集混排的判分、阶段用时、独立裁判记录和两组完整送达回放。同一构建的 9 组基础回归全部通过。密集混排仍未通过全量验收。

[上一版原生破阵与返航记录](results/NativeReturn/README.md) 保留用于对比。

从 controller 目录执行。先用 python eval_detector.py 在主机核对 ONNX 输出和 K230 解码逻辑。需要 NumPy、OpenCV、ONNX Runtime、Pillow。仿真还需要 MuJoCo、Windows 字体和 GCC。build.py 使用原项目的 MinGW 路径，复制电控代码到本地临时目录后构建。batch.py 会更新 results 内同名记录，运行前注意保留历史结果。

历史 28 组场景中有 15 组完成单绿块送入。仍有卡框、误取和密集目标漏检。[示例](results/闭环N.gif) · [卡框案例](results/闭环N12.gif)。实验结果不能代表实车成功率。
