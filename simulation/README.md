# 闭环实验

[原生破阵、单块复核和返航验收](results/NativeReturn/README.md) 包含统一构建的 9 组基础回归、108 组密集混排、车载画面与逐帧记录。密集混排未通过验收。

从 controller 目录执行。先用 python eval_detector.py 在主机核对 ONNX 输出和 K230 解码逻辑。需要 NumPy、OpenCV、ONNX Runtime、Pillow。仿真还需要 MuJoCo、Windows 字体和 GCC。build.py 使用原项目的 MinGW 路径，复制电控代码到本地临时目录后构建。batch.py 会更新 results 内同名记录，运行前注意保留历史结果。

历史 28 组场景中有 15 组完成单绿块送入。仍有卡框、误取和密集目标漏检。[示例](results/闭环N.gif) · [卡框案例](results/闭环N12.gif)。实验结果不能代表实车成功率。
