> 历史模拟实验，已停止使用。旧表中的中央浅蓝位移限制仅为当时的实验条件。当前验收见 [NativeGrid](../NativeGrid/README.md)。

# 20 件密集混排首件视觉纠偏

[测试结果](summary.csv) · [斜向起步录像](闭环VisualDiagonalA.gif) · [右轮加速干扰录像](闭环VisualPulsePlus.gif)

原始 grid1 场景含 8 个绿块、4 个橙色长块、4 个浅蓝块和 4 个黑色三棱锥。间隙 0.5 mm，摩擦参数 0.4。基准为横向 60 mm、纵向 370.75 mm、偏航 0°。汇总表使用相对基准的偏移量，每行一次确定性试验。目标为红队取出并送达一件绿块。

## 运行方法

在 simulation/controller 目录使用本项目的 MuJoCo、OpenCV、NumPy、Pillow 和视觉推理环境，SHOPB_ONNX 指向 ../../vision/k230/turn/turn.onnx。

~~~powershell
python build.py --bench --deep --corner
python -m unittest test_grid_servo
python check_grid.py
~~~

单例可运行 python check_grid.py Fractional。新结果在 firmware/shopb 下。JSON 记录评分、初始估计、反馈统计和纠偏时刻，同名闭环 CSV 记录任务状态。仿真必须在 65 秒内完成，试推时单件且框角小于 5°，控制器与送达区各计一件，试推与送达编号一致，无车体碰栏，浅蓝块全程按 1 ms 采样的平面位移峰值小于 1 mm。干扰组额外要求反馈产生非零修正。

## 控制范围

首帧用橙色边缘和多色区域估计位姿，在独立的同布局模型内用旧轨迹作起点搜索动作。规划器与评分都按 1 ms 检查浅蓝块，避免漏掉两个电机指令之间的短暂峰值。规划依赖已知摆放和仿真参数，实际场景的物块编号和位置不作为视觉反馈。规划耗时为电脑实测，受缓存和并行负载影响，不计入仿真时钟。

取块阶段每 100 ms 比较相机图像和模型预测，按偏差调整速度和转向，每 20 ms 下发一次指令。预计看不到有效色块时沿规划动作行驶，意外丢失有效色块或偏差过大时停车。后续交给验框、试推、找区、运输和放置状态机。PulseMinus 和 PulsePlus 在第 31.2 秒给右轮目标叠加 −4 或 +4 RPM，持续 100 ms。

此模式仅用于主机仿真。没有验证未知布局、真实光照、摩擦变化或嵌入式算力。浅蓝块位移余量很小，路径经过浅蓝投影，不能直接作为上车方案。
