# 视觉

samples 保存主机回放用场地图像。training/data 保存整理后的 YOLO 数据，训练 183 张（含重复实拍）、验证 36 张、测试 5 张。训练和验证包含 Blender 合成图。类别依次为绿块、伤员、浅蓝障碍和黑锥。

在 training 中运行 train.py，需要 PyTorch、Ultralytics、Pillow 及用户目录下的 yolov8n.pt。历史权重保存在 runs/mixed2，重训输出至 runs/local。export.py 默认导出历史权重。convert.py 依赖本机 nncase 工具链和 KPU 插件，compiler 目录需自行配置。k230 中的检测器和模型属于实验版本，尚未上板验证。
