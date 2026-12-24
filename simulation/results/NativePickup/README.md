# 20 块密集混排首轮验收

**完整送达 2/108，未通过全量验收。** 同一份程序的单块及双、三块端头取送回归通过 9/9。测试使用[固件与视觉版本 f39af8e](https://github.com/lanpeipei999/rescue-robot/commit/f39af8ee192de21ae7cf3779ddf11f1c9de90e87)，未烧录实车。

[108 组判分](summary.csv) · [阶段和用时](stages.csv) · [逐组物理裁判记录](audit.jsonl) · [9 组基础回归](small.csv)

## 成功回放

| 阵列 | 横偏 | 偏航 | 摩擦系数 | 完成用时 | 车载与俯视 | 指令记录 | 裁判 |
|---|---:|---:|---:|---:|---|---|---|
| grid2 | −60 mm | 0° | 0.36 | 54.1 秒 | [回放](闭环NativePickup.gif) | [CSV](闭环NativePickup.csv) | [JSON](NativePickup.json) |
| grid1 | −60 mm | +10° | 0.40 | 64.7 秒 | [回放](闭环NativeAngle.gif) | [CSV](闭环NativeAngle.csv) | [JSON](NativeAngle.json) |

两个场景分别重新运行并录制。复跑和批测的控制记录逐字节一致，除运行名称外，JSON 字段也一致。GIF 每 200 ms 取一帧，最后一帧停在 VERIFY。CSV 每 100 ms 记录一次，后续一帧包含 DONE。画面中的浅蓝最大位移仅用于诊断，判分采用距安全区的最小净距。

## 各阶段到达组数

| 阵列 | 组数 | 接近 | 落框复核 | 试推 | 寻区 | 护送 | 释放 | 完成信号 | 裁判通过 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| grid0 | 27 | 21 | 19 | 5 | 5 | 1 | 0 | 0 | 0 |
| grid1 | 27 | 11 | 8 | 3 | 3 | 1 | 1 | 1 | 1 |
| grid2 | 27 | 18 | 16 | 8 | 6 | 1 | 1 | 1 | 1 |
| grid3 | 27 | 7 | 4 | 2 | 2 | 1 | 0 | 0 | 0 |
| 合计 | 108 | 57 | 47 | 18 | 16 | 4 | 2 | 2 | 2 |

每个阶段按组去重。SEAT 表示开始检查落框结果，并不保证已收住一颗。stages.csv 的空白表示未到达该阶段，cuts 统计进入 BREAK_CLUSTER 的次数，含中断，cut_s 为该状态占用的累计秒数。

与[上一版](../NativeReturn/README.md)相比，进入破阵状态的次数中位数从 14 次变为 5 次，累计用时中位数从 47.7 秒变为 24.5 秒。还有 51 组未进入接近，29 组进入了落框复核但未获准试推。完成任务的样本过少，不能据此估算稳定的单趟用时。

上一版唯一通过的 [grid2、0 mm、+10°、0.36](闭环Native2_0_10_36.csv) 本版回退，在 50.1 秒才进入试推，65 秒时仍在搜索。两组新通过的样本均为 −60 mm 横偏，尚无证据说明对初始姿态的适应性已稳定。

## 失败分布与安全检查

83 组耗尽 65 秒，其中 66 组结束时仍处于 SEARCH。还有 23 组提前停车。进入试推的组数从上一版的 28 降到 18，进入护送的组数从 8 降到 4。下一步应优先查明重复搜索和近距复核丢失的原因，并用相同矩阵验证，避免只优化已通过的场景。

| 停止原因 | 组数 |
|---|---:|
| 65 s | 83 |
| far bay behind recovery | 8 |
| return blocked | 5 |
| mixed guard repeatedly | 4 |
| return still blocked | 2 |
| 通过 | 2 |
| recovery view still blocked | 1 |
| guard repeatedly blocked | 1 |
| bay delivery timeout | 1 |
| guard contents uncertain | 1 |

浅蓝块离任一安全区的全程最小净距为 296.50 mm。裁判记录中闭框载荷违规 0 组，车体触栏 0 组，触发对方安全区边界 0 组，15 秒停滞 0 组。拒绝落框并重试可以防止混运，但会消耗比赛时间。通过要求同时满足完成信号、同一单绿块随行、左格落稳、空框与投递复核等条件。

[连续退避案例](闭环Native3_-60_0_36.csv) 在较早的一次全量试验中触发对方安全区边界。现在 F407 会结合已标定的出发参考、航向与累积里程判断后方余量。该案例在 43.5 秒保护停车，仍计为失败。

## 实验边界

每次从中央堆前冷启动。20 件目标包含 8 绿、4 橙、4 浅蓝和 4 黑锥。旋转阵列四个朝向，分别组合横偏 −60、0、+60 mm，偏航 −10、0、+10° 和摩擦系数 0.36、0.40、0.44。保持每组 65 秒上限。未包含从四角发车、三根减速带、对手撞堆或随机重排。

K230 在 12° 搜索、32° 近距对正、50° 复核框内目标。F407 等待正确视角的实时帧，按编码器与 IMU 控制破阵、退车和返航。CUT_CLEAR 只授权开框破阵，PICK_NEAR 用于区分切换镜头前后的观测。闭框后沿原路退出，远距调返航方向，近栏以视觉定位。过斜、受阻或看不清仍可能停车。

仿真通过原生构建加载同一套 K230 视觉和 STM32 决策代码。宿主机只做仿真、图像采集、传感器输入与独立裁判，未启用 VisualGrid 或宿主机运动指令。12°、32°、50° 视角与里程尺度均为仿真参数。实车默认未标定返航坐标，越栏动力仍关闭。仿真在侧方遇到浅蓝时仍可能中断返航，门口绕蓝没有通过验证。

## 复现

在 simulation/controller 目录准备好[仿真依赖](../../README.md)后执行。若有任何一组失败，check_native.py 将以状态码 1 退出。audit.jsonl 每行对应一个原始场景，可用 referee.passed 独立重算。

```powershell
python build.py --native
python -m unittest test_opponent test_referee
python -X utf8 check_turn.py Nominal Stress2_0 Stress2_1 Stress2_2 Stress2_3 Stress3_0 Stress3_1 Stress3_2 Stress3_3
python -X utf8 check_native.py --full
python -X utf8 -c "from run import run; run('NativePickup',grid=2,off=-60,yaw0=0,fr=.36,overlay=False,overhead=True)"
python -X utf8 -c "from run import run; run('NativeAngle',grid=1,off=-60,yaw0=10,fr=.40,overlay=False,overhead=True)"
```
