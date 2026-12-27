# M2 · Force Feedback / 力传感器反馈

[Source code](../../src/M2_ForceFeedback/) · [Environment](../../config/environment.yml)

[中文说明](../../README.md) · [Project overview](../../README.en.md) · [M1 工作站](../M1_WorkStation) · [实测汇总](../../results/M2_ForceFeedback/summary.json)

M2 在停带工位上验证双臂各自的抓取。两臂同时操作两个独立目标，配对运行方便对比。每只夹爪分别判断空抓、单指接触、稳定抓持和试抬掉落。共同搬运料箱属于 M3。

## 运行 / Run

请先按[快速开始](../../README.md)创建环境。以下命令从仓库根目录开始执行。

```powershell
# From the repository root
Set-Location src/M2_ForceFeedback
conda activate air5058-m1
python -B trial.py --case stable --size 1 --viewer
python -B trial.py --case dropped --size 1 --viewer
python -B -m unittest -v
python -B check_m2.py
python -B plot_trace.py
```

Use Python 3.13 with the M1 environment. Run from `src/M2_ForceFeedback` with graphics support for MuJoCo RGB-D rendering. Omit `--viewer` to run offscreen. Cases are `empty`, `one_sided`, `stable` and `dropped`. Sizes 0 through 2 select small, medium and large parts. Empty and single-contact gauges have no size variation. Interactive runs write to `demo/`. The check regenerates eight CSV files and the JSON report in `../../results/M2_ForceFeedback/`. Plotting reads those files.

## 模块与接口 / Implementation

| 模块 | 职责 |
|---|---|
| [sensors.py](../../src/M2_ForceFeedback/sensors.py) | 在 M1 机械臂和工作台组件上安装 4 个触觉传感器、左右腕部各一对三轴力与三轴力矩传感器，以及各一个三轴加速度计。支持 M1 的四种场景及专用夹具。 |
| [feedback.py](../../src/M2_ForceFeedback/feedback.py) | 对传感器信号进行标定和滤波，判断夹持状态，检测力矩异常与超载并处理回落。 |
| [trial.py](../../src/M2_ForceFeedback/trial.py) | 将顶部 RGB-D 定位、试抬、故障注入、回落、卸载与视觉复核连接到同一仿真时钟。 |
| [test_feedback.py](../../src/M2_ForceFeedback/test_feedback.py) | 用合成时序数据测试状态转换、异常力和力矩。 |
| [check_m2.py](../../src/M2_ForceFeedback/check_m2.py) · [plot_trace.py](../../src/M2_ForceFeedback/plot_trace.py) | 运行物理仿真、独立评分并绘制传感器曲线。 |

### Sensor contract / 信号约定

- One `Reader` and one `Monitor` per arm at 500 Hz. Read immediately after `ws.step`. Log time at the beginning of the simulation step. The wrist frame is at the wrist rotation joint. Rotate local force and torque into world axes at the same origin. Positive Z denotes support against gravity.
- 世界系加速度由腕部加速度计转到世界系再加重力向量。用机器人自身工具子树质量乘加速度，扣除平移惯性力。随后在垂直姿态静止空载标定六轴偏置，消除工具静态重力与力矩。姿态大幅变化应重新标定。当前模型未补偿完整转动惯量。
- 每行记录 attempt、仿真时间、左右臂、阶段、状态和指间距。touch0/1 为原始指尖法向力，smooth0/1 为滤波值。raw 为传感器坐标读数，world 为世界系读数，comp 为补偿后读数，filtered 为滤波值。ax/ay/az 为世界系加速度。单位为 s、m、N、N·m 和 m/s²。
- 控制输入仅为相机检测、关节开度、机器人传感器和已知工具参数。试验标签只配置夹具与执行器故障。物块真实高度只供离线评分。未检测到目标时，测试程序在已知标定工位执行空闭合以验证失败判据，此行为仅用于测试夹具。

### 判定规则 / Decision rules

| 阶段 | 进入条件或处理 |
|---|---|
| tare | 静止空载至少 200 ms，接触则重新计时。低通时间常数 20 ms。 |
| close | 双指均 ≥ 0.10 N 且内间距 20–45 mm 连续 80 ms 才可试抬。无接触或单指持续 200 ms 分别记 empty 或 one_sided。 |
| lift / hold | 双指及开度有效、竖直载荷 0.15–0.80 N 持续 100 ms 才记 stable。试抬目标 42 mm。 |
| dropped / overload | 失去双侧接触、开度越界或稳定后载荷低于 0.10 N 持续 40 ms，锁存 dropped。竖直载荷超过 0.80 N 或力矩范数超过 0.08 N·m 持续 40 ms，报告 overload。 |
| lower / release | 回落阶段允许支撑面承重。松开后双指均无接触且竖直载荷绝对值 ≤ 0.10 N 连续 100 ms 才允许撤离。 |
| recovery | 退出视野后重新检测，目标颜色相同、位置偏差 < 12 mm 时允许一次重抓。无目标或单指量规不重试。 |

## 验收 / Validation

![Wrist sensor traces](../../results/M2_ForceFeedback/trace.png)

- 8 组确定性双臂仿真，16 个首次单臂判断。空抓和单指量规各 2 个，均未试抬。正常与故障组各 6 个，覆盖三种尺寸与左右臂。正常组保持末段载荷约 0.3923 N，40 g 物块理论静载 0.3924 N。
- 故障组在试抬进度 68% 时发出张爪指令，物块在接触动力学下掉落。六个判断延迟为 66–68 ms，起点是张爪指令。记录显示回落前物块已返回带面。六次视觉复核后重抓都通过。
- Current evidence covers deterministic test lifts on a stopped belt. Induced opening is a controlled loss of grip. Natural friction changes, unknown payloads, general rotations and closed-loop bin transport require separate validation. Torque overload was tested with synthetic readings only. These results do not estimate production success rates.
