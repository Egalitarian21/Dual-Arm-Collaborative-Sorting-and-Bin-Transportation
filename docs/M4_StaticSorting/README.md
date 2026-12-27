# M4 · Static sorting and collision avoidance / 步进分拣与避碰

[Source code](../../src/M4_StaticSorting/) · [Environment](../../config/environment.yml)

按[快速开始](../../README.md)创建并激活环境后，从仓库根目录运行。模拟相机需要 OpenGL。`stress.py` 会更新下方的压力测试日志。

```powershell
# From the repository root
Set-Location src/M4_StaticSorting
python -B sorting.py 7
python -B stress.py
```

[Camera](../../src/M4_StaticSorting/camera.py) 由俯视 RGB-D 数据反投影，拟合台面和箱底两个高度基准上的物块顶面，分别识别进料、八个候选落点与把手。检测不到完整边界时不放行。单列带按从前到后分配编号，无超车假设。每批 7 件。

[Scheduler](../../src/M4_StaticSorting/sorting.py) 根据最前方红蓝两件的可达窗口决定带面索引距离。蓝左红右。目标与落点均须预约。接近、标定、夹持、试抬、转运、下降、松夹和回撤按各臂自己的时序运行。双臂共享一个仿真时钟。实时读取 M2 力反馈，偏航转动时使用 0.45 N·m 的力矩保护上限。未确认接触的夹爪保持打开。末端复核要求连续三帧、全部目标已释放、数量及颜色正确、物块轮廓落在所属分区。

[Guard](../../src/M4_StaticSorting/safety.py) computes link separation on a robot-only FK model driven by joint encoders. The [depth guard](../../src/M4_StaticSorting/depth_guard.py) checks observed obstacles at planning time and refreshes every 200 ms of simulated motion. See [the perception tests](../PERCEPTION.md). Independent separating bounds handle degenerate distance queries. The planner samples synchronized commands and subtracts an allowance for latency and braking based on closing speed. The scheduler searches launch offsets and requires a 60 mm predicted margin. This planning value differs from actual servo clearance. At runtime, arm contact and the 15 mm protective threshold are checked every 2 ms. Persistent blockage inhibits execution. The encoder gap and depth checks can halt motion. Physical contacts feed a separate run audit that marks failures without commanding the arms. The guard does not prove continuous collision freedom or validate real hardware.

[Stress log](../../results/M4_StaticSorting/stress.json) covers two requests for one part, competing reservations for a slot, simultaneous convergence at the divider and a physical barrier at the pickup site. The scheduler rejects unsafe candidates before execution. [Indexed runs and serialized controls](../../results/M7_Evaluation/E3.csv) report achieved clearance, overlap, stop time and collisions.
