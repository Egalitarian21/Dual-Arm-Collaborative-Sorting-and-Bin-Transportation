# 双把手视觉抓取与环境感知避碰

[项目主页](../README.md) · [运行入口](../src/M6_Integration/pipeline.py) · [评估协议](../config/protocol.json)

系统在分拣前从顶部 RGB-D 图像估计箱位，用两侧把手确定落点和搬运轨迹。关节编码器用于计算双臂间距，深度图用于检查工作空间内的障碍物。下方实验比较标准箱位与随机箱位下的定位误差及任务结果。

## 运行

在仓库根目录使用带 OpenGL 的环境。实测版本为 Python 3.13.15、MuJoCo 4.1.0、NumPy 2.5.5 和 Pillow 13.0.0。新建环境时用下列前两行。已有 `air5058-m1` 环境时只需激活。

```sh
conda env create -f config/environment.yml
conda activate air5058-m1
python -B src/M6_Integration/pipeline.py --seed 7 --vary-bin --out local_runs/shifted7
python -B src/M7_Evaluation/demo.py --vary-bin --out local_runs/shifted_demo
python -B src/M7_Evaluation/motion_trace.py --seed 7
```

第一条 Python 命令从随机箱位开始，自动分拣七件、复核、共同搬运、放箱和出料。去掉 `--vary-bin` 可运行标准箱位实验。第二条命令生成同一随机箱位种子 7 的连续 2 倍速无声回放，画面中的装箱计数仅用于展示。第三条在标准工位生成 100 Hz 三维末端路径、指令跟踪误差图和 CSV。跟踪误差是关节指令与编码器经正运动学得到的末端距离。该误差反映机械臂对指令的跟踪精度。

## 测量如何改变动作

1. [相机](../src/M4_StaticSorting/camera.py)反投影金色顶面深度，检查可见面积、长宽、间距、方向和两端高度。用左右顶面拟合中心、偏航，再按已知 340 mm 刚性间距约束双抓点，夹持中心低于顶面 21 mm。坐标单位为米，角度为弧度。分拣落点、落箱和出料复核均在实测箱坐标系中计算。
2. [搬运控制](../src/M3_CooperativeTransportation/carry.py)在接近前、接近后 0.2 s 和 0.4 s 更新抓点和腕部偏航。双把手不完整、漂移过大或超出工作窗口时禁止盲抓。夹爪挡住把手后锁定最后一次可信观测，下降途中用箱沿和中隔板再次检查位置。失配则停止。抬升后从两端编码器位置估计载荷占据范围，共享一条平移和转正轨迹。
3. [机械臂间距](../src/M4_StaticSorting/safety.py)只在独立双臂模型中计算。16 个关节编码器驱动实时正运动学，预测用双臂未来指令，保留原有制动余量和错峰搜索。控制器不复制场景的全量关节状态。接触列表仅用于独立计分。
4. [环境感知](../src/M4_StaticSorting/depth_guard.py)从俯视深度构建 2 mm 栅格高度图，用编码器估计的机械臂包围盒清除自身点，按阶段排除预期接触的物块和箱体。在分拣规划时检查各候选路径，运动期间每 0.2 秒仿真时间重测，并复查接下来的 0.24 秒。搬运前和途中检查箱体、把手的剩余通道。持续阻塞时停止仿真，记录原因。没有通用的绕障规划或人工清障后的恢复。
5. [离线核验](../src/M3_CooperativeTransportation/carry_audit.py)用仿真几何计算定位误差、倾角和到达情况。M4 的物块高度记录、M6 的最终分区和碰撞评分均与动作许可分离。图像来自模拟传感器，仍假定固定标定、已知工件与手柄规格及出料工位。

## 成对验证

```sh
python -B src/M7_Evaluation/evaluate.py --jobs 3 --out local_runs/validated
python -B src/M7_Evaluation/evaluate.py --jobs 3 --vary-bin --out local_runs/validated
python -B src/M4_StaticSorting/test_safety.py
python -B src/M4_StaticSorting/test_bin_pose.py
python -B src/M6_Integration/test_perception.py
```

可把并发数改为 1。第一组沿用[既定协议](../config/protocol.json)，含 10 个正常动态批次、6 个步进分拣对照和 2 个独立故障批次。第二组按相同顺序重放 10 个动态种子，初始化时以独立随机流 `default_rng([seed, 5058])` 采样箱位，各轴均匀分布在 ±10 mm，偏航均匀分布在 ±3°。控制器不接收随机偏移量。完整批次的受力、视觉帧、复核和调度事件在各次运行的 `forces.csv` 和 `batch.json` 中。

| 10 批动态实验 | 标准箱位 | 随机箱位 |
|---|---:|---:|
| 正确分拣并完成出料 | 10/10 | 10/10 |
| 正确装箱件数 | 70/70 | 70/70 |
| 双臂接触次数 | 0 | 0 |
| 最小采样臂间距 | 62.28 mm | 62.76 mm |
| 固定抓点的批内最大误差均值 | 0.035 mm | 11.366 mm |
| 视觉抓点的批内最大误差均值 | 0.300 mm | 0.300 mm |
| 视觉抓点的全组最大误差 | 0.313 mm | 0.468 mm |

[标准及对照逐批记录](../results/M7_Evaluation/perception/perception_runs.json)和[随机箱位逐批记录](../results/M7_Evaluation/perception/shifted_runs.json)保留每批的两种误差。对每次观测的两个把手计算相对仿真把手中心的三维距离，先取批内最大值，再跨批求均值。固定坐标在相同帧离线打分，没有执行固定抓点搬运。标准工位的固定坐标更精确，视觉方法在箱位变化时优势明显。以上数据不支持对比两种方法的搬运成功率。[M7 历史评估](M7_Evaluation/README.md)使用引入视觉把手定位之前的记录。

[集成测试](../src/M6_Integration/test_perception.py)覆盖预装箱平移 10 mm、−5 mm 并偏航 3°，搬运出口前的阻挡，以及分拣前和接近中出现的障碍。障碍只有视觉几何，没有物理碰撞响应，仍触发阻止或停机。[压力测试](../src/M4_StaticSorting/stress.py)还保留实体障碍和双臂对向收敛检查。种子 7 的来料漏检和空抓注入分别完成恢复，两次均单独计分。以上均为特定仿真条件下的离散测试。

## 控制接口与适用范围

- 搬运控制器以 `BinPose.grips`、`center` 和 `yaw` 生成两端共享的轨迹，利用水平力差微调目标。`tilt_deg` 供离线分析使用。
- [传感器接口](M2_ForceFeedback/README.md)提供触觉、腕力、力矩、加速度和 16 个关节位置读数。分拣控制器通过 `Monitor` 判断夹持、承重和释放状态。
- 遮挡后的箱沿检查只能否决抓取。高度图使用单视角、有限视野和 7 mm 高度门槛，不能保证发现薄片、完全遮挡物或快速闯入。保护停机限于仿真。渲染耗时不计入仿真时钟，5 Hz 表示仿真时间的更新频率。
