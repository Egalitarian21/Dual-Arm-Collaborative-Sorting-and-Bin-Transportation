# M1 · Workstation / 工作站

[Source code](../../src/M1_WorkStation/) · [Environment](../../config/environment.yml)

[中文说明](../../README.md) · [Project overview](../../README.en.md) · [Reach report](../../results/M1_WorkStation/reach_report.json)

![Blender snapshot](../../assets/workstation/workstation.png)

## Run / 运行

首次运行请按[快速开始](../../README.md)创建环境。以下命令从仓库根目录开始执行。每次演示结束后关闭窗口，再运行下一条命令。

```powershell
# From the repository root
Set-Location src/M1_WorkStation
conda activate air5058-m1
python workstation.py --mode sorting --seed 7 --speed 0.10
python workstation.py --mode loaded
python workstation.py --mode dispatch
python check_m1.py
python reach_check.py --json ../../results/M1_WorkStation/reach_report.json
```

Start at the repository root with the [environment](../../config/environment.yml) installed. Close each viewer before starting the next example. Keep the [shared code and robot assets](../../baseline/) together.

| Mode | Initial condition and behavior / 初始状态和行为 |
|---|---|
| sorting | Empty bin, seven randomized parts on the moving infeed / 空箱，上游带输送七件物块 |
| empty | Empty bin and clear belts for reach checks / 空箱与空带，供可达性检查 |
| loaded | Seven sorted parts initialized in the bin on the bench / 工作台上预装七件的静止料箱 |
| dispatch | Preloaded bin on the moving outfeed / 下游带输送预装箱 |

The viewer stops the demonstration belt after approximately 540 mm. These modes are independent fixtures. Arms hold their home pose. Use the [integrated pipeline](../../src/M6_Integration/pipeline.py) for autonomous sorting and transport.

各模式单独初始化，演示带移动约 540 mm 后停止。机械臂维持待机姿态。M1 不执行自动抓放、力控、在线避碰或双臂抬箱。

## Geometry and integration / 几何与接口

- `workstation.build(seed, mode)` returns MuJoCo model and data. Use `workstation.step(m,d,infeed,outfeed)` at 2 ms intervals. SI units, +X right, +Y upstream, +Z up. Table and belts at Z = 0. Only the conveyor slide phase wraps at 90 mm. Cargo moves by friction. Keep loads within the modeled deck and stop before its end.
- 两侧基座 X = ±490 mm，上下游中心 Y = 235 / −245 mm。各自抓取窗口以 X = ±200 mm 为中心，左右各 60 mm，横向偏移 ±25 mm。相机名为 top 和 main。料箱 290 × 180 × 60 mm，底板、隔板和箱壁厚 5 mm。
- Bin-local coordinates in mm. Handles at (±170, 0, 69), 22 mm grip thickness along Y. Slot centers at X = ±37 and ±107, Y = ±44. Floor top Z = 5. Left compartment blue, right red. Use `SLOTS` and the bin transform to convert slot positions to world coordinates.
- 物块质量 40 g，顺序、朝向与横向偏移由种子决定。控制接口只对带面指定速度。预装箱仅设定初始条件。可达性检查通过独立静态姿态采样，不作为动力学演示。

## Validation / 验证

The original M1 validation used Python 3.11.18 and MuJoCo 3.4.0. The integrated simulation was tested with Python 3.13.15, MuJoCo 4.1.0, NumPy 2.5.5 and Pillow 13.0.0. Blender is optional.

| Test | Observed result |
|---|---|
| Batch generation | 100 seeds, deterministic replay, 3/4 color split, conservative footprint spacing |
| Dynamics | Seeds 0, 7, 42 × sorting, loaded, dispatch. 3 seconds each. Moving cases travel 300 mm at 0.12 m/s with rest before and after. |
| Peak errors across nine trials | Coordinate drift 0.232 mm, penetration 0.181 mm, vertical excursion 0.429 mm, bin tilt 0.003° |
| Static reach | 1,261 checks passed, including 4 pad contact and 2 orientation checks. See JSON for breakdown. |
| Loaded withdrawal | 189 sampled poses across three batches, no unintended penetrating arm contacts |

静态检查覆盖指定窗口、两种来料主方向、对正放置及把手至落箱路径。无法据此推断任意角度下的可达性、连续轨迹安全或实际满载搬运稳定性。动态测试限于带面输送与静置接触。

## Preview / 预览

[MuJoCo main](../../assets/workstation/main.png) · [RGB-D camera color view](../../assets/workstation/top.png) · [Editable Blender snapshot](../../assets/workstation/workstation.blend)

```powershell
# From the repository root with Blender on PATH
Set-Location src/M1_WorkStation
python -B preview.py
blender -b -t 8 --python-exit-code 1 -P preview.py
```

The first command exports the simulated geometry and camera views at seed 7 after 2.8 s. The second rebuilds the static Blender scene from [snapshot.json](../../assets/workstation/snapshot.json). Both commands write to [the workstation assets directory](../../assets/workstation/). Blender materials, lighting and edge bevels are for presentation only.
