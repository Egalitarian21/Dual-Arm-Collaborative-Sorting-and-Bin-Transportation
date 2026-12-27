# 实验复现 / Reproducing the experiments

[中文历史报告](README.md) · [Historical report](README.en.md) · [感知实验](../PERCEPTION.md) · [Evaluation protocol](../../config/protocol.json)

## 环境 / Environment

所有命令均从仓库根目录运行。相机需要 OpenGL。已有环境时跳过第一行。生成视频可使用系统 FFmpeg 或环境中的 `imageio-ffmpeg`。视频校验要求 `ffmpeg` 和 `ffprobe` 均在 PATH 中。

Run all commands from the repository root with OpenGL available. Skip the first line if the environment exists. Video generation can use FFmpeg from PATH or `imageio-ffmpeg`. Verification requires both `ffmpeg` and `ffprobe` on PATH.

```powershell
conda env create -f config/environment.yml
conda activate air5058-m1
```

## 运行当前版本 / Run the current controller

以下命令将新数据写入 `local_runs/`。第一条运行标准箱位，第二条生成标准箱位演示视频。两组评估分别生成 `perception_runs.json` 和 `shifted_runs.json`。

These commands write to `local_runs/`. The first runs one standard batch. The second creates `local_runs/demo/demo.mp4`. The two evaluations write `perception_runs.json` and `shifted_runs.json` under `local_runs/validated/`.

```powershell
python -B src/M6_Integration/pipeline.py --seed 7 --out local_runs/seed7
python -B src/M7_Evaluation/demo.py --out local_runs/demo
python -B src/M7_Evaluation/evaluate.py --jobs 3 --out local_runs/validated
python -B src/M7_Evaluation/evaluate.py --jobs 3 --vary-bin --out local_runs/validated
```

标准组包括 10 批动态分拣、6 批步进对照和 2 批故障注入。随机箱位组只重跑 10 批正常动态任务。每批的 `batch.json` 记录事件与结果，`forces.csv` 记录分拣传感器数据。计算资源有限时可改用 `--jobs 1`。

The standard set includes 10 dynamic batches, six indexed comparisons and two fault injections. The randomized set repeats only the 10 nominal dynamic batches. Each run writes events and outcomes to `batch.json` and sorting sensor data to `forces.csv`. Use `--jobs 1` to run sequentially. The `--seeds 7` filter selects every matching protocol case, including comparisons and faults in the standard set.

## 复核历史数据 / Check the archived results

> `report.py` 读取仓库中的记录，重新生成部分汇总表和图像。请在独立副本中执行本节和下一节，避免改写原始文件。
>
> Run this section and the next in a separate checkout. `report.py` reads the records under `results/` and rewrites derived tables and plots. It does not read `local_runs/`.

```powershell
python -B src/M7_Evaluation/report.py
```

成功时 `passed` 中的七项检查均为 `true`。这些记录来自引入 RGB-D 把手定位之前的实验。当前控制器的结果可查阅[感知实验数据](../../results/M7_Evaluation/perception/)。

A successful check prints seven `true` values under `passed`. The archived M7 records predate RGB-D handle localization. See the [perception results](../../results/M7_Evaluation/perception/) for the current controller.

## 重新生成评估和录像 / Rebuild the evaluation and recording

以下命令使用当前代码覆盖对应的实验文件。某一步失败时请先排查，再继续下一步。重新运行的数值可能与历史报告不同。

These commands replace the corresponding records with outputs from the current code. Stop on any nonzero exit code to avoid mixing runs. New measurements may differ from the historical report.

```powershell
python -B src/M3_CooperativeTransportation/test_carry.py
python -B src/M4_StaticSorting/stress.py
python -B src/M6_Integration/check_gate.py
python -B src/M7_Evaluation/evaluate.py --jobs 3
python -B src/M7_Evaluation/comparison.py
python -B src/M7_Evaluation/report.py
python -B src/M7_Evaluation/demo.py
python -B src/M7_Evaluation/verify_demo.py
```

- [comparison.py](../../src/M7_Evaluation/comparison.py) 生成 E1、E2 对照数据。[report.py](../../src/M7_Evaluation/report.py) 汇总 E3、E4、逐批统计和腕力图。M3 搬运与 M7 分拣使用各自的时间轴。
- [verify_demo.py](../../src/M7_Evaluation/verify_demo.py) 校验默认生成的 `src/M7_Evaluation/demo.mp4`，逐字节比对演示和同次评估中标准种子 7 的事件与力记录，解码视频并更新预览图。
- `comparison.py` produces E1 and E2. `report.py` generates E3, E4, batch statistics and the wrist-load plot. M3 transport and M7 sorting use separate time axes.
- `verify_demo.py` expects the default `src/M7_Evaluation/demo.mp4`. It compares the demo logs byte for byte with the standard seed 7 evaluation, decodes the video and updates the preview image. Use the default output paths for this check.
