# 复现实验 / Reproduction

[中文报告](README.md) · [English report](README.en.md)

在项目根目录打开 PowerShell。仿真需要 OpenGL，视频生成与校验另需 FFmpeg 和 ffprobe。已有 air5058-m1 环境时跳过第一条命令。保持 Advance 下 M1 至 M7 的相对目录。脚本会覆盖同名实验输出和本地视频。

Start in the project root with OpenGL available. Video generation and verification also require FFmpeg and ffprobe on PATH. Skip environment creation when air5058-m1 exists. Keep all seven milestone folders together. Reruns replace the corresponding logs and local video.

```powershell
conda env create -f Advance/M1_WorkStation/environment.yml
conda activate air5058-m1
Set-Location Advance/M7_Evaluation
python -B report.py
```

以上命令可直接复核仓库中的实验数据。视频文件不随仓库分发。完整重跑使用下列顺序。每步退出码应为 0，遇到错误先检查该步输出，避免复用旧数据。

The quick check uses the committed results. The recording is generated locally. For a fresh run, execute the following from Advance/M7_Evaluation. Stop on any nonzero exit code to avoid mixing old and new artifacts.

```powershell
Push-Location ../M3_CooperativeTransportation
python -B test_carry.py
Pop-Location
python -B ../M4_StaticSorting/stress.py
python -B ../M6_Integration/check_gate.py
python -B evaluate.py --jobs 3
python -B comparison.py
python -B report.py
python -B demo.py
python -B verify_demo.py
```

- [protocol.json](protocol.json) 列出种子和参数。种子与目标由评估脚本读取，速度、窗口和重试等也由各阶段控制器实现。更改协议时需同步核对控制器。普通动态 10 批、步进策略对照 6 批、故障注入 2 批。仅复现种子 7 可用 `python -B evaluate.py --jobs 1 --seeds 7`。
- The protocol records the controller settings. Changing a recorded speed or window alone does not reconfigure the earlier controllers. The full matrix includes 10 dynamic batches, 6 indexed comparisons and 2 fault injections. A seed subset is for debugging only.
- [evaluate.py](evaluate.py) 输出各组 batch.json 和 forces.csv。每行对应单臂观测，arm 0 为左臂，1 为右臂。时间以秒、力以牛顿、间距以毫米、倾角以度计。M3 的独立搬运曲线与 M7 分拣记录使用各自的时间轴。
- [comparison.py](comparison.py) writes E1 and E2. [report.py](report.py) checks the matrix and writes E3, E4, batches.csv, summary.json and the wrist plot. A successful run prints seven true flags in passed. Check fault outcomes separately. M3 transport and M7 sorting use independent clocks.
- [verify_demo.py](verify_demo.py) 检查回放与种子 7 的事件和力数据一致，解码全片并更新预览图。视频只保留在本地。The recording is excluded from version control.
