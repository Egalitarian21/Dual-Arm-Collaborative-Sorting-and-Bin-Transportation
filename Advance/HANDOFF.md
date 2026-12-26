# AIR 5058 双臂项目交接

[本分支感知接口与实验](PERCEPTION.md)列出新抓点、避碰检查和测试命令。下方为队友交接时的 M1–M7 记录。

## 工作区

仓库根目录包含 Baseline 和 Advance。M1 至 M7 各自使用 Advance 下的独立目录。保留 Baseline 的模型、许可和代码供各阶段复用。演示视频只在本地生成。

## 运行

在 Advance 下的 PowerShell 运行以下命令。需要可用的 OpenGL，演示视频另需 FFmpeg。沿用 air5058-m1 环境与 M1 的 environment.yml。脚本使用 -B 避免给旧阶段生成字节码。

```powershell
conda activate air5058-m1
$py='python'
Push-Location M3_CooperativeTransportation
& $py -B test_carry.py
Pop-Location
& $py -B M4_StaticSorting/stress.py
& $py -B M4_StaticSorting/sorting.py 7
& $py -B M5_DynamicInfeed/tracking.py 7
& $py -B M6_Integration/check_gate.py
& $py -B M6_Integration/pipeline.py --seed 7
& $py -B M7_Evaluation/evaluate.py --jobs 3
& $py -B M7_Evaluation/comparison.py
& $py -B M7_Evaluation/report.py
& $py -B M7_Evaluation/demo.py
& $py -B M7_Evaluation/verify_demo.py
```

## 已验证的进度

- M1 工作站、M2 传感器反馈已完成。M3 的 carry.py 和 test_carry.py 覆盖空箱、满箱、偏载、单侧夹持失败、失抓回落、单臂与无力反馈对照。查看 M3 下 results/summary.json。
- M4 步进分拣和 M5 动态追踪已接入 M6。M6 的 check_gate.py 证明缺件和错误颜色会阻断出料。M7 的 results/ 下每组包含 batch.json 和 forces.csv。
- M7 的 evaluate.py 已完成十组正常动态批次、六组步进对照、两组异常注入。18 次均返回 ok。正常场景与故障场景分开统计。记录的最短间距是离散采样值。
- M7 已完成 E1–E4、压力测试、故障分析、双腕曲线和视频复核。正常批次分对 70/70，完整出料 10/10，最小采样间距 61.518 mm。演示视频仅保存在本地 M7_Evaluation/demo.mp4。
- [中文报告](M7_Evaluation/README.md) · [English report](M7_Evaluation/README.en.md) · [完整复现步骤](M7_Evaluation/REPRODUCE.md)。未解决的场景包括侧翻后重新识别与错放自动纠正。所有结果限于本次仿真条件。
