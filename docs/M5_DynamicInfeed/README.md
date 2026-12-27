# M5 · Dynamic infeed / 移动带追踪与截取

[Source code](../../src/M5_DynamicInfeed/) · [Environment](../../config/environment.yml)

```powershell
# From the repository root
Set-Location src/M5_DynamicInfeed
python -B tracking.py 7
python -B tracking.py 7 lost
python -B tracking.py 7 miss
```

Activate `air5058-m1` before running these examples from the repository root. [Tracking](../../src/M5_DynamicInfeed/tracking.py) extends M4. Input is a finite, single-file batch of seven seeded parts. The belt travels at 100 mm/s between work windows and up to 9 mm/s during tracking. Speed is limited by remaining reach and the longest serialized service interval. A pair of frames captured 200 ms apart estimates motion, weighted with the commanded belt speed. The intercept accounts for launch offset and approach duration. A final update uses integrated drive commands under gripper occlusion. The model assumes low slip between the belt and a resting part.

单列物块不超车。颜色、尺寸、朝向、中心、置信度、速度和剩余时间写入每批的 track 事件。出现帧丢失时停带复核，首次空抓保留原任务并重试。无法消除的歧义阻止出料。正常批次夹取时带面持续运动，最后一次停带用于装箱复核。连续同色时可能只有一臂工作。测试种子 9 和 12 包含长串同色来料。

- [丢帧后重新识别](../../results/M7_Evaluation/dynamic_predict_7_lost/batch.json)
- [空抓后重试](../../results/M7_Evaluation/dynamic_predict_7_miss/batch.json)
- [批次统计](../../results/M7_Evaluation/batches.csv)

The lost-track injection removes one detection for one frame. The missed-grasp injection holds a gripper open through closing. Neither injection rewrites object coordinates or sensor signals.
