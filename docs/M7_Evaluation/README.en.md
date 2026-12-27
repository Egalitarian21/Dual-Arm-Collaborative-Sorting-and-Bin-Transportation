# M7 Evaluation and demonstration

[Source code](../../src/M7_Evaluation/) · [Environment](../../config/environment.yml)

[中文](README.md) · **English** · [Project overview](../../README.en.md) · [Reproduction](REPRODUCE.md)

> These trials predate RGB-D handle localization. The [perception experiments](../PERCEPTION.md) report separate results for the current controller at standard and randomized bin poses.

**All ten nominal batches completed sorting, joint lifting and dispatch.** Mean cycle time was 60.518 s, including 4.831 s of concurrent sorting. Eight batches had overlapping sorting motions. Long same-color runs serialized sorting for seeds 9 and 12. Both arms supported the same bin in every transfer.

![Seed 7 from infeed to exit](../../results/M7_Evaluation/filmstrip.png)

The preview comes from a silent recording of seed 7 at 2× speed in 719 frames at 1280 × 720 and 25 fps. Sorting ends around 19 s, both wrists carry load at 22 s and the bin exits around 28 s. [Generate a new recording](REPRODUCE.md) with the current controller. The overlay uses an offline count. Camera observations govern dispatch. [Replay log](../../results/M7_Evaluation/demo/batch.json)

## Nominal moving-belt trials

[Protocol](../../config/protocol.json) · [Batch records](../../results/M7_Evaluation/batches.csv) · [Summary](../../results/M7_Evaluation/summary.json) · [Sorting forces](../../results/M7_Evaluation/dynamic_predict_7/forces.csv)

| Measure | Observed | Target |
|---|---:|---:|
| Correct placement | 70/70 | ≥98% |
| First grasp | 70/70 | ≥95% |
| Arm collisions | 0 in 10 batches | 0 |
| Accidental drops after lift | 0/70 | ≤2% |
| Joint transfer | 10/10 | ≥95% |
| Peak tilt | 0.06531° | ≤5° |
| End-to-end completion | 10/10 | ≥90% |

Timing includes initialization with all seven parts on the belt through the final inspection beyond the exit. Each batch stopped the infeed once at completion. The minimum sampled clearance was 61.518 mm on seed 31. Some seeds were used during development. These trials cover a single file of parts without overtaking and tracking speeds up to 9 mm/s. They cannot establish hardware reliability or continuous clearance.

## Comparisons and failure analysis

**[E1 Efficiency](../../results/M7_Evaluation/E1.csv)** used two stationary parts in common reach for seeds 0, 7 and 42. Both conditions sorted 6/6 correctly. Dual operation cut the two-part cycle by 22.7%, from 14.66 to 11.33 s, with 3.33 s overlap. Throughput rose from 8.186 to 10.591 parts/min. This estimate applies to the shared two-part task only.

**[E2 Grasp decisions](../../results/M7_Evaluation/E2.csv)** used matched stations. Only the original height/aperture baseline received true object height. Each condition included six normal grasps, six forced releases, two empty stations and two one-sided contacts. Each held 6/6 normal parts and 6/16 mixed trials on the first attempt, with 0/16 final decision errors and 6 injected drops in 12 actual lifts. Force sensing detected all six losses early and prevented four futile lifts. Both requested ten retries. Neither executed any because the fixtures lacked a part or the fallen part had tipped sideways. [Attempt records](../../results/M7_Evaluation/E2_attempts.csv)

In a [separate failed-close test](../../results/M7_Evaluation/E2_miss.csv) across three sizes and two arms, both conditions initially held 0/6. Force sensing blocked lifting at 2.03 s and recovered 6/6 on retry. The height baseline rejected the grasps at 3.43 s. All six parts were sideways after retreat and no retry ran. The rig allows one retry once both targets are visible. The offline upright_cos near zero confirms a sideways orientation. Detection and righting of tipped parts remain open.

**[E3 Avoidance](../../results/M7_Evaluation/E3.csv)** used indexed sorting on seeds 0, 7 and 42. Each policy sorted 21/21 with zero collisions and four stops per batch. Prediction reduced average sorting time from 45.846 to 40.039 s, start delays from 14.827 to 9.020 s and downtime from 39.760 to 33.953 s. Minimum sampled clearance fell from 91.754 to 71.906 mm. [Stress cases](../../results/M4_StaticSorting/stress.json) rejected duplicate reservations, a converging path with 28.42 mm predicted margin and an obstructed pickup.

**[E4 Transport](../../results/M7_Evaluation/E4.csv)** tested each loaded configuration once on seed 0. The single arm lifted only 10.83 mm and failed. Dual operation succeeded both without and with force feedback, reaching 0.09455° and 0.06102° peak tilt respectively. Filtered feedback peaks were 2.986 N left and 2.738 N right. Empty and uneven loads also passed. A failed grip inhibited lifting with feedback. Without it the bin rose 10.83 mm and failed. Right-side loss during transport led to a controlled lowering with 7/7 retained, zero side changes and 4.567° peak tilt. This counts as failed delivery. Each configuration needs additional trials to estimate reliability.

![Compensated vertical wrist loads](../../results/M7_Evaluation/forces.png)

The [nominal](../../results/M3_CooperativeTransportation/feedback_nominal_trace.csv) and [loss](../../results/M3_CooperativeTransportation/feedback_drop_trace.csv) trials have separate clocks. The chart smooths 2 ms samples over 50 ms for display. Reported peaks use the controller filter.

## Integration faults

Relative to the 57.476 s seed 7 reference, a lost detection added 0.236 s and a missed grip with one retry added 6.000 s. Each added one stop and completed dispatch. Both are excluded from nominal metrics. [Missing and misplaced parts](../../results/M6_Integration/veto.json) each blocked dispatch. Manual correction would be required for these terminal failures.
