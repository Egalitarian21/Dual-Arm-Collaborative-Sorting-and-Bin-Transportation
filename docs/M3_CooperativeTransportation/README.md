# M3 cooperative transportation

[Source code](../../src/M3_CooperativeTransportation/) · [Environment](../../config/environment.yml)

`carry(m, d, mode='feedback', fault=None, on_step=None, *, camera=None, guard=None)` runs a physical MuJoCo bin carry from an M2 instrumented scene. Start with a visible bin near the center, both arms at `ws.HOME`, both grippers open, and stationary belts. `m, d = sensors.build(mode='loaded')` supplies one fixture. `on_step(m, d)` is called once after each physics step. The function returns a JSON-serializable dictionary and does not run either belt. Successful nominal runs place the bin on the outfeed and withdraw both arms to home. An exception from the callback immediately interrupts the carry. The caller handles recovery.

`mode='feedback'` tares at the handle pose, confirms bilateral contact on both handles, lifts 12 mm and checks both wrist loads, lifts to 25 mm, and transports with sensor monitoring. When lowered, it checks that each measured upward load is at most 0.15 N before opening. It can lower in 0.25 mm steps within a limited range and holds closed if support remains unconfirmed. This threshold estimates support under the modeled bench and outfeed geometry. `mode='single'` uses the left hand only as a control. `mode='noforce'` executes the two-hand trajectory without gating motion or retreat on force readings. Sensors are recorded for comparison and scoring. `fault='failed_grip'` keeps the right gripper open. `fault='drop'` opens it during transport.

On detected loss, the controller stops its trajectory and lowers both arms at the current position. A lost gripper stays open. This recovery assumes the fixed M1 bench and outfeed geometry. The outfeed is calibrated. The controller fits both handles from RGB-D, checks the visible rim during occlusion, and screens the approach and carry corridor against depth. M6 verifies placement after release. Contact and friction keep the bin in the grippers. Use `guard=` to share the clearance model. The `on_step` callback can collect contact records for scoring. In the loaded nominal test, `Guard.observe(d, 'carry')` completed without a stop and reported a 91.97 mm minimum inter-arm gap. The physical-contact tests use `Guard.contacts` and include a check that relabeling a real handle-pad contact as socket contact is flagged.

Carry defaults are a 16–30 mm gap, 0.08–5 N per wrist, 1 N·m torque, and 0.05 N unloaded threshold. They are simulation-specific. M2 Reader transforms the wrench to world coordinates and compensates translational acceleration. Tare removes stationary tool bias for the fixed gripper orientation. `loads` gives final filtered vertical values and `peak_loads` gives maximum filtered vertical values. `ok` is the sensor/controller completion signal, independent of ground-truth position. `arrived`, `scored_success`, `bin_final`, `max_lift_m`, and `tilt_deg` are offline simulation metrics and must not be fed back to the controller. In particular, a failed open-loop control can have `ok=true` but `scored_success=false`.

The transport segment filters differential horizontal force into equal and opposite position trims capped at 0.5 mm per arm. The nominal loaded case reached 0.35 mm. This preserves the commanded bin center while allowing unequal vertical loads. M6 verifies both handle tops before the controller runs. Pass `camera=` and `guard=` to share the M6 camera and encoder model. Standalone calls create their own camera and need OpenGL. [Perception experiments](../PERCEPTION.md) cover the current version. The linked records predate RGB-D handle localization.

[Eight-case report](../../results/M3_CooperativeTransportation/summary.json) · [Loaded force trace](../../results/M3_CooperativeTransportation/feedback_nominal_trace.csv) · [Fault trace](../../results/M3_CooperativeTransportation/feedback_drop_trace.csv)

## Run the transport tests

The suite rewrites the transport summary and traces. Use a separate checkout to preserve the historical records.

```powershell
# From the repository root
Set-Location src/M3_CooperativeTransportation
conda activate air5058-m1
python -B test_carry.py
```

The suite runs deterministic empty, seven-part loaded, and uneven four-part physical fixtures, failed-grip and drop injections, and E4 controls. `../../results/M3_CooperativeTransportation/summary.json` records results. Loaded E4 CSVs record 500 Hz fingertip, gap, local/world wrench, acceleration-corrected wrench, and offline tare-compensated wrench. Tare compensation in the CSV is computed from the known stationary tare interval. It is not a separate controller input.

In the archived trials, feedback delivers all three nominal fixtures with all parts retained, peak tilt below 0.07°, and no unexpected contacts or inter-arm collisions observed. A failed grip prevents lift. The injected drop is detected and lands with 7/7 parts inside and 4.57° peak tilt. The single-hand and no-force failed-grip controls do not achieve scored delivery. These are individual trials, not statistical success rates. Clearance and target limits must be verified across broader seeds, payloads, and fault timing. The single tested drop outcome does not establish general recovery safety.
