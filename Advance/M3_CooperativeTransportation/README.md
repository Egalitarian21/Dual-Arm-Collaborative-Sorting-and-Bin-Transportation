# M3 cooperative transportation

`carry(m, d, mode='feedback', fault=None, on_step=None)` runs a physical MuJoCo bin carry from an M2 instrumented scene. Start with the bin at the origin, both arms at `ws.HOME`, both grippers open, and stationary belts. `m, d = sensors.build(mode='loaded')` supplies one fixture. `on_step(m, d)` is called once after each physics step. The function returns a JSON-serializable dictionary and does not run either belt. Successful nominal runs place the bin on the outfeed and withdraw both arms to home. An exception from the callback immediately interrupts the carry; the caller owns recovery from that interruption.

`mode='feedback'` tares at the handle pose, confirms bilateral contact on both handles, lifts 12 mm and checks both wrist loads, lifts to 25 mm, and transports with sensor monitoring. When lowered, it checks that each measured upward load is at most 0.15 N before opening; it can lower in 0.25 mm steps within a limited range and holds closed if support remains unconfirmed. This load threshold is a support proxy for the known bench and outfeed geometry, not independent proof that the bin is supported. `mode='single'` uses the left hand only as a control. `mode='noforce'` executes the two-hand trajectory without gating motion or retreat on force readings; sensors are recorded for comparison and scoring. `fault='failed_grip'` keeps the right gripper open; `fault='drop'` opens it during transport.

On detected loss, the controller stops its trajectory and lowers both arms at the current position; a lost gripper stays open. This recovery is specific to the fixed M1 bench and outfeed geometry, not a general support planner. Handle and outfeed locations are fixed model geometry. The controller does not localize handles, plan collision-free paths, or verify placement with vision; no artificial attachments are used. Integrators should pass a guard through `on_step` and handle its exceptions. In the loaded nominal test, `Guard.observe(d, 'carry')` completed without a stop and reported a 91.97 mm minimum inter-arm gap. The physical-contact tests use `Guard.contacts` and include a check that relabeling a real handle-pad contact as socket contact is flagged.

Carry defaults are a 16–30 mm gap, 0.08–5 N per wrist, 1 N·m torque, and 0.05 N unloaded threshold. They are simulation-specific. M2 Reader transforms the wrench to world coordinates and compensates translational acceleration; tare removes stationary tool bias for the fixed gripper orientation. `loads` gives final filtered vertical values and `peak_loads` gives maximum filtered vertical values. `ok` is the sensor/controller completion signal, independent of ground-truth position. `arrived`, `scored_success`, `bin_final`, `max_lift_m`, and `tilt_deg` are offline simulation metrics and must not be fed back to the controller. In particular, a failed open-loop control can have `ok=true` but `scored_success=false`.

The transport segment filters differential horizontal force into equal and opposite position trims capped at 0.5 mm per arm. The nominal loaded case reached 0.35 mm. This preserves the commanded bin center while allowing unequal vertical loads. M6 verifies both handle tops with the camera before the controller runs.

[Eight-case report](results/summary.json) · [Loaded force trace](results/feedback_nominal_trace.csv) · [Fault trace](results/feedback_drop_trace.csv)

Run from this directory.

```powershell
conda activate air5058-m1
python -B test_carry.py
```

The suite runs deterministic empty, seven-part loaded, and uneven four-part physical fixtures, failed-grip and drop injections, and E4 controls. `results/summary.json` records results; loaded E4 CSVs record 500 Hz fingertip, gap, local/world wrench, acceleration-corrected wrench, and offline tare-compensated wrench. Tare compensation in the CSV is computed from the known stationary tare interval; it is not a separate controller input.

In the current seed, feedback delivers all three nominal fixtures with all parts retained, peak tilt below 0.07°, and no unexpected contacts or inter-arm collisions observed. A failed grip prevents lift. The injected drop is detected and lands with 7/7 parts inside and 4.57° peak tilt. The single-hand and no-force failed-grip controls do not achieve scored delivery. These are individual trials, not statistical success rates. Clearance and target limits must be verified across broader seeds, payloads, and fault timing; the single tested drop outcome does not establish general recovery safety.
