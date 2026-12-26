# Dual-Arm Collaborative Sorting and Bin Transportation

[简体中文](./README.md) · **English**

This branch adds RGB-D handle localization, encoder-based arm clearance and depth obstacle checks. See the [branch notes and reproducible experiments](Advance/PERCEPTION.md). The M7 metrics below describe the earlier baseline.

**Vision and force feedback for automated parts handling** · AIR 5058 Embodied Artificial Intelligence · Group 40

> **M1–M7 evaluation** — In ten nominal MuJoCo trials, the arms sorted 70/70 parts correctly and delivered 10/10 loaded bins with no observed arm collisions. See the [results and limitations](Advance/M7_Evaluation/README.en.md) and [reproduction guide](Advance/M7_Evaluation/REPRODUCE.md).

[Baseline](Baseline/) · [M1 Workstation](Advance/M1_WorkStation/) · [M2 Force feedback](Advance/M2_ForceFeedback/) · [M3 Joint transport](Advance/M3_CooperativeTransportation/) · [M4 Static sorting](Advance/M4_StaticSorting/) · [M5 Dynamic infeed](Advance/M5_DynamicInfeed/) · [M6 Integration](Advance/M6_Integration/) · [M7 Evaluation](Advance/M7_Evaluation/README.en.md)

![Infeed, sorting, joint carry and dispatch](Advance/M7_Evaluation/results/filmstrip.png)

Run one batch from the repository root with Python 3.13, Conda and OpenGL. Skip environment creation if it already exists. The video stays local. [Generate it from seed 7](Advance/M7_Evaluation/REPRODUCE.md).

```powershell
conda env create -f Advance/M1_WorkStation/environment.yml
conda activate air5058-m1
python -B Advance/M6_Integration/pipeline.py --seed 7 --out local_runs/seed7
```

## 1. Industrial task and completion criteria

An upstream conveyor delivers a mixed batch of two types of parts in three sizes. A downstream assembly station needs one reusable bin per batch, with the parts separated by type. Two ALOHA 2 arms in MuJoCo sort in parallel, placing **blue parts on the left and red parts on the right** as seen by the overhead camera. Once the camera verifies the contents, the arms grip opposite handles, lift the loaded bin together and carry it to the downstream conveyor. They release the bin once it is stable and the conveyor takes it away.

A batch starts when the first part enters the upstream belt and ends when the correctly loaded bin crosses the downstream exit line. A missing, misplaced or dropped part, a collision between the arms or manual intervention counts as an end-to-end failure. Record automatic recovery attempts and their duration separately.

Evaluate parallel throughput and collision avoidance during sorting. During transport, evaluate sustained load sharing on a single rigid body, orientation control and responses to faults.

## 2. Workstation and physical model

```text
                 Overhead RGB-D view
    +------------------------------------------+
    | Infeed     Blue   Red   Red   Blue ... → |
    +------------------------------------------+
    +--------------- Workbench ----------------+
    | Left base                     Right base |
    |              +-------+-------+           |
    |   Left handle| Blue  |  Red  |Right handle
    |              +-------+-------+           |
    |                 Joint lift ↓             |
    +------------------------------------------+
    +------------------------------------------+
    | Outfeed         Landing zone      → Exit |
    +------------------------------------------+
```

Reuse the original arms, parallel grippers, rubber contact pads, overhead RGB-D camera and three sizes of rigid parts. Replace the Yellow Pad and tabletop drop zones with an industrial workbench, two conveyors and a two-compartment bin with a physical divider.

| Component | Initial design | Checks |
|---|---|---|
| Parts | Small, medium and large measure 40 × 26 × 30, 48 × 32 × 36 and 56 × 38 × 42 mm | Check graspability at different orientations and clearance from walls and adjacent parts during release. |
| Infeed | 7 parts per batch, red-to-blue ratio of 3:4 or 4:3 | Seed the random order of colors and sizes, orientations and lateral offsets. Prevent initial overlap. |
| Bin | Approximately 280 × 180 × 55–65 mm externally, with 5 mm walls and divider | Use a single layer of 2 × 2 virtual slots per compartment. Fit at least 4 parts per side with room to withdraw the fingers. |
| Handles | One raised fixed handle per side, 20–25 mm grip thickness, optional T-shaped flange | Check vertical approach, simultaneous reach and resistance to slip. |
| Conveyors | Adjustable rightward infeed. Stop the outfeed for placement and restart after both grippers clear the bin. | Verify contact-driven motion without penetration or abnormal bouncing. |

Model the base, walls, divider and handles as one free rigid body. Each part moves independently. Use physical contact throughout grasping and transport. Do not weld objects temporarily, teleport them or overwrite their poses. Verify the most restrictive loading order and reach along the full path before finalizing bin dimensions, base spacing, part masses and belt speeds.

## 3. Batch workflow

```mermaid
flowchart TD
    A[Randomized infeed] --> B[RGB-D detection and tracking]
    B --> C[Assign targets and check both trajectories]
    C --> D[Left arm prioritizes blue]
    C --> E[Right arm prioritizes red]
    D --> F[Each arm verifies its grip and places the part]
    E --> F
    F --> G{Batch complete and visually verified?}
    G -->|More parts expected| B
    G -->|Missing or misplaced part| H[Locate and correct the error]
    H --> B
    G -->|Yes| I[Grip both handles and perform a joint test lift]
    I --> J{Both arms loaded and bin stable?}
    J -->|No| K[Lower together and retry]
    K --> I
    J -->|Yes| L[Carry bin to stopped outfeed]
    L --> M[Confirm support, release, withdraw and start belt]
```

### 3.1 Tracking and scheduling

- Validate picking and placement with indexed stops before testing continuous motion. Log the reason and duration of every stop.
- For each track, report ID, timestamp, color, 3D position, size, orientation, velocity and confidence. Estimate the intercept using `predicted position = observed position + estimated velocity × time to grasp`. Include perception, planning and travel time. Refresh the prediction before closing the gripper.
- Schedule from a shared queue using remaining pick time, reachability, arm availability and collision risk. Reserve each target and slot for one arm at a time. The left arm prioritizes blue and the right prioritizes red. Either may assist during runs of one color if the motion is safe and reachable. The destination always follows the color.
- Each arm verifies and places its own part independently. Slow or stop the belt if a target is about to leave reach. Record any missed part and block dispatch of incomplete batches.

### 3.2 Final inspection

Once the upstream batch-end signal arrives or reliable records confirm all 7 arrivals, move both arms clear of the camera view. Require all checks before transport.

- [ ] No batch parts remain upstream. The queue, reservations and grippers are clear.
- [ ] Camera counts match the batch total and arrivals by color. Tracks contain no duplicates.
- [ ] Every part lies entirely in its assigned compartment. Check for parts spanning the divider, parts outside the bin and occlusion from stacking.
- [ ] Consecutive frames agree. Observe again after occlusion, correct misplaced parts and repeat inspection. Stop and record the cause if recovery fails.

## 4. Collision avoidance and recovery

| Layer | Planned behavior |
|---|---|
| Workspace | Define left and right priority zones and a central shared zone. Allow simultaneous entry after checking both trajectories. Retire the old rule that treated shared occupancy as failure. |
| Geometry | Screen pairs with capsules, then check MuJoCo collision geometry for upper arms, forearms, wrists, fingers, payloads, bin, workbench and belts. Allow only intended contact pairs for each phase. Monitor arm-to-arm contact throughout. |
| Prediction | Sample both planned joint trajectories on a shared timeline in a simulation copy. Check minimum separation and braking margin. Try staggered starts, speed changes, reordering, higher waypoints and replanning in sequence. |
| Online protection | Check actual clearance, unexpected contact, external forces and tracking error each cycle. If no safe path exists, pause feeding, retain the payload, retreat on a verified path and observe again. Enter a fault state at the retry limit. |

Initial simulation thresholds for unintended contact pairs are normal motion above 60 mm, reduced speed at 30–60 mm, waiting or replanning at 15–30 mm and a protective stop below 15 mm. Trigger early using predicted clearance, relative speed, latency and braking distance. Increase sampling density for head-on approaches and fast crossings to detect collisions between samples.

During sorting, the lower-priority arm may yield. During a joint carry, slow or stop both arms together while maintaining support. If necessary, lower the bin together onto the nearest verified support surface. Never retract one arm independently under load. Log the closest geometry pair, minimum clearance, actual collisions, waiting time and recovery outcome.

## 5. Force feedback and cooperative transport

### 5.1 Grasp verification

Plan for 4 fingertip touch sensors and two six-axis wrist force/torque sensors. Fingertips detect contact. Wrists measure supported load and unexpected moments. Align coordinate frames and signs, calibrate unloaded readings, compensate for tool gravity and filter the signals. Tune thresholds and stability windows using empty grasps, single-finger impacts, secure grasps and slipping during test lifts.

1. Estimate the grasp pose from RGB-D data. After closing, check contact on both fingers and the gripper aperture.
2. Once contact stabilizes, lift slightly and check that the compensated wrist load falls within the expected range. On failure, lower the object, localize it again and retry.
3. During transport, monitor lost contact, abrupt load changes and abnormal moments. After release, check unloading and verify placement by camera.
4. Use vision, joint readings and force feedback for control. Reserve simulator ground-truth poses, masses and identities for scene generation and offline scoring. Exclude true object height from grasp decisions.

### 5.2 Loaded bin dispatch

Approach the handles and wait for both grips to be confirmed before a joint test lift. Proceed only when both arms bear load, the relative handle pose is stable and tilt is within tolerance. Lower together and retry if either side fails.

Derive both end-effector targets from one bin trajectory. For each side, use `world-frame gripper pose = world-frame bin pose × fixed gripper pose in the bin frame`. Advance both arms together and use small compliant adjustments based on force feedback to limit internal forces. Lift, translate, lower, confirm support, release together, withdraw and start the outfeed.

Take compensated vertical support forces as positive. Under quasi-static conditions with negligible handle moments, let M be total mass, D the handle spacing and x the horizontal distance from the left handle to the center of mass. Then `F_left ≈ Mg(D−x)/D` and `F_right ≈ Mgx/D`, where g is gravitational acceleration. Uneven loading can produce unequal forces. Evaluate total load, changes on each side and camera-estimated tilt together. Calibrate acceleration phases separately.

## 6. Team responsibilities and handoffs

| Workstream | Member A · Environment and perception | Member B · Control and coordination |
|---|---|---|
| Workstation | Workbench, conveyors, bin, handles, parts and batch randomization | Inverse kinematics, reach checks, arm motion and gripper control |
| Perception and grasping | Camera calibration, RGB-D detection, tracking, velocity estimates and sensor installation | Moving-target interception, force calibration, grasp verification and recovery |
| Sorting | Compartments, slots, visual counts and batch verification | Scheduling, target reservations, trajectory checks and exception handling |
| Transport | Full and uneven loads, outfeed control and independent scoring | Handle grasps, synchronized motion, load monitoring and coordinated lowering |
| Evaluation | Seeds, scene replay, perception and sorting statistics | Control logs, collision analysis, force traces and transport statistics |

Both members own coordinate conventions, sensor interfaces, integration tests, ablations, demonstrations and reporting. Replace A and B with names when roles are assigned. Document contributions from actual commits and experiments.

Agree on these interfaces before merging the first scene and control modules.

- Use meters, seconds, radians, newtons and newton-meters. Agree on the simulation clock, world origin, camera extrinsics, left/right convention, handle frames and tool centers.
- A supplies timestamped observations, bin and slot data, batch-end status, belt speed, sensor readings and inspection results. Define behavior for lost tracks and stale observations.
- B returns target reservations, pick and place outcomes, belt stop or resume requests, arm clearance status and fault reasons. Match events by batch and track IDs.
- Use a separate branch and pull request for each milestone where practical. Include scene seeds, reproduction steps, passed checks and failure cases. Ask the other member to review before merging.

## 7. Development plan

Local implementations are available for M1–M7. The M7 report distinguishes achieved results from the planned capabilities below.

| Milestone | Ownership and handoff | Acceptance criteria |
|---|---|---|
| M1 Workstation | A models the scene. B checks reach. | Both conveyors move loads, contacts are stable and both arms can reach the required pick points, slots, handles and landing poses. |
| M2 Force feedback | A connects sensors. B calibrates them. | Distinguish empty grasps, one-sided contact, stable grasps and drops during test lifts. Retain raw and compensated traces. |
| M3 Joint transport | B controls motion. A supplies preloaded bins. | Test empty, full and uneven loads. A failed grip prevents lifting. Both arms can lower together after a fault. |
| M4 Static sorting and avoidance | B schedules. A verifies. | Sort correctly in indexed mode. Log responses to close crossings, target contention and blocked paths. Observe zero arm collisions. |
| M5 Dynamic infeed | A tracks. B intercepts. | Test random orientations, consecutive same-color parts, missed picks and lost tracks on a moving belt. Count stops and misses. |
| M6 End-to-end integration | Both | Complete randomized infeed through loaded dispatch automatically. Block dispatch for missing or misplaced parts. |
| M7 Evaluation and demo | Both cross-check results | Run controlled comparisons on fixed seeds. Deliver metrics, failure analysis, force traces, demo video and reproduction instructions. |

## 8. Controlled experiments and acceptance targets

| Experiment | Comparison and controls | Measures |
|---|---|---|
| E1 Sorting efficiency | Sequential single-arm vs. parallel dual-arm sorting with identical arrivals and speed in a region both setups can serve | Sorting time, correct parts per minute, simultaneous working time |
| E2 Grasp feedback | Original height and aperture baseline vs. fingertip and wrist feedback | First-attempt success, incorrect grasp decisions, retries, drop rate |
| E3 Collision avoidance | Exclusive shared-zone access vs. predictive avoidance during sorting only, with online protection enabled for both | Collisions, minimum clearance, waiting time and belt downtime |
| E4 Transport | Single arm, dual arms without force feedback and dual arms with force feedback under identical loading, friction and actuator limits | Completion rate, peak tilt, loads on both sides, drops and compartment changes |

E4 tests whether one arm can reliably perform the same carry under identical constraints. If it can, report that result and reassess the benefits of two arms for uneven loads, efficiency and payload range.

| Metric | Definition | Initial target |
|---|---|---:|
| Sorting accuracy | Correctly placed parts before transport / all arrivals, counting misses as errors | ≥ 98% |
| First-attempt grasp success | Parts lifted and held securely on the first attempt / parts attempted | ≥ 95% |
| Arm collisions | Unintended contact events between arms across all test batches | 0 events |
| Part drop rate | Accidental drops after a successful lift / successful lifts | ≤ 2% |
| Joint transport success | Batches landed correctly without drops or compartment changes / batches entering transport | ≥ 95% |
| Peak bin tilt | Largest angle from horizontal from test lift through stable placement | ≤ 5° |
| End-to-end success | Batches meeting Section 1 criteria / all batches started | ≥ 90% |

Freeze seeds, speeds, timeouts, retry limits and decision windows before evaluation. Reuse the same test set across conditions. Cover repeated colors, maximum sizes, uneven loads, congested crossings, empty grasps and one-sided grip loss. Report numerators, denominators and causes of failure. Separate normal batches from injected faults. Zero observed collisions applies only to the tested conditions.
