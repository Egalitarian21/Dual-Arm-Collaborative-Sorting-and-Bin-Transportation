# Dual-Arm Collaborative Sorting and Bin Transportation

[简体中文](README.md) · **English**

![Parts arrive on the infeed, the arms sort them, and the loaded bin leaves on the outfeed](results/M7_Evaluation/filmstrip.png)

Two ALOHA 2 arms track moving parts in MuJoCo, sort them by color and carry the loaded bin together to an outfeed conveyor. An RGB-D camera locates parts and handles. Fingertip contact and wrist loads tell the controller when the arms have secured a grasp and taken the weight.

[Main program](src/M6_Integration/pipeline.py) · [Perception experiments in Chinese](docs/PERCEPTION.md) · [Historical evaluation](docs/M7_Evaluation/README.en.md) · [Reproduction guide](docs/M7_Evaluation/REPRODUCE.md)

## Quick start

Run these commands from the repository root with Conda and OpenGL available. The simulated camera needs rendering even when the viewer is closed. Skip the first command if the `air5058-m1` environment already exists.

```powershell
conda env create -f config/environment.yml
conda activate air5058-m1
python -B src/M6_Integration/pipeline.py --seed 7 --out local_runs/seed7
```

The [pipeline](src/M6_Integration/pipeline.py) uses the standard bin pose by default. In `local_runs/seed7/`, check `ok`, `final` and `collisions` in `batch.json` for the outcome. The file `forces.csv` contains sensor readings from sorting. Add `--viewer` to watch the simulation. The following run shifts the initial bin position by up to 10 mm along each horizontal axis and varies yaw by up to 3° in either direction.

```powershell
python -B src/M6_Integration/pipeline.py --seed 7 --vary-bin --out local_runs/shifted7
```

In the [perception trials](results/M7_Evaluation/perception/), both the standard and randomized settings completed 10/10 batches with 70/70 correct placements and no recorded arm collisions per setting. These results cover only the simulated conditions tested. The repository includes a preview and a [script to generate the full video locally](src/M7_Evaluation/demo.py).

[M1 Workstation](docs/M1_WorkStation/README.md) · [M2 Force feedback](docs/M2_ForceFeedback/README.md) · [M3 Transport](docs/M3_CooperativeTransportation/README.md) · [M4 Sorting](docs/M4_StaticSorting/README.md) · [M5 Tracking](docs/M5_DynamicInfeed/README.md) · [M6 Integration](src/M6_Integration/pipeline.py) · [M7 Evaluation](docs/M7_Evaluation/README.en.md)

## 1. Industrial task and completion criteria

An upstream line delivers mixed parts of two colors in three sizes. A downstream station receives sorted bins in batches. As seen from above, the arms place **blue parts on the left and red parts on the right**. After visual inspection, the arms grasp opposite handles, lift the same loaded bin, move it to the outfeed, set it down and release it before the belt starts.

Timing starts with seven parts initialized on the infeed and ends after the bin clears the exit line and passes inspection. A successful batch completes the sequence with all seven parts in the correct compartments, no arm collisions and no recorded unexpected contacts. The pipeline logs retries after missed detections and failed grasps separately.

Sorting measures how much the arms work in parallel and how closely they approach each other. Transport measures how the arms share the load, maintain the bin pose and respond to faults.

## 2. Workstation and physical model

```text
             Overhead RGB-D view, upstream at the top
     ┌───────────────────────────────────────────────┐
     │ Infeed     blue   red   red   blue   …     →  │
     └───────────────────────────────────────────────┘
     ┌────────────────── Workbench ──────────────────┐
     │ Left base                          Right base │
     │                 ┌──────┬──────┐               │
     │     Left handle │ Blue │ Red  │ Right handle  │
     │                 └──────┴──────┘               │
     │                    Carry ↓                    │
     └───────────────────────────────────────────────┘
     ┌───────────────────────────────────────────────┐
     │ Outfeed           Landing zone        → Exit  │
     └───────────────────────────────────────────────┘
```

The [workstation](src/M1_WorkStation/workstation.py) uses the [ALOHA 2 model](baseline/aloha/README.md), parallel grippers with rubber pads and an overhead RGB-D camera. The bin floor, walls, divider and handles form one free rigid body. Each part moves independently. Simulated contact and friction drive grasping and conveyor motion.

| Component | Geometry and behavior |
|---|---|
| Parts | Small, medium and large parts measure 40 × 26 × 30, 48 × 32 × 36 and 56 × 38 × 42 mm respectively. Each weighs 40 g. |
| Infeed | Each batch has seven parts with a red-to-blue split of 3:4 or 4:3. The seed controls order, orientation and lateral offsets. |
| Bin | The body measures 290 × 180 × 60 mm. The floor, walls and divider are 5 mm thick. Each compartment has a single layer of 2 × 2 slots. |
| Handles | The centers are 340 mm apart. Each grip is 22 mm thick. |
| Conveyors | The infeed moves to the right. The outfeed stays still during placement and starts after both arms release and withdraw. |

## 3. Batch workflow

```mermaid
flowchart TD
    A[Detect and track incoming parts] --> B[Reserve parts and slots and check trajectories]
    B --> C[Left arm picks blue]
    B --> D[Right arm picks red]
    C --> E[Each arm verifies its grasp and places the part]
    D --> E
    E -->|Parts remain| A
    E -->|Sorting complete| F{Three consecutive frames pass inspection?}
    F -->|No| G[Block dispatch and log the reason]
    F -->|Yes| H[Locate handles, grasp and test lift together]
    H --> I{Both wrists carry load?}
    I -->|No| G
    I -->|Yes| J[Carry together, confirm support, release and withdraw]
    J --> K{Placement passes inspection?}
    K -->|No| G
    K -->|Yes| L[Start the outfeed and inspect at the exit]
```

### 3.1 Tracking and scheduling

[Dynamic tracking](docs/M5_DynamicInfeed/README.md) assumes single-file motion without overtaking. The camera estimates velocity from two frames 200 ms apart. The controller combines that estimate with the commanded belt speed to predict the intercept. When the gripper blocks the view, belt commands update the estimate. The belt travels at 100 mm/s between work windows and up to 9 mm/s during tracking.

The [sorting scheduler](docs/M4_StaticSorting/README.md) gives each part and slot a single reservation. The arms can start at different times and complete their picks independently. Long runs of one color can serialize sorting. A missed detection pauses the belt for another observation. After a first missed grasp, the controller retains the task for a retry.

### 3.2 Inspection

The [pipeline](src/M6_Integration/pipeline.py) checks three consecutive frames before transport, after placement and beyond the exit line. Each check requires a clear infeed, no pending tasks or reservations, open grippers, seven parts with the expected color counts, outlines inside the correct compartments and stable handles within the allowed region. A missing or misplaced part blocks further motion and the pipeline records the failed stage.

## 4. Collision avoidance and fault handling

| Check | Controller behavior |
|---|---|
| Trajectory prediction | The [clearance check](src/M4_StaticSorting/safety.py) samples future commands on a separate two-arm model and subtracts a braking allowance. The sorting scheduler searches start offsets for a predicted margin of at least 60 mm. |
| Online clearance | Joint encoders update arm geometry every 2 ms. A gap below 15 mm triggers a protective stop. |
| Obstacles | The [depth check](src/M4_StaticSorting/depth_guard.py) builds a height map on a 2 mm grid. During sorting motion it refreshes every 0.2 s and checks the next 0.24 s of travel. |
| Grip loss and blockage | If a grip fails during transport, the controller stops translation and attempts to lower the load. A persistent obstruction stops the simulation and the controller logs the cause. |

These thresholds apply to this simulation. A single camera can miss thin, fully occluded or fast-moving obstacles. Discrete checks cannot guarantee continuous clearance. The system has no general obstacle rerouting or sorting correction routine and has yet to be validated on hardware.

## 5. Force feedback and cooperative transport

### 5.1 Grasp verification

The [sensor module](docs/M2_ForceFeedback/README.md) provides two tactile sensors per gripper and force, torque and acceleration measurements at each wrist. The controller transforms readings into world coordinates, compensates for translational inertia and measures the stationary unloaded bias. Once both fingers maintain contact at a stable opening, the arm performs a test lift and checks the vertical load. The independent scoring routine uses ground-truth part height.

### 5.2 Loaded bin dispatch

The [transport controller](docs/M3_CooperativeTransportation/README.md) estimates bin center and yaw from RGB-D observations of both handles. Once both grips are secure, the arms lift 12 mm together. They continue to 25 mm after confirming load at both wrists. A single bin trajectory drives both gripper targets. Differential horizontal force adjusts each target by up to 0.5 mm. After lowering, both measured upward loads must fall to 0.15 N or less before release. The independent evaluation records bin tilt.

Under quasi-static conditions with negligible handle moments, let `M` be total mass, `D` the handle spacing, `x` the distance from the left handle to the center of mass and `g` gravitational acceleration. The approximate loads are `F_left ≈ Mg(D−x)/D` and `F_right ≈ Mgx/D`. An off-center load can therefore produce different vertical forces at the two wrists.
