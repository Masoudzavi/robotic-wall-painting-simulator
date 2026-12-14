# KUKA KR 20 R3100 — Robotic Wall-Painting Feasibility Study

How does the distance between the robot base and the wall affect a roller’s reach? This numerical study combines a verified kinematic model, orientation-constrained inverse kinematics, geometric clearance checks and joint-velocity limits.

[Project website](https://masoudzavi.github.io/robotic-wall-painting-simulator/) · [Research Gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html) · [Learning path](docs/learn/START_HERE.md) · [Student exercises](docs/learn/EXERCISES.md)

## Main findings

<!-- BEGIN ROLLER SUMMARY -->
At a roller speed of 0.25 m/s, all four strokes passed at every sampled height at 9 tested base distances (1.20–1.60 m).

The sweep tested 17 base distances at 0.05 m intervals using capsule links, an assumed 0.30 m tool and an assumed 25 mm square bracket.

At the 2024 base distance of 1.00 m, all four strokes share an uninterrupted sampled run from z = 0.82 to 2.80 m. Bracket clearance and joint limits block z = 0.36–0.80 m on the inner strokes and 0.44–0.72 m on the outer strokes. Below these bands, accepted targets form short, disconnected sampled runs. At 1.00 m, 468 of 544 targets passed (86.0%) across 8 separate sampled segments.

The inner strokes pass in front of the robot, where |A5| approaches zero (a wrist singularity) and the need for faster wrist rotation can limit continuity at larger base distances.
<!-- END ROLLER SUMMARY -->

![Accepted pose snapshots from the corrected v1.1 roller study](docs/media/v1_1/roller_check.gif)

The animation shows snapshots from each accepted sequence. Blank frames mark gaps and changes of stroke.

![Wall samples classified by feasibility outcome](docs/media/v1_1/wall_feasibility.png)

<!-- BEGIN WALL CAPTION -->
Wall samples at the 1.00 m base distance. The longest runs start at z = 0.74–0.82 m. The low accepted pieces are separated from the upper runs by clearance and joint-limit failures.
<!-- END WALL CAPTION -->

## Engineering method

The [kinematic reconciliation](docs/provenance/dh_reconciliation.md) compares both position and orientation against the pinned KUKA `tool0` frame. For each roller target, the solver searches for full-pose solutions over a range of tool tilts. It filters candidates by joint travel and clearance, then chooses a sequence that minimizes the sum of squared joint displacements within each stroke.

## Results at the coursework base distance

<!-- BEGIN ROLLER RESULTS -->
| Measure | Result | Gate |
| --- | --- | --- |
| Longest sampled stroke length (summed) | 8.08 m | Sum of the longest sampled run per stroke |
| Feasible share | 86.0% | All per-sample gates |
| Worst orientation error at a computed IK pose | 1.78e-15 rad | ≤ 1e-06 rad |
| Minimum clearance among accepted samples | 0.020 m | ≥ 0.02 m |
| Peak interval-average joint velocity fraction | 23.6% | ≤ 80% of each joint’s rated speed |
| Largest stored joint step | 6.79° | Diagnostic only. 16 intervals exceed 5° |
| Uninterrupted sampled stroke segments | 8 | Resets at every gap and stroke boundary |
| Branch changes | 0 | Within velocity-checked segments |
| Minimum \|A5\| | 23.43° | Reported as a diagnostic |

At nominal contact, the shaft capsule alone has 75 mm of wall clearance. An assumed 25 mm square bracket fills the space from the shaft endpoint to the roller axis and is checked against both planes. The separate roller cylinder is checked against the floor and allowed to touch the wall.

### Longest run on each stroke

Add the endpoint-to-endpoint length of the longest accepted sequence on each stroke. Each endpoint lies on the sampled grid.

| Stroke X | Longest sampled Z range | Length |
| --- | --- | --- |
| -0.30 m | 0.74–2.80 m | 2.06 m |
| -0.10 m | 0.82–2.80 m | 1.98 m |
| 0.10 m | 0.82–2.80 m | 1.98 m |
| 0.30 m | 0.74–2.80 m | 2.06 m |

### Tool length and shaft setback

| Wall distance | Tool length | Shaft setback | Feasible share | Segments | Longest sampled stroke length (summed) |
| --- | --- | --- | --- | --- | --- |
| 1.00 m | 0.30 m | 0.10 m | 86.0% | 8 | 8.08 m |
| 1.00 m | 0.20 m | 0.10 m | 94.1% | 8 | 8.52 m |
| 1.00 m | 0.40 m | 0.10 m | 74.6% | 10 | 7.40 m |
| 1.00 m | 0.30 m | 0.05 m | 86.0% | 8 | 8.08 m |
| 1.00 m | 0.30 m | 0.15 m | 86.0% | 8 | 8.08 m |

The tested bracket offsets give the same accepted share and summed longest sampled stroke length because the binding bracket end stays at the roller axis as the shaft setback changes.

### Roller speed sensitivity

At 0.25 m/s, 1.40 m ranks first among the tested distances. The ranking maximizes the sum of the longest sampled runs, then favors the lowest peak velocity fraction and finally the shorter distance. The solver searches for a path at each speed.

For each 20 mm interval, the checker subtracts the stored KUKA joint angles directly and divides the absolute differences by the travel time. Each average rate must stay within 80% of that joint’s KUKA limit. The table gives the highest of these interval-average rates as a fraction of the corresponding joint limit across accepted intervals.

| Distance | Roller speed | Accepted | Segments | Longest-run total | Peak fraction |
| --- | --- | --- | --- | --- | --- |
| 1.00 m | 0.15 m/s | 468/544 | 8 | 8.08 m | 14.14% |
| 1.00 m | 0.25 m/s | 468/544 | 8 | 8.08 m | 23.57% |
| 1.00 m | 0.40 m/s | 468/544 | 8 | 8.08 m | 37.71% |
| 1.40 m | 0.15 m/s | 544/544 | 4 | 10.80 m | 12.93% |
| 1.40 m | 0.25 m/s | 544/544 | 4 | 10.80 m | 21.56% |
| 1.40 m | 0.40 m/s | 544/544 | 4 | 10.80 m | 34.49% |
<!-- END ROLLER RESULTS -->

### Base-distance sweep

![Accepted sampled share and summed longest-run length versus base distance](docs/media/v1_1/base_distance_sweep.png)

### Data and verification

[Technical report](docs/v1_1_status.md) · [Numerical report and joint coordinates](docs/data/v1_1/roller_check.json) · [Sensitivity CSV](docs/data/v1_1/sensitivity.csv) · [Per-stroke joint peaks and locations](docs/data/v1_1/stroke_velocities.csv) · [Joint angles](docs/media/v1_1/joint_angles.png) · [Stroke segments](docs/data/v1_1/stroke_segments.csv) · [Continuity breaks](docs/data/v1_1/continuity_breaks.csv)

## What was corrected

- The [model errata](docs/errata.md) explains the corrected flange offset, joint mapping, and limits.
- The [coursework errata](docs/errata.md#findings-in-the-2024-coursework-code) records the historical waypoint and dynamics issues.
- The [v1 errata](docs/errata.md#errors-in-v1-december-2026) preserves the evidence from the [superseded coursework demo](https://github.com/Masoudzavi/robotic-wall-painting-simulator/tree/v1.0-coursework-demo).

## Project background

The original 16 January 2024 Group 9 coursework at the University of Rome Tor Vergata credits **Masoud Esmaeili Zavieh Kord, Mohammad Zarvani, Mohammad Hossein Dadfar, and Behnam Salehi**. The lecturer was **Dr Matteo Russo**.

### My contribution

I developed the original robotic wall-painting project during my MSc in Mechatronics Engineering at the University of Rome Tor Vergata in 2024.

My work focused on robot kinematics, workspace analysis, trajectory planning, mathematical modelling, and simulation. I subsequently extended the project through KUKA model verification, constrained inverse kinematics, geometric clearance analysis, velocity-constrained path planning, and systematic feasibility studies.

This repository represents the evolution of my original engineering work into a reproducible, technically documented, open-source robotics project.

## Reproduce the study

From the repository root, use Python 3.11 or 3.12. These PowerShell commands install the project, run the tests and recompute the full roller study.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe scripts/run_roller_check.py --workers 4
```

On macOS or Linux, create the environment with `python3 -m venv .venv` and use `.venv/bin/python`. To regenerate the figures and pages from the stored report, replace `--workers 4` with `--from-report docs/data/v1_1/roller_check.json`. The [learning path](docs/learn/START_HERE.md) covers the historical workspace and trajectory calculations.

## Limitations

Clearance is checked at sampled poses against wall and floor planes using simplified arm and shaft capsules, a bracket box, and a roller cylinder. Swept motion, self-collision, complete KUKA link meshes, dynamics, and physical roller contact force are outside the study. The 0.30 m tool offset is an unconfirmed interpretation of the historical model. The bracket and roller dimensions are assumptions. Instantaneous speeds, accelerations and motion between samples remain unvalidated. See [the cell configuration](configs/cell.yaml).

## Software and licensing

The Python code, audit, and figures are an AI-assisted software reconstruction. The [pinned KUKA model](third_party/kuka/README.md) is supplied under the [Apache 2.0 licence](third_party/kuka/LICENSE). The reconstruction is [MIT-licensed](LICENSE).
