# KUKA KR 20 R3100 wall painting: a 2024 coursework model, audited and corrected

<!-- BEGIN ROLLER SUMMARY -->
At the 2024 base distance of 1.00 m, all four strokes share an uninterrupted sampled run from z = 0.82 to 2.80 m. Bracket clearance and joint limits block z = 0.36–0.80 m on the inner strokes and 0.44–0.72 m on the outer strokes. Below these bands, accepted targets form short, disconnected sampled runs.

The smallest tested base distance with one uninterrupted segment in each of the four strokes is 1.20 m under the stated geometry assumptions (capsule links, assumed 0.30 m tool and 25 mm bracket). That case includes every sampled height in all four strokes.

At 1.00 m, 84.9% of sampled targets passed. These checks describe sampled poses and adjacent steps.
<!-- END ROLLER SUMMARY -->

![Computed robot poses from the roller check](docs/media/v1_1/roller_check.gif)
![Wall samples classified by feasibility outcome](docs/media/v1_1/wall_feasibility.png)

<!-- BEGIN WALL CAPTION -->
Wall samples at the 1.00 m base distance. The longest runs start at z = 0.74–0.82 m. The low accepted pieces are separated from the upper runs by clearance and joint-limit failures.
<!-- END WALL CAPTION -->

<!-- BEGIN ROLLER RESULTS -->
| Measure | Result | Gate |
| --- | --- | --- |
| Continuous paintable length | 8.08 m | Sum of the longest sampled run per stroke |
| Feasible share | 84.9% | All per-sample gates |
| Worst orientation error at a computed IK pose | 1.78e-15 rad | ≤ 1e-06 rad |
| Minimum clearance among accepted samples | 0.020 m | ≥ 0.02 m |
| Largest accepted joint step | 3.01° | ≤ 5° |
| Uninterrupted sampled stroke segments | 14 | Resets at every gap and stroke boundary |
| Branch changes | 0 | Subject to the joint-step gate |
| Minimum \|A5\| | 23.43° | Reported as a diagnostic |

At nominal contact, the shaft capsule alone has 75 mm of wall clearance. An assumed 25 mm square bracket fills the space from the shaft endpoint to the roller axis and is checked against both planes. The separate roller cylinder is checked against the floor and allowed to touch the wall. The accepted targets form 14 separate sampled stroke segments.

### Longest run on each stroke

Continuous paintable length sums the longest accepted run on each stroke. Its endpoints come from the sampled grid.

| Stroke X | Longest sampled Z range | Length |
| --- | --- | --- |
| -0.30 m | 0.74–2.80 m | 2.06 m |
| -0.10 m | 0.82–2.80 m | 1.98 m |
| 0.10 m | 0.82–2.80 m | 1.98 m |
| 0.30 m | 0.74–2.80 m | 2.06 m |

### Tool length and shaft setback

| Wall distance | Tool length | Shaft setback | Feasible share | Segments | Continuous paintable length |
| --- | --- | --- | --- | --- | --- |
| 1.00 m | 0.30 m | 0.10 m | 84.9% | 14 | 8.08 m |
| 1.00 m | 0.20 m | 0.10 m | 93.4% | 12 | 8.52 m |
| 1.00 m | 0.40 m | 0.10 m | 73.2% | 18 | 7.40 m |
| 1.00 m | 0.30 m | 0.05 m | 84.9% | 14 | 8.08 m |
| 1.00 m | 0.30 m | 0.15 m | 84.9% | 14 | 8.08 m |

The tested bracket offsets give the same accepted share and continuous paintable length because the binding bracket end stays at the roller axis as the shaft setback changes.
<!-- END ROLLER RESULTS -->

### Base-distance sweep

![Accepted sampled share and summed longest-run length versus base distance](docs/media/v1_1/base_distance_sweep.png)

[Project site](https://masoudzavi.github.io/robotic-wall-painting-simulator/) · [Numerical report](docs/data/v1_1/roller_check.json) · [Sensitivity CSV](docs/data/v1_1/sensitivity.csv) · [Joint angles](docs/media/v1_1/joint_angles.png) · [Stroke segments](docs/data/v1_1/stroke_segments.csv) · [Continuity breaks](docs/data/v1_1/continuity_breaks.csv)

## What was corrected

- The [model errata](docs/errata.md) explains the corrected flange offset, joint mapping, and limits.
- The [coursework errata](docs/errata.md#findings-in-the-2024-coursework-code) records the historical waypoint and dynamics issues.
- The [v1 errata](docs/errata.md#errors-in-v1-december-2026) preserves the evidence from the [superseded coursework demo](https://github.com/Masoudzavi/robotic-wall-painting-simulator/tree/v1.0-coursework-demo).

## My contribution

<!-- MASOUD: write this section yourself -->

## Run on Windows

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe scripts/run_roller_check.py --workers 4
```

[Lessons](docs/learn/START_HERE.md) · [Historical research gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html)

## Limitations

Clearance is checked at sampled poses against wall and floor planes using simplified arm and shaft capsules, a bracket box, and a roller cylinder. Swept motion, self-collision, complete KUKA link meshes, dynamics, and physical roller contact force are outside the study. The bracket dimensions and other assumptions are listed in [the cell configuration](configs/cell.yaml).

## Credits

The original 16 January 2024 Group 9 coursework at the University of Rome Tor Vergata credits **Masoud Esmaeili Zavieh Kord, Mohammad Zarvani, Mohammad Hossein Dadfar, and Behnam Salehi**. The lecturer was **Dr Matteo Russo**.

The Python code, audit, and figures are an AI-assisted software reconstruction. The [pinned KUKA model](third_party/kuka/README.md) is supplied under the [Apache 2.0 licence](third_party/kuka/LICENSE). The reconstruction is [MIT-licensed](LICENSE).

## Possible extensions

Mesh collision, dynamics, and time-optimal timing are possible extensions. They are outside the current plan.
