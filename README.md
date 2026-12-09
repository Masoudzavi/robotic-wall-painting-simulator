# KUKA KR 20 R3100 wall painting: a 2024 coursework model, audited and corrected

<!-- BEGIN ROLLER SUMMARY -->
0 of 544 sampled roller contact targets (0.0%) passed the orientation, joint-limit, clearance and continuity checks with the assumed 0.30 m tool.
<!-- END ROLLER SUMMARY -->

![Computed robot poses from the roller check](docs/media/v1_1/roller_check.gif)
![Wall samples classified by feasibility outcome](docs/media/v1_1/wall_feasibility.png)

<!-- BEGIN ROLLER RESULTS -->
| Measure | Result | Gate |
| --- | --- | --- |
| Feasible share | 0.0% | All per-sample gates |
| Worst orientation error at a computed IK pose | 1.57e-15 rad | ≤ 1e-06 rad |
| Minimum clearance among accepted samples | Unavailable | ≥ 0.02 m |
| Largest accepted joint step | Unavailable | ≤ 5° |
| Branch changes | Unavailable | Subject to the joint-step gate |
| Minimum \|A5\| | Unavailable | Reported as a diagnostic |

The assumed roller axis is 25 mm from the wall. The 50 mm tool capsule extends to that axis, so its signed wall gap is at most -25 mm. The best gap among rejected poses was -25.0 mm. No sample qualified for an accepted trajectory.

### Sensitivity

| Wall distance | Tool length | Feasible share |
| --- | --- | --- |
| 1.00 m | 0.30 m | 0.0% |
| 1.00 m | 0.20 m | 0.0% |
| 1.00 m | 0.40 m | 0.0% |
| 0.80 m | 0.30 m | 0.0% |
| 1.20 m | 0.30 m | 0.0% |
<!-- END ROLLER RESULTS -->

[Project site](https://masoudzavi.github.io/robotic-wall-painting-simulator/) · [Numerical report](docs/data/v1_1/roller_check.json) · [Sensitivity CSV](docs/data/v1_1/sensitivity.csv) · [Joint angles](docs/media/v1_1/joint_angles.png)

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

The study uses capsule geometry and assumed tool dimensions from [the cell configuration](configs/cell.yaml). It checks sampled contact poses and within-stroke continuity. Physical clearance, controller motion, self-collision, dynamics, real paint deposition, and hardware operation remain outside this study.

## Credits

The original 16 January 2024 Group 9 coursework at the University of Rome Tor Vergata credits **Masoud Esmaeili Zavieh Kord, Mohammad Zarvani, Mohammad Hossein Dadfar, and Behnam Salehi**. The lecturer was **Dr Matteo Russo**.

The Python code, audit, and figures are an AI-assisted software reconstruction. The [pinned KUKA model](third_party/kuka/README.md) is supplied under the [Apache 2.0 licence](third_party/kuka/LICENSE). The reconstruction is [MIT-licensed](LICENSE).

## Possible extensions

Mesh collision, dynamics, and time-optimal timing are possible extensions. They are outside the current plan.
