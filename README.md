# 6-DOF Robotic Wall Painting — Reproducible Coursework Reconstruction

**Robotics & mechatronics engineering · University of Rome Tor Vergata · 2024 original group project / 2026 software reconstruction**

![Recomputed 6R manipulator model and idealized wall raster](docs/media/simulation_overview.png)

> **Scope & safety:** this is a research/educational **software demonstrator**, **not** a deployable robot painting system. Desired wall paths, mathematical reachability and logical task-state simulations are **different** from verified continuous, orientation-constrained, collision-free robot motion. No real paint application, physical force regulation or hardware operation is demonstrated.

> **New to robotics?** Start with the [guided learning path](docs/learn/START_HERE.md), run the small [examples](examples/), and use the [student exercises](docs/learn/EXERCISES.md).  
> **Hiring or research review?** Read the [v1 outputs and their limits](#v1-computational-outputs-superseded), [source-to-feature traceability](docs/source_to_feature_matrix.md), and [limitations](docs/limitations.md).

## See the interactive case study

The [interactive project website](https://masoudzavi.github.io/robotic-wall-painting-simulator/) includes an animated wall-raster planner, a six-joint FK explorer, generated figures and downloadable numerical results. Follow the local preview instructions below to serve the same site from `docs/`.

![Computed 6R joint configurations for each position-only wall target](docs/media/position_ik_robot_animation.gif)

v1 result: in 80 of 116 samples the wrist crosses the wall plane (worst 0.28 m), and no sample holds the tool within 30° of the wall normal. Measured in docs/data/baseline_v1.json. Kept as the starting point for v2.

The v1 position-only demo is superseded. See the [v2 roadmap](#next-research-milestones) and [baseline diagnostics](docs/data/baseline_v1.json). The diagnostic uses straight link centrelines, an infinite wall plane, and the coursework end frame. It measures the recorded samples in the coursework model. Hardware clearance and roller contact still require separate validation.

[View the separate idealized raster GIF](docs/media/coverage_animation.gif).

**Project objective:** reconstruct and test parts of a 2024 MSc Robot Mechanics group study of a roller-based robotic wall-painting system. The historical coursework examined manipulator selection, a DH model, conceptual paint/refill operations, task trajectories, Inventor joint dynamics and proposed sensors. The modern Python code implements independently testable computations, while separating unverified ideas and assumptions.

## Research Gallery v2

The [Research Gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html) uses eight new figures to explain the 2024 coursework's forward kinematics, workspace sampling, and joint and Cartesian waypoint tables. The figures come from the 2026 AI-assisted Python reconstruction. The [historical waypoint studies](docs/learn/07_JOINT_TRAJECTORIES.md) and the modern 116-target raster are separate numerical examples.

![Sampled end-frame workspace, reference arm pose, and historical target points](docs/media/research/04_workspace_targets.png)

The workspace examples sample 3,420 end-frame positions in 3D and project 4,307 samples onto the X–Z axes with the first joint fixed. The trajectory examples interpolate six waypoint sets over five assumed seconds, with zero velocity at each knot. The [model comparison](docs/learn/05_SOURCE_MODELS.md) retains the 453 mm and 153 mm final-link offsets and the alternate twist signs as separate historical variants. MATLAB output equivalence, hardware calibration, collision clearance, and force and torque behavior remain unverified. See the [source audit](docs/original_coursework/PROVENANCE_AND_RIGHTS.md).

```bash
python -m wall_painting.research_gallery --out docs
```

Browse the [numerical data](docs/data/research/), [eight figures](docs/media/research/), or the [extended learning path](docs/learn/START_HERE.md#historical-workspace-and-trajectory-lessons). To preview the gallery on your branch, serve `docs/` locally and open `research.html`.

The [joint-limit compatibility report](docs/data/research/joint_limit_compatibility.json) identifies 10 angles outside the historical workspace study bounds. It compares two coursework records in their recorded degree convention. Physical KUKA feasibility would require a calibrated model and verified limits. The joint and Cartesian examples interpolate separate waypoint tables.

## v1 computational outputs (superseded)

All numbers below are produced by `python -m wall_painting.release --out docs` and committed in [`docs/data/metrics.json`](docs/data/metrics.json):

| Quantity | Reported value | Interpretation |
|:---|---:|:---|
| Robot kinematic model | 6 revolute joints | Source-derived DH chain; **not** calibrated KUKA geometry |
| Example wall | 0.8 × 2.8 m | Dimension in main 2024 course slides |
| Assumed virtual roller width | 0.20 m | Demonstration input, **not** a measured roller |
| Largest sampled joint increment | 0.204 rad | Per-waypoint numeric difference; **not** motor speed or dynamics |
| Independently seeded isolated IK checks | 12 / 12 targets solved | Additional sparse diagnostic; no collision check |
| Fault-and-recover logical simulation | Each target recorded once | Deterministic waypoint ledger with virtual timing |
| Example recovery delay | 2.0 s | **Configured virtual duration**, not benchmark or real-time measurement |

![Task scenarios with a synthetic fault](docs/media/task_scenarios.png)

## What actually runs

| Component | Implementation | Important limitation |
|:---|:---:|:---|
| Source-derived 6R standard-DH FK / homogeneous transforms | ✅ | Uncalibrated frame convention |
| Geometric Jacobian (6×6) | ✅ | Numerical derivative test on translational part |
| Position-only multi-start IK + 116-sample joint sequence | ✅ | Uses illustrative ±π bounds; no wall collision checking |
| Full 6D pose IK on known reachable test poses | ✅ | Does not solve a validated painting path |
| Zero-end-velocity cubic joint interpolation | ✅ | Interpolation mathematics, not executed motor control |
| 2D serpentine painting target path & idealized footprint | ✅ | Does not enforce pose, tool alignment or physical contact |
| Synthetic state machine (move, refill, paint, stop, resume) | ✅ | Event simulation with virtual clock, not sensor/hardware control |
| Fault injection & exactly-once logical waypoint commits | ✅ | Does not implement industrial controller safety requirements |
| Recomputed PNG figures, two GIFs, CSV and JSON audit data | ✅ | Computational results only |
| Responsive interactive GitHub Pages case study | ✅ | Browser illustration, not verified robotic execution |
| Actual KR 20 R3100 calibrated URDF integration | ❌ | Follow-on task, no vendor meshes included |
| Collision-free 6D tool-pose trajectory and force control | ❌ | **Not** claimed or implied |
| Mass/inertia verified inverse dynamics, ROS 2 control or real painting | ❌ | Not supported by the present evidence |

## Installation

Python **3.10+**. Clone your repository and create a virtual environment:

```bash
python -m venv .venv
# Windows PowerShell:
.\.venv\Scripts\Activate.ps1
# macOS/Linux:
# source .venv/bin/activate
python -m pip install -e ".[dev]"
python -m pytest
python -m wall_painting.release --out docs
```

To explore the website locally:

```bash
cd docs
python -m http.server 8000
```

Open `http://localhost:8000` in a browser. The site is static; GitHub Pages does not need a server-side Python runtime.

To generate the earlier standalone numerical baseline:

```bash
python -m wall_painting.demo --output outputs
```

To audit the published v1 joint samples and regenerate `docs/data/baseline_v1.json`:

```bash
python -m wall_painting.feasibility
```

## Repository structure

```text
robotic-wall-painting-simulator/
├── src/wall_painting/
│   ├── kinematics.py      # Source-derived standard DH FK / 6×6 Jacobian
│   ├── ik.py              # Bounded position-only numerical IK
│   ├── pose_ik.py         # Experimental full-pose IK diagnostics
│   ├── trajectory.py      # Zero-velocity cubic interpolation
│   ├── coverage.py        # Idealized wall raster and footprint
│   ├── tracking.py        # Sequential position-only IK sample diagnostics
│   ├── task.py            # Deterministic task events, fault and recovery
│   ├── diagnostics.py     # Sparse waypoint IK checks
│   └── release.py         # Figure, GIF, CSV and JSON reproducibility
├── tests/                 # pytest regression and invariant tests
├── docs/                  # GitHub Pages static website
│   ├── index.html         # Interactive research case study
│   ├── app.js             # Browser-only raster and FK explorers
│   ├── media/             # Computed figures and animation
│   └── data/              # Computed metrics and CSV/event logs
├── .github/workflows/     # Python CI and Pages deployment
├── ATTRIBUTION.md         # Original group credits and code provenance
├── AGENTS.md              # Rules for future Codex modifications
├── RELEASE_CHECKLIST.md  # Publication rights/accuracy review
└── LICENSE               # MIT license on new reconstruction code
```

## Mathematical and scientific assumptions

- The original MATLAB Live Script had six DH rows. Source distance entries were converted from millimetres to metres. This creates a consistent *internal mathematical convention*, **not** a validated KUKA manufacturer's model.
- The first project deck uses a **2.8 m high × 0.8 m wide** wall. A much later short portfolio summary mentions **2.8 m × 7.0 m**; this repo explicitly models the former. The demonstration wall plane is `y=1.0 m`, and its left boundary `x=-0.4 m` is a new assumption for the reconstructed example.
- The synthetic footprint width is 0.20 m; it is not inferred from a physical roller. Ideal coverage assumes rectangular swaths and ignores orientation, standoff, slipping, paint overlap, force and obstacles.
- The software's **full-pose IK test** uses a target produced by the same model's FK, proving numerical consistency, not independent real-world calibration.
- The state-machine durations are assumed parameters. A 2.0-second recovery delay in the JSON is a scripted virtual value, **not** measured wall time, detection latency or physical recovery time.
- The 116-sample position-only IK joint sequence (including near-neighbor regularization) does **not** establish a continuous-time, oriented, collision-safe painting trajectory.
- The originally proposed 9 kg tool payload and 2 N wall force are *design inputs*, not proven actuator capability or contact force regulation.
- No mass/inertia or torque curves from the original Autodesk Inventor slide deck have been copied into this repository, because the available source does not support independently validating the original calculations.

Additional detail: [`docs/source_to_feature_matrix.md`](docs/source_to_feature_matrix.md), [`docs/methodology.md`](docs/methodology.md) and [`docs/limitations.md`](docs/limitations.md).

## Original contributors and authorship

The original **16 January 2024 Group 9** project credits: **Masoud Esmaeili Zavieh Kord, Mohammad Zarvani, Mohammad Hossein Dadfar, and Behnam Salehi**. Lecturer: **Dr Matteo Russo**, University of Rome Tor Vergata.

This repository is a **new 2026 Python software reconstruction** of the educational problem, created with AI assistance and subject to the owner's final engineering review. It is not a verbatim upload of the 2024 team's code; individual 2024 contributions have not been independently established. Refer to [`ATTRIBUTION.md`](ATTRIBUTION.md).

## Third-party references and licensing

The KUKA ROS model project documents a `kr20_r3100` robot: https://github.com/kuka-ros/kuka_robot_descriptions. Other resources used for conceptual comparison are documented in [`docs/reference_repos.md`](docs/reference_repos.md). **No source code, manufacturer mesh, CAD, or teammate-owned image was copied from those repositories into this package.** Review third-party licenses before any future import.

The [`MIT license`](LICENSE) covers the 2026 reconstruction's software, documentation and generated figures. The university's original slide decks, MATLAB source, and any teammate/vendor assets are **not included or licensed here**.

## Learning resources for MSc students

- [Start here: guided learning route](docs/learn/START_HERE.md)
- [Lesson 1 — 6R forward kinematics and Jacobians](docs/learn/01_KINEMATICS.md)
- [Lesson 2 — IK and reachability versus feasibility](docs/learn/02_INVERSE_KINEMATICS.md)
- [Lesson 3 — Wall raster and idealized coverage](docs/learn/03_COVERAGE.md)
- [Lesson 4 — Task state machine and fault recovery](docs/learn/04_FAULT_RECOVERY.md)
- [Exercises, verification tasks and project extensions](docs/learn/EXERCISES.md)
- [How to contribute or report bugs](CONTRIBUTING.md)

## Next research milestones

- M0 Baseline as failing tests: done (see docs/data/baseline_v1.json).
- M1 One verified robot model: adopt the KUKA KR 20 R3100 URDF, map the coursework DH table to it, source every tool and cell value.
- M2 Oriented, continuous paths: closed-form IK, roller held normal to the wall, no configuration jumps, URDF joint limits.
- M3 Collisions and feasibility: mesh-based clearance to wall, floor and itself; wall feasibility map; base placement study.
- M4 Dynamics: inverse dynamics with URDF inertials and the tool; torques against effort limits; comparison with the 2024 Inventor study.
- M5 Visuals and lessons: 3D viewer with clearance colouring; notebook lessons.
- M6 Release v2.0.0: rewritten README, contribution statement, changelog naming the v1 errors.

**This repository must not be used to drive a physical robot without independent, professional safety engineering and validation.**
