# Start here — learn 6R robotics through a wall-painting case study

**Audience:** MSc robotics and mechatronics students familiar with basic matrices and Python.  
**Format:** short explanations, executable examples, tests, and exercises.  
**Status:** educational numerical reconstruction; **no physical robot or paint control**.

## What you will learn

1. Model a six-revolute-joint (6R) serial robot using Denavit–Hartenberg parameters.
2. Compute end-effector transformations, translational Jacobians, and inverse kinematics.
3. Plan a serpentine Cartesian raster of *target points* and quantify **idealized** coverage.
4. Test logical state machines for simulated faults and recoveries.
5. Distinguish numerically consistent code from a physically feasible industrial robot application.

## Get running — about 15 minutes

You need Python 3.10+ and Git. From the repository directory:

Create and activate a virtual environment:

```powershell
# Windows PowerShell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m pytest
.\.venv\Scripts\python.exe examples/01_forward_kinematics.py
.\.venv\Scripts\python.exe examples/02_wall_coverage.py
.\.venv\Scripts\python.exe examples/03_fault_recovery.py
```

For macOS/Linux, use `python3 -m venv .venv` and replace `.\.venv\Scripts\python.exe` with `.venv/bin/python`. You can also activate the environment and use `python` directly.

With the environment active, run these commands to reproduce the archived examples, historical Research Gallery, and corrected roller study, respectively.

```bash
python -m wall_painting.release --out docs
python -m wall_painting.research_gallery --out docs
python scripts/run_roller_check.py --workers 4
```

The **Python code is the calculation engine**, and the static website in `docs/` is a separately implemented visualization. GitHub Pages does not execute Python on the server.

## Suggested learning sequence

| Time | Learning module | Try this |
|---|---|---|
| 15 min | [1. DH and forward kinematics](01_KINEMATICS.md) | Change one joint and compare XYZ |
| 20 min | [2. Inverse kinematics](02_INVERSE_KINEMATICS.md) | Attempt an unreachable target |
| 20 min | [3. Raster coverage](03_COVERAGE.md) | Change assumed roller width |
| 15 min | [4. Logical fault recovery](04_FAULT_RECOVERY.md) | Interrupt at a selected waypoint |
| Ongoing | [Verification exercises](EXERCISES.md) | Add a regression test |

## What not to conclude

- The source-derived DH model is **not** a calibrated model of the KUKA KR 20 R3100.
- Solving *position-only* IK at 116 points is **not** equivalent to collision-free, continuous 6D robot painting.
- A 100% rectangular footprint is **not** verified paint deposition or uniformity.
- `SAFE_STOP` and `RECOVERY` are names of **software events**, not certified hardware safety functions.
- The 2024 course materials and 2026 reconstruction are separately credited in [ATTRIBUTION.md](../../ATTRIBUTION.md).

For technical interview preparation, explain **what you tested, what you assumed, and what you would validate next**.

## Historical workspace and trajectory lessons

Follow the 2024 waypoint and workspace examples through the 2026 Python reconstruction. Each lesson pairs a figure with a calculation you can reproduce and an exercise that tests one assumption.

5. [DH source variants and forward kinematics](05_SOURCE_MODELS.md)
6. [3D workspace sampling and X–Z projection](06_WORKSPACE.md)
7. [Joint position, velocity and acceleration](07_JOINT_TRAJECTORIES.md)
8. [Cartesian interpolation and path geometry](08_CARTESIAN_TRAJECTORIES.md)
9. [Numerical verification and traceability](09_VERIFICATION.md)
10. [Further research toward physical validation](10_FURTHER_RESEARCH.md)

[Research Gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html) · [Glossary](GLOSSARY.md)
