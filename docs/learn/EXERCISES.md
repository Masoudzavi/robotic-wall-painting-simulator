# Exercises and honest research extensions

Use this project to demonstrate engineering reasoning. Open a GitHub Issue for questions or a PR for reproducible improvements (see [CONTRIBUTING](../../CONTRIBUTING.md)). Do **not** make unsupported claims about physical performance.

## Beginner — 1 to 3 hours each

- **Units audit:** list units for every field in `LEGACY_DH_SI`, `Wall`, and `TaskSettings`; create a test showing millimetre-to-metre conversion.
- **Raster variant:** implement partial-width boundary stripes; report coverage using a rectangular grid and document assumptions.
- **Testing:** add an FK numerical-derivative test with multiple joint configurations and explain tolerance selection.

## Intermediate — short research projects

- **IK benchmarking:** compare bounded least squares with a damped least-squares method on the same target set; report success criteria, seeds, numeric residuals, and failure cases.
- **Path feasibility:** interpolate between successive joint samples; calculate joint-speed and acceleration requirements and report discontinuities. Do not equate smooth sampling with collision clearance.
- **Workspace map:** sample joint space and plot reachable Cartesian points using the source DH model, identifying frame alignment issues.

## Advanced — genuinely new engineering work

- **Model comparison:** incorporate an appropriately licensed KUKA robot description and compare joint/link frames with this educational DH chain. Document any frame transforms and mismatches.
- **Tool TCP and constraints:** define an oriented roller tool frame, surface standoff and contact-normal requirements; solve all Cartesian poses and explicitly report failures.
- **Simulation environment:** add robot self/environment collision checking and a validated virtual wall; present clearance metrics before attempting 3D rendering claims.
- **Inverse dynamics:** reconstruct valid mass/inertia parameters with independently checked SI units, frames and external loads. Compare against trusted analytical cases.

## Good contribution format

Include: *problem statement → model assumptions → proposed algorithm → automated tests → generated evidence → limitations*. Do not upload unpublished group slides or third-party CAD/model assets without permission.

## Interview practice

Explain the strongest and weakest evidence in this repository. A strong answer distinguishes: **kinematic plausibility, Cartesian coverage geometry, full-pose feasibility, continuous motion, physical contact and safety validation**.
