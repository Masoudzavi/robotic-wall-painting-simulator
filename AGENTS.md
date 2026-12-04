# Codex / coding-agent instructions

## Project objective

Develop a reproducible research portfolio case study of the **2024 MSc Group 9 wall-painting manipulator design**. The repository is an educational computational reconstruction, **not** a robot controller. Modern Python logic and visuals should remain transparently differentiated from 2024 design work.

## Non-negotiable scientific integrity

- Never claim a real robot painted a wall, that 2 N contact was achieved, or that a 9 kg payload was experimentally validated.
- Never represent source-derived DH values as verified equivalent to the manufacturer's KUKA KR 20 R3100 URDF.
- Never call the position-only IK sample sequence a collision-free, orientation-correct or physically time-parameterized painting trajectory.
- State clearly that the wall-footprint model does not simulate paint deposition, paint uniformity or physical pressure.
- **Synthetic recovery delays are design parameters**, not measured recovery latencies.
- All source measurements use SI units in the Python model. Keep conversion provenance documented.
- No third-party models, meshes, original presentation slides or classmate-controlled materials should be committed unless the owner confirms rights and required notices.
- Preserve original 2024 group attribution and distinguish user-specific new work from team accomplishments.

## Development workflow

1. Inspect `README.md`, `docs/methodology.md`, `docs/limitations.md`, and `docs/source_to_feature_matrix.md` before proposing changes.
2. Make one independently testable engineering change at a time.
3. Add unit tests and numerical validation for every mathematical feature.
4. Run `python -m pytest -q` and `python -m wall_painting.release --out docs`.
5. Update computed figures, sample CSVs and JSON from the generator, not by editing generated metrics manually.
6. Update the public website and README if the capability changes. Keep disclaimers near every figure.
7. Do not turn on physical robot or remote hardware interfaces without explicit user direction, hardware documentation and a separate safety assessment.
8. Respect licenses and track any new upstream dependency in `ATTRIBUTION.md` / `docs/reference_repos.md`.

## Proposed milestones after portfolio v1.0

- Validate tool coordinate frames and a properly licensed KUKA URDF model; keep independent tests against the legacy DH table.
- Introduce full-pose waypoint constraints, genuine joint-limit handling and explicit collision checks in a simulated environment.
- Add continuous path interpolation with velocity, acceleration and singularity constraints. Report infeasible waypoints rather than hiding them.
- Evaluate idealized clearance and surface interactions with a documented physical model; distinguish it from observed real-world measurements.
- Only then consider a ROS 2 / MoveIt 2 demonstration using **simulated** hardware. Real hardware remains out of scope.
