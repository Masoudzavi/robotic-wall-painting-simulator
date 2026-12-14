# Changelog

## 1.1.0

- Matched the 153 mm coursework model to the upstream KUKA tool0 pose and applied the converted axis limits. v1 used the 453 mm end frame as the flange and illustrative ±π joint bounds.
- Documented the v1 wall penetration (80/116 samples, worst 0.28 m), end-frame alignment (0 samples within 30°), and headline numbers that followed from the target definitions.
- Replaced the headline outputs with a sourced sampled roller feasibility study and sensitivity results. The study checks a shaft capsule, a connecting bracket box, and a separate roller cylinder. It reports clearance per body and identifies separate sampled stroke segments.
- Added coursework errata alongside the historical examples and the original Group 9 credit.
- Checked interval-average joint velocities directly from stored KUKA coordinates and exported those coordinates for every study case.

## Unreleased — Research Gallery v2

- Added source-informed 3D workspace, XZ slice, FK reference chain, target overlay, joint trajectory, Cartesian trajectory, 3D Cartesian route and source-model comparison.
- Added documented parameter variants (`d6` and alternate DH twist signs) and historical A/S/B/O/C/H waypoint values.
- Added reproducible CSV and JSON data, the responsive Research Gallery, and an interactive trajectory inspector.
- Added MSc lessons 5–10 and a glossary, source provenance and expanded numerical tests.
- Documented the sources and interpretation of the workspace and waypoint analyses. The reconstructed figures show numerical outputs under the stated assumptions.
