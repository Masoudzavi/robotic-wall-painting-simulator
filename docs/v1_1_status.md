# Option B v1.1 release status

## B1 model and errata

| Gate | Result | Measured evidence |
| --- | --- | --- |
| Full KUKA tool0 pose mapping | PASS | 200 seeded configurations below 10⁻⁹ m and 10⁻⁹ rad. The 453 mm chain differs by 0.300 m under the verified mapping. |
| Converted limits | PASS | DH A2 is −60° to +175°. DH A3 is −80° to +210°. |
| Errata and original coursework | PASS | The six 2024 waypoint errors span 0.6489–2.3921 m. No original coursework files were committed. |
| v1 reproducibility | PASS | 80/116 wall crossings, worst 0.276300129 m, and 0 samples within 30°. The baseline JSON and archived joint CSV reproduce unchanged. |
| Full tests and CI | PASS | 51 tests locally. [B1 PR CI](https://github.com/Masoudzavi/robotic-wall-painting-simulator/actions/runs/48293413395) passed. |

B1 review is [PR #3](https://github.com/Masoudzavi/robotic-wall-painting-simulator/pull/3).

## B2 roller check and release

<!-- BEGIN B2 GATES -->
| Numerical gate | Result | Measured evidence |
| --- | --- | --- |
| Full-pose IK | PASS | Worst position error 2.11e-15 m and orientation error 1.68e-15 rad. |
| Clearance and continuity | PASS | 502/544 feasible. 32 joint-limit, 0 clearance, 10 continuity and 0 no-IK failures. Minimum accepted clearance 0.020 m. Largest accepted joint step 3.01°. |
| Per-body reporting | PASS | Clearance failures in every case are accounted for by the closest body on the best rejected pose. |
<!-- END B2 GATES -->

| Verification | Result | Evidence |
| --- | --- | --- |
| Geometric consistency | PASS | At nominal contact with the arm omitted, the shaft has positive wall clearance. The roller has a floor gap and no wall-clearance constraint. |
| Out-of-reach case | PASS | All 544 targets at a wall distance of 4.0 m are infeasible. |
| Generated results and contribution | PASS | README, site, and status results match the generated report. The contribution section contains only the owner placeholder. |
| Full tests | PASS | 59 tests passed locally on Windows Python 3.12. The v1 audit reproduced 80/116 wall crossings and 0 samples within 30 degrees. |
| CI | PASS | [Python 3.11 and 3.12 on the corrected B2 implementation](https://github.com/Masoudzavi/robotic-wall-painting-simulator/actions/runs/48308242072). |

## Assumptions and sources

- The [cell configuration](../configs/cell.yaml) records each parameter and its source. The wall plane and extent come from the coursework precision points and study width. The 0.10 m lower edge and floor at the base plane are modelling choices.
- The 0.300 m tool offset is a hypothesis based on the difference between the two recorded DH offsets. The 0.20 m roller width, 0.025 m roller radius, and link and shaft capsule radii are assumptions. The shaft ends 0.10 m short of the roller axis to leave room for the assumed bracket region. The roller cylinder is included in floor clearance. The anchored base is excluded.
- The sample spacing, tilt sweep, seed count, deduplication, 5° joint margin, 20 mm clearance, and 5° maximum step are study choices recorded in the configuration.
- The position limits are from the pinned KUKA model. The link meshes and physical controller are outside the study. The checker uses the roller contact frame to keep the axis horizontal and allows the flange-to-roller line to tilt about the axis.
- The numerical geometry supplies starting poses for SciPy least squares. The planar wrist-centre construction and the joint bounds classify targets and tilts for which no in-range pose is possible.

## Soft results

<!-- BEGIN B2 CASES -->
| Wall distance | Tool length | Shaft setback | Feasible share | Joint limits | Continuity | No IK | Clearance by body |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1.00 m | 0.30 m | 0.10 m | 502/544 | 32 | 10 | 0 | None |
| 1.00 m | 0.20 m | 0.10 m | 534/544 | 8 | 2 | 0 | None |
| 1.00 m | 0.40 m | 0.10 m | 444/544 | 42 | 10 | 0 | A2_to_A3 (38), A4_to_A5 (10) |
| 0.80 m | 0.30 m | 0.10 m | 341/544 | 92 | 0 | 0 | A2_to_A3 (104), A4_to_A5 (5), A5_to_A6 (2) |
| 1.20 m | 0.30 m | 0.10 m | 544/544 | 0 | 0 | 0 | None |
| 1.00 m | 0.30 m | 0.05 m | 478/544 | 32 | 10 | 0 | tool_shaft (24) |
| 1.00 m | 0.30 m | 0.15 m | 502/544 | 32 | 10 | 0 | None |
<!-- END B2 CASES -->

The first B2 run reported 0% feasibility because the shaft capsule reached the roller axis. The axis was 25 mm from the wall at contact and the capsule radius was 50 mm, so the model forced a −25 mm gap and produced 512 clearance rejections. The shaft now ends at a sourced, assumed bracket setback, and the separate roller cylinder contributes to floor clearance while allowing wall contact. The nominal-contact regression checks the shaft with the arm omitted and fails if the old capsule is restored. The report names each body's wall and floor gap and the closest body and plane, so a future clearance artifact can be traced to its geometry.

[Computed poses and case results](data/v1_1/roller_check.json) · [Sensitivity CSV](data/v1_1/sensitivity.csv)

## Owner actions before release

1. Write the My contribution section.
2. Confirm or correct the hypothesized 300 mm tool offset and the roller dimensions from the 2024 report.
3. Tell the three teammates and the lecturer that the errata discusses the group's 2024 code.
4. Review the stacked pull requests and tag v1.1.0 after approval.
