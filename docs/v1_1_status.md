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
| Full-pose IK | PASS | Worst position error 1.80e-15 m and orientation error 1.78e-15 rad. |
| Joint margin | PASS | Smallest accepted margin 5.017°. Gate 5°. |
| Clearance and continuity | PASS | 462/544 feasible. 32 joint-limit, 44 clearance, 6 continuity and 0 no-IK failures. Minimum accepted clearance 0.020 m. Largest accepted joint step 3.01°. 14 uninterrupted sampled segments. |
| Per-body reporting | PASS | Clearance failures in every case are accounted for by the closest body on the best rejected pose. |
<!-- END B2 GATES -->

| Verification | Result | Evidence |
| --- | --- | --- |
| Geometric consistency | PASS | At nominal contact with the arm omitted, the shaft has positive wall clearance. The roller has a floor gap and no wall-clearance constraint. |
| Out-of-reach case | PASS | All 544 targets at a wall distance of 4.0 m are infeasible. |
| Generated results and contribution | PASS | README, site, and status results match the generated report. The contribution section contains only the owner placeholder. |
| Full tests | PASS | 63 passed locally on Windows Python 3.12. All seven earlier cases reproduced exactly. The archived audit reproduced 80/116 wall crossings and 0 samples within 30 degrees. |
| CI | PASS | [Python 3.11 and 3.12 on the base-distance sweep changes](https://github.com/Masoudzavi/robotic-wall-painting-simulator/actions/runs/48401957845). |

## Assumptions and sources

- The [cell configuration](../configs/cell.yaml) records each parameter and its source. The wall plane and extent come from the coursework precision points and study width. The 0.10 m lower edge and floor at the base plane are modelling choices.
- The 0.300 m tool offset is a hypothesis based on the difference between the two recorded DH offsets. The 0.20 m roller width, 0.025 m roller radius, and link and shaft capsule radii are assumptions. The shaft ends short of the roller axis. A box with an assumed square cross-section bridges that span. Its side is set equal to the modelled roller radius. No bracket dimensions are available from the coursework. The roller cylinder is included in floor clearance. The anchored base is excluded.
- The sample spacing, tilt sweep, seed count, deduplication, 5° joint margin, 20 mm clearance, and 5° maximum step are study choices recorded in the configuration.
- The position limits are from the pinned KUKA model. The link meshes and physical controller are outside the study. The checker uses the roller contact frame to keep the axis horizontal and allows the flange-to-roller line to tilt about the axis.
- The numerical geometry supplies starting poses for SciPy least squares. The planar wrist-centre construction and the joint bounds classify targets and tilts for which no in-range pose is possible.

## Soft results

<!-- BEGIN B2 CASES -->
| Wall distance | Tool length | Shaft setback | Feasible share | Segments | Continuous paintable length | Joint limits | Continuity | No IK | Clearance by body |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1.00 m | 0.30 m | 0.10 m | 462/544 | 14 | 8.08 m | 32 | 6 | 0 | tool_bracket (44) |
| 1.00 m | 0.20 m | 0.10 m | 508/544 | 12 | 8.52 m | 8 | 6 | 0 | tool_bracket (22) |
| 1.00 m | 0.40 m | 0.10 m | 398/544 | 18 | 7.40 m | 42 | 8 | 0 | A2_to_A3 (38), A4_to_A5 (10), tool_bracket (48) |
| 0.80 m | 0.30 m | 0.10 m | 310/544 | 6 | 6.08 m | 92 | 0 | 0 | A2_to_A3 (104), A4_to_A5 (5), A5_to_A6 (2), tool_bracket (31) |
| 0.85 m | 0.30 m | 0.10 m | 343/544 | 14 | 6.56 m | 76 | 5 | 0 | A2_to_A3 (76), tool_bracket (44) |
| 0.90 m | 0.30 m | 0.10 m | 385/544 | 11 | 7.20 m | 70 | 4 | 0 | A2_to_A3 (47), tool_bracket (38) |
| 0.95 m | 0.30 m | 0.10 m | 421/544 | 19 | 7.64 m | 46 | 12 | 0 | A2_to_A3 (13), tool_bracket (52) |
| 1.05 m | 0.30 m | 0.10 m | 486/544 | 14 | 8.36 m | 12 | 6 | 0 | tool_bracket (40) |
| 1.10 m | 0.30 m | 0.10 m | 516/544 | 14 | 8.56 m | 0 | 8 | 0 | tool_bracket (20) |
| 1.15 m | 0.30 m | 0.10 m | 536/544 | 12 | 9.36 m | 0 | 8 | 0 | None |
| 1.20 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 1.25 m | 0.30 m | 0.10 m | 542/544 | 6 | 9.70 m | 0 | 2 | 0 | None |
| 1.30 m | 0.30 m | 0.10 m | 542/544 | 6 | 9.40 m | 0 | 2 | 0 | None |
| 1.35 m | 0.30 m | 0.10 m | 542/544 | 6 | 8.54 m | 0 | 2 | 0 | None |
| 1.40 m | 0.30 m | 0.10 m | 542/544 | 6 | 8.52 m | 0 | 2 | 0 | None |
| 1.45 m | 0.30 m | 0.10 m | 542/544 | 6 | 8.56 m | 0 | 2 | 0 | None |
| 1.50 m | 0.30 m | 0.10 m | 542/544 | 6 | 8.48 m | 0 | 2 | 0 | None |
| 1.55 m | 0.30 m | 0.10 m | 542/544 | 6 | 8.44 m | 0 | 2 | 0 | None |
| 1.60 m | 0.30 m | 0.10 m | 542/544 | 6 | 8.52 m | 0 | 2 | 0 | None |
| 1.00 m | 0.30 m | 0.05 m | 462/544 | 14 | 8.08 m | 32 | 6 | 0 | tool_bracket (20), tool_shaft (24) |
| 1.00 m | 0.30 m | 0.15 m | 462/544 | 14 | 8.08 m | 32 | 6 | 0 | tool_bracket (44) |
<!-- END B2 CASES -->

The first B2 run reported 0% feasibility because the shaft capsule reached the roller axis. The axis was 25 mm from the wall at contact and the capsule radius was 50 mm, so the model forced a −25 mm gap and produced 512 clearance rejections. The shaft now ends at a sourced, assumed bracket setback, and the separate roller cylinder contributes to floor clearance while allowing wall contact. The nominal-contact regression checks the shaft with the arm omitted and fails if the old capsule is restored. The report names each body's wall and floor gap and the closest body and plane, so a future clearance artifact can be traced to its geometry.

[Computed poses and case results](data/v1_1/roller_check.json) · [Sensitivity CSV](data/v1_1/sensitivity.csv) · [Base-distance sweep plot](media/v1_1/base_distance_sweep.png)

Each sensitivity row reports continuous paintable length as the sum of the longest accepted run on each stroke. The CSV includes every tested distance and the endpoints in Z of each longest run. Their lengths come from the sampled endpoints. The geometry assumptions and sampled limits also apply to the sweep.

## Uninterrupted stroke segments and break locations

<!-- BEGIN B2 CONTINUITY -->
Reviewed 33d3ae8 has 18 uninterrupted sampled segments spanning 9.68 m in total and 10 continuity breaks. Bracket included has 14 uninterrupted sampled segments spanning 8.96 m in total and 6 continuity breaks.

| Study | Stroke | X (m) | Segment lengths (m) | Breaks (sample and Z in m) |
| --- | --- | --- | --- | --- |
| Reviewed 33d3ae8 | 1 | -0.30 | 0.12, 0.16, 0.08, 2.18 | 8 at z=0.24, 18 at z=0.44 |
| Reviewed 33d3ae8 | 2 | -0.10 | 2.08, 0.08, 0.06, 0.04, 0.04 | 124 at z=0.34, 129 at z=0.24, 133 at z=0.16 |
| Reviewed 33d3ae8 | 3 | 0.10 | 0.06, 0.04, 0.06, 0.06, 2.08 | 5 at z=0.18, 9 at z=0.26, 14 at z=0.36 |
| Reviewed 33d3ae8 | 4 | 0.30 | 2.18, 0.20, 0.12, 0.04 | 125 at z=0.32, 133 at z=0.16 |
| Bracket included | 1 | -0.30 | 0.12, 0.16, 2.06 | 8 at z=0.24 |
| Bracket included | 2 | -0.10 | 1.98, 0.08, 0.04, 0.04 | 129 at z=0.24, 133 at z=0.16 |
| Bracket included | 3 | 0.10 | 0.06, 0.04, 0.06, 1.98 | 5 at z=0.18, 9 at z=0.26 |
| Bracket included | 4 | 0.30 | 2.06, 0.16, 0.12 | 129 at z=0.24 |

All break locations are at the default wall plane. Sample numbers follow each stroke's travel direction and start at one. Segment length is the distance between its first and last accepted samples. No motion is inferred across gaps.
<!-- END B2 CONTINUITY -->

Clearance is checked at sampled poses against wall and floor planes using simplified arm and shaft capsules, a bracket box, and a roller cylinder. Swept motion, self-collision, complete KUKA link meshes, dynamics, and physical roller contact force are outside the study.
The accepted-target percentage counts selected points within these segments. It does not measure paint coverage or a complete continuous operation.

[Segment lengths and endpoints](data/v1_1/stroke_segments.csv) · [Exact break coordinates](data/v1_1/continuity_breaks.csv) · [Reviewed-run provenance](data/v1_1/reviewed_continuity.json)

## Owner actions before release

1. Write the My contribution section.
2. Confirm the hypothesized 300 mm tool offset and measure the actual bracket and roller geometry.
3. Tell the three teammates and the lecturer that the errata discusses the group's 2024 code.
4. Review the stacked pull requests and tag v1.1.0 after approval.
