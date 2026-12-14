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
| Clearance and counts | PASS | 468/544 feasible. 32 joint-limit, 44 clearance, 0 continuity and 0 no-IK failures. Minimum accepted clearance 0.020 m. Largest accepted joint step 6.79°. 8 uninterrupted sampled segments. |
| Sampled joint velocities | PASS | Highest accepted fraction across all cases 37.71%. Gate 80% per joint. Step size is diagnostic only. |
| Stored joint coordinates | PASS | 12,124 intervals checked across 25 cases. The replay of the reviewed wrapped selector had 38 wraparound intervals. The release check uses stored coordinates directly. |
| Per-body reporting | PASS | Clearance failures in every case are accounted for by the closest body on the best rejected pose. |
<!-- END B2 GATES -->

| Verification | Result | Evidence |
| --- | --- | --- |
| Geometric consistency | PASS | At nominal contact with the arm omitted, the shaft has positive wall clearance. The roller has a floor gap and no wall-clearance constraint. |
| Out-of-reach case | PASS | All 544 targets at a wall distance of 4.0 m are infeasible. |
| Generated results | PASS | README, site, and status results match the generated report. The README keeps its separate owner contribution section. |
| Full tests | PASS | See the PR checks for the exact revision. The archived audit reproduces 80/116 wall crossings and 0 samples within 30 degrees. |

[PR #4 checks for Python 3.11 and 3.12](https://github.com/Masoudzavi/robotic-wall-painting-simulator/pull/4/checks) show the status of the latest revision. The sweep runs locally. CI tests the published data and regenerates the archived coursework and gallery examples.

## Assumptions and sources

- The [cell configuration](../configs/cell.yaml) records each parameter and its source. The wall plane and extent come from the coursework precision points and study width. The 0.10 m lower edge and floor at the base plane are modelling choices.
- The 0.300 m tool offset is a hypothesis based on the difference between the two recorded DH offsets. The 0.20 m roller width, 0.025 m roller radius, and link and shaft capsule radii are assumptions. The shaft ends short of the roller axis. A box with an assumed square cross-section bridges that span. Its side is set equal to the modelled roller radius. No bracket dimensions are available from the coursework. The roller cylinder is included in floor clearance. The anchored base is excluded.
- The sample spacing, tilt sweep, seed count, deduplication, 5° joint margin, 20 mm clearance, and historical 5° step diagnostic are study choices recorded in the configuration.
- The roller speed and velocity margin are assumptions in the cell configuration. The step reference no longer rejects transitions. The checker uses the differences between the stored, mechanically bounded KUKA angles for adjacent accepted samples. The numerical report keeps those coordinates for all cases under `joint_coordinate_audit`. A null entry marks a missing pose. Audit interval indices identify the first sample in each pair and start at one. The historical comparison reproduces the wrapped selector on the same candidates.
- The position and velocity limits come from the [pinned KUKA model](../third_party/kuka/kr20_r3100_macro.xacro). The link meshes and physical controller are outside the study. The checker uses the roller contact frame to keep the axis horizontal and allows the flange-to-roller line to tilt about the axis.
- The numerical geometry supplies starting poses for SciPy least squares. The planar wrist-centre construction and the joint bounds classify targets and tilts for which no in-range pose is possible.

## Soft results

<!-- BEGIN B2 CASES -->
| Speed | Wall distance | Tool length | Shaft setback | Feasible share | Segments | Longest sampled stroke length (summed) | Joint limits | Continuity | No IK | Clearance by body |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0.25 m/s | 1.00 m | 0.30 m | 0.10 m | 468/544 | 8 | 8.08 m | 32 | 0 | 0 | tool_bracket (44) |
| 0.25 m/s | 1.00 m | 0.20 m | 0.10 m | 512/544 | 8 | 8.52 m | 8 | 2 | 0 | tool_bracket (22) |
| 0.25 m/s | 1.00 m | 0.40 m | 0.10 m | 406/544 | 10 | 7.40 m | 42 | 0 | 0 | A2_to_A3 (38), A4_to_A5 (10), tool_bracket (48) |
| 0.25 m/s | 0.80 m | 0.30 m | 0.10 m | 310/544 | 6 | 6.08 m | 92 | 0 | 0 | A2_to_A3 (104), A4_to_A5 (5), A5_to_A6 (2), tool_bracket (31) |
| 0.25 m/s | 0.85 m | 0.30 m | 0.10 m | 348/544 | 9 | 6.56 m | 76 | 0 | 0 | A2_to_A3 (76), tool_bracket (44) |
| 0.25 m/s | 0.90 m | 0.30 m | 0.10 m | 389/544 | 7 | 7.20 m | 70 | 0 | 0 | A2_to_A3 (47), tool_bracket (38) |
| 0.25 m/s | 0.95 m | 0.30 m | 0.10 m | 433/544 | 8 | 7.64 m | 46 | 0 | 0 | A2_to_A3 (13), tool_bracket (52) |
| 0.25 m/s | 1.05 m | 0.30 m | 0.10 m | 492/544 | 8 | 8.36 m | 12 | 0 | 0 | tool_bracket (40) |
| 0.25 m/s | 1.10 m | 0.30 m | 0.10 m | 522/544 | 8 | 8.64 m | 0 | 2 | 0 | tool_bracket (20) |
| 0.25 m/s | 1.15 m | 0.30 m | 0.10 m | 542/544 | 6 | 9.80 m | 0 | 2 | 0 | None |
| 0.25 m/s | 1.20 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.25 m/s | 1.25 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.25 m/s | 1.30 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.25 m/s | 1.35 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.25 m/s | 1.40 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.25 m/s | 1.45 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.25 m/s | 1.50 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.25 m/s | 1.55 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.25 m/s | 1.60 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.25 m/s | 1.00 m | 0.30 m | 0.05 m | 468/544 | 8 | 8.08 m | 32 | 0 | 0 | tool_bracket (20), tool_shaft (24) |
| 0.25 m/s | 1.00 m | 0.30 m | 0.15 m | 468/544 | 8 | 8.08 m | 32 | 0 | 0 | tool_bracket (44) |
| 0.15 m/s | 1.00 m | 0.30 m | 0.10 m | 468/544 | 8 | 8.08 m | 32 | 0 | 0 | tool_bracket (44) |
| 0.40 m/s | 1.00 m | 0.30 m | 0.10 m | 468/544 | 8 | 8.08 m | 32 | 0 | 0 | tool_bracket (44) |
| 0.15 m/s | 1.40 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |
| 0.40 m/s | 1.40 m | 0.30 m | 0.10 m | 544/544 | 4 | 10.80 m | 0 | 0 | 0 | None |

### Joint peaks at 0.25 m/s

For each 20 mm interval, the checker subtracts the stored KUKA joint angles directly and divides the absolute differences by the travel time. Each average rate must stay within 80% of that joint’s KUKA limit. Peak fractions use the full limits and include only accepted intervals. These are interval-average rates. Instantaneous speed, acceleration and motion between samples remain unvalidated.

Each joint column gives its peak fraction and the corresponding start and end heights in metres.

| Distance (m) | Stroke X (m) | Min \|A5\| and Z | A1 | A2 | A3 | A4 | A5 | A6 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1.00 | -0.30 | 29.50° at 0.74 m | 3.7% at 0.24→0.26 | 22.5% at 0.40→0.42 | 10.7% at 2.78→2.80 | 5.4% at 0.74→0.76 | 22.3% at 0.12→0.14 | 3.6% at 0.74→0.76 |
| 1.00 | -0.10 | 23.43° at 0.82 m | 1.5% at 0.26→0.24 | 22.8% at 0.34→0.32 | 10.7% at 2.80→2.78 | 1.9% at 0.84→0.82 | 23.6% at 0.14→0.12 | 1.2% at 0.84→0.82 |
| 1.00 | +0.10 | 23.43° at 0.82 m | 1.5% at 0.24→0.26 | 22.8% at 0.32→0.34 | 10.7% at 2.78→2.80 | 1.9% at 0.82→0.84 | 23.6% at 0.12→0.14 | 1.2% at 0.82→0.84 |
| 1.00 | +0.30 | 29.50° at 0.74 m | 3.7% at 0.26→0.24 | 22.5% at 0.42→0.40 | 10.7% at 2.80→2.78 | 5.4% at 0.76→0.74 | 22.3% at 0.14→0.12 | 3.6% at 0.76→0.74 |
| 1.40 | -0.30 | 17.92° at 1.42 m | 0.0% at 0.10→0.12 | 12.4% at 0.26→0.28 | 10.1% at 2.78→2.80 | 8.1% at 1.32→1.34 | 4.7% at 0.42→0.44 | 4.9% at 1.32→1.34 |
| 1.40 | -0.10 | 6.16° at 1.76 m | 0.1% at 0.16→0.14 | 13.2% at 0.36→0.34 | 9.5% at 2.80→2.78 | 20.5% at 1.76→1.74 | 21.6% at 0.12→0.10 | 11.8% at 1.76→1.74 |
| 1.40 | +0.10 | 6.16° at 1.76 m | 0.1% at 0.10→0.12 | 13.2% at 0.34→0.36 | 9.5% at 2.78→2.80 | 20.5% at 1.74→1.76 | 21.6% at 0.10→0.12 | 11.8% at 1.74→1.76 |
| 1.40 | +0.30 | 17.92° at 1.42 m | 0.0% at 2.80→2.78 | 12.4% at 0.28→0.26 | 10.1% at 2.80→2.78 | 8.1% at 1.34→1.32 | 4.7% at 0.44→0.42 | 4.9% at 1.34→1.32 |
<!-- END B2 CASES -->

The first B2 run reported 0% feasibility because the shaft capsule reached the roller axis. The axis was 25 mm from the wall at contact and the capsule radius was 50 mm, so the model forced a −25 mm gap and produced 512 clearance rejections. The shaft now ends at a sourced, assumed bracket setback, and the separate roller cylinder contributes to floor clearance while allowing wall contact. The nominal-contact regression checks the shaft with the arm omitted and fails if the old capsule is restored. The report names each body's wall and floor gap and the closest body and plane, so a future clearance artifact can be traced to its geometry.

[Computed poses and case results](data/v1_1/roller_check.json) · [Sensitivity CSV](data/v1_1/sensitivity.csv) · [Base-distance sweep plot](media/v1_1/base_distance_sweep.png)

[Per-stroke velocity diagnostics](data/v1_1/stroke_velocities.csv) list the minimum absolute A5 angle and its height, then each joint's highest required rate divided by its full model limit. The two endpoints identify the interval in travel order. Indices start at one. Only adjacent accepted samples count, and the first occurrence breaks ties. A blank peak means there is no connected pair.

Each sensitivity row sums the endpoint-to-endpoint lengths of the longest sampled sequence on each stroke. The CSV includes every tested distance and the endpoints in Z of each longest run. Their lengths come from the sampled endpoints. The geometry assumptions and sampled limits also apply to the sweep.

## Uninterrupted stroke segments and break locations

<!-- BEGIN B2 CONTINUITY -->
Reviewed 33d3ae8 — 18 uninterrupted sampled segments spanning 9.68 m in total and 10 continuity breaks. Current study — 8 uninterrupted sampled segments spanning 9.20 m in total and 0 continuity breaks.

| Study | Stroke | X (m) | Segment lengths (m) | Breaks (sample and Z in m) |
| --- | --- | --- | --- | --- |
| Reviewed 33d3ae8 | 1 | -0.30 | 0.12, 0.16, 0.08, 2.18 | 8 at z=0.24, 18 at z=0.44 |
| Reviewed 33d3ae8 | 2 | -0.10 | 2.08, 0.08, 0.06, 0.04, 0.04 | 124 at z=0.34, 129 at z=0.24, 133 at z=0.16 |
| Reviewed 33d3ae8 | 3 | 0.10 | 0.06, 0.04, 0.06, 0.06, 2.08 | 5 at z=0.18, 9 at z=0.26, 14 at z=0.36 |
| Reviewed 33d3ae8 | 4 | 0.30 | 2.18, 0.20, 0.12, 0.04 | 125 at z=0.32, 133 at z=0.16 |
| Current study | 1 | -0.30 | 0.32, 2.06 | None |
| Current study | 2 | -0.10 | 1.98, 0.24 | None |
| Current study | 3 | 0.10 | 0.24, 1.98 | None |
| Current study | 4 | 0.30 | 2.06, 0.32 | None |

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
