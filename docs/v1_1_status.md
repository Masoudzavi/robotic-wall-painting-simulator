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

| Gate | Result | Measured evidence |
| --- | --- | --- |
| Full-pose IK | PASS | All reported IK poses satisfy the 10⁻⁶ m and 10⁻⁶ rad numerical gates. Rejected clearance poses still satisfy these pose tolerances. |
| Clearance and continuity | PASS | All 544 default targets were classified. 512 failed the 20 mm clearance gate and 32 had no solution within the joint margin. There were no valid neighbouring samples to connect. |
| Out-of-reach case | PASS | All 544 targets at a wall distance of 4.0 m are infeasible. |
| Generated results and contribution | PASS | README and site results match the generated report. The contribution section contains only the owner placeholder. |
| Full tests | PASS | 58 tests passed locally on Windows Python 3.12. |
| CI | PASS | [Python 3.11 and 3.12 CI on the B2 implementation](https://github.com/Masoudzavi/robotic-wall-painting-simulator/actions/runs/48296294444). |

## Assumptions and sources

- The [cell configuration](../configs/cell.yaml) records each parameter and its source. The wall plane and extent come from the coursework precision points and study width. The 0.10 m lower edge and floor at the base plane are modelling choices.
- The 0.300 m tool offset is a hypothesis based on the difference between the two recorded DH offsets. The 0.20 m roller width, 0.025 m roller radius, and link and tool capsule radii are assumptions. The capsules are coarse geometry, and the anchored base is excluded from floor clearance.
- The sample spacing, tilt sweep, seed count, deduplication, 5° joint margin, 20 mm clearance, and 5° maximum step are study choices recorded in the configuration.
- The position limits are from the pinned KUKA model. The link meshes and physical controller are outside the study. The checker uses the roller contact frame to keep the axis horizontal and allows the flange-to-roller line to tilt about the axis.
- The numerical geometry supplies starting poses for SciPy least squares. The planar wrist-centre construction and the joint bounds classify targets and tilts for which no in-range pose is possible.

## Soft results

| Wall distance | Tool length | Feasible share | Clearance failures | Joint-limit failures |
| --- | --- | --- | --- | --- |
| 1.00 m | 0.30 m | 0/544 | 512 | 32 |
| 1.00 m | 0.20 m | 0/544 | 536 | 8 |
| 1.00 m | 0.40 m | 0/544 | 502 | 42 |
| 0.80 m | 0.30 m | 0/544 | 452 | 92 |
| 1.20 m | 0.30 m | 0/544 | 544 | 0 |

The assumed non-roller capsule extends to the roller axis. A 50 mm capsule radius at an axis 25 mm from the wall gives a signed gap of at most −25 mm. All five cases therefore rejected every sample, even though many achieved the target pose. There is no accepted joint trajectory or measured branch-change count. This result is specific to the study geometry and does not establish physical robot feasibility with a measured tool.

[Computed poses and case results](data/v1_1/roller_check.json) · [Sensitivity CSV](data/v1_1/sensitivity.csv)

## Owner actions before release

1. Write the My contribution section.
2. Confirm or correct the hypothesized 300 mm tool offset and the roller dimensions from the 2024 report.
3. Tell the three teammates and the lecturer that the errata discusses the group's 2024 code.
4. Review the stacked pull requests and tag v1.1.0 after approval.
