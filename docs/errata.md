# Errata for the 2024 coursework and the published v1 reconstruction

## Errors in v1 (December 2026)

![Archived position-only motion crossing the wall plane](media/position_ik_robot_animation.gif)

<!-- BEGIN V1 CAPTION -->
v1 result: in 80 of 116 samples the wrist crosses the wall plane (worst 0.28 m), and no sample holds the tool within 30° of the wall normal. Measured in docs/data/baseline_v1.json. Kept as the starting point for v2.
<!-- END V1 CAPTION -->

| Issue | Evidence and consequence | v1.1 correction |
| --- | --- | --- |
| The arm crosses the wall | The [archived baseline](data/baseline_v1.json) reports wall penetration in 80/116 samples, with a worst penetration of 0.28 m. That motion cannot demonstrate physical clearance. | Retain the v1 animation as evidence and check clearance separately in the revised task. |
| Position-only IK was presented as success | The sampled end frame had 0 samples within 30° of the wall normal. Reaching a point gives no assurance that a roller is aligned with the wall. | Use full-pose IK for the roller check and report orientation separately. |
| Illustrative joint limits | The original solver used ±π for each axis, despite the different travel of the six KUKA joints. | Use the [converted KUKA limits](provenance/dh_reconciliation.md) and retain the original bounds only for reproducing the archive. |
| The 453 mm end frame was treated as the flange | The upstream tool0 comparison fits 153 mm. The extended end frame differed from that reference. | Identify the two frames separately. Keep the possible 300 mm tool interpretation explicitly provisional. |
| Some headline counts followed from the inputs | The raster target count, idealized footprint and synthetic task-state completion describe the planned targets and program logic. They do not measure painting performance. | Report the verified model and the separate feasibility checks in place of headline target counts. |

## Findings in the 2024 coursework code

The Python reconstruction reproduces the joint-limit conversion, end-frame comparison and six waypoint discrepancies. The observations about script layout, interpolation axes and dynamics inputs come from reading the historical sources. The original MATLAB and Inventor studies have not been independently rerun.

| Finding | Evidence and consequence | v1.1 treatment |
| --- | --- | --- |
| The final offset changed | `Matlab Final+.docx` uses 153 mm, while the final January scripts use 453 mm. No script identifies a 300 mm tool. | The 153 mm model is checked against tool0. The 300 mm explanation remains an unconfirmed hypothesis. |
| Two DH conventions appear | The early symbolic section of `Matlab Final+.docx` uses modified DH and refers to the wrong twist variable in one sine calculation. The later numerical scripts use standard DH. | The reconciliation uses the numerical standard-DH chain. |
| One script changes twist signs | `matrix formation LR.mlx` uses a different twist sequence, which produces different frame poses. | Keep that variant separately identified and compare it with the KUKA chain. |
| Two sampled joint ranges use different sign conventions | The 2024 workspace sampled A2 from −175° to +60° and A3 from −30° to +260° in DH coordinates. The [verified conversion](provenance/dh_reconciliation.md) gives A2 from −60° to +175° and A3 from −80° to +210°. | Preserve the historical grid for teaching and use the corrected bounds in the solvers. |
| Two sources disagree on a Cartesian point | The later `.mlx` sources place O at ground height. The intermediate `code pdf.docx` duplicates B. | The audit uses the `Path Planning XYZ.mlx` point table, including ground-level O. |
| The recorded joint waypoints miss their labelled targets | Forward kinematics on the `Path Planning dg.mlx` waypoints using the 453 mm model gives position errors of 0.65–2.39 m relative to the separate Cartesian points. Run `python -m wall_painting.audit_2024` to reproduce the six errors. | Teach the two tables as separate reconstructions. The joint table provides no evidence of reaching the precision points. |
| The joint waypoint array appears transposed relative to the interpolation convention | The call in `Path Planning dg.mlx` passes the square waypoint matrix in waypoint-by-joint order. `cubicpolytraj` expects dimensions by waypoints. The Cartesian script uses the expected layout. | The Python examples explicitly track which axis holds joints and which holds waypoints. |
| Dynamics inputs mix units and conventions | In `code pdf.docx`, length inputs are in mm and gravity is in m/s². Body masses are assigned after the bodies are added, so the tree may have retained defaults. Point coordinates appear where the wrench expects moments. | These are source-reading findings. The study has not been rerun in MATLAB, and v1.1 makes no torque claims. |
| Some calculations use a second robot | Sections B.3–B.5 of `Matlab Final+.docx` use a smaller arm with different lengths and joint limits. | The reconciliation excludes those sections from claims about the KR 20 R3100. |

The examples and calculations in this repository are an AI-assisted reconstruction of the 2024 Group 9 coursework at the University of Rome Tor Vergata. The original source documents, code and images remain private because publication permission has not been granted for those shared materials.
