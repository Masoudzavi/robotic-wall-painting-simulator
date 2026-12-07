# Historical evidence, authorship and source policy

## Research origin

2024 MSc Mechatronics Group 9 **Roll Painting Robot** coursework, University of Rome Tor Vergata. The presentation identifies Masoud Esmaeili Zavieh Kord, Mohammad Zarvani, Mohammad Hossein Dadfar and Behnam Salehi; lecturer Dr Matteo Russo. Individual responsibility for each source module is not independently established.

## Source inventory and new modules

This inventory records the files identified in the supplied source audit. The original coursework files are kept outside the public repository. The tests check the transcribed parameters and the Python implementation, and an independent MATLAB rerun remains future work.

| Historical source | Information preserved in new educational reconstruction | New code/figures |
|---|---|---|
| `Fwd ^ Work space.mlx` | Six-row DH model and reference robot body | `model_variants.py`, `workspace_analysis.py`; Fig. 01 |
| `Fwd @ Work space rev 7.mlx` | q1/q2/q3 sampling rules, reference positions, arm skeleton | `workspace_analysis.py`; Figs. 02,04 |
| `workspace XZ.mlx` | q1=0, 4° q2/q3 sweep | `workspace_analysis.py`; Fig. 03 |
| `matrix formation LR.mlx` | Alternate alpha signs | `model_variants.py`; Fig. 08 |
| `Path Planning dg.mlx` | Six sets of historical joint waypoint values | `trajectory_analysis.py`; Fig. 05 |
| `Path Planning XYZ.mlx` | A,S,B,O,C,H XYZ points | `trajectory_analysis.py`; Figs. 06,07 |
| `Group 9 - Wall painting Robot with Roller.mlx` | RigidBodyTree/inertia planning context | Kept for independent future dynamics audit, not asserted as ported |
| `Matlab Final+.docx` | Historical report and alternative d6=153 mm | `model_variants.py` explanation; Fig. 08 |
| Inventor screenshots/slides | Historical CAD snapshots and dynamics study | **Not redistributed** in this v2 package; rights and frame audits needed |

## What is and is not included

This package contains **new Python code, tests, generated charts, educational writing and Pages source**. It does **not** contain the source `.mlx` files, original teammate slides, personal data or manufacturer CAD geometry. Keep originals in the private research archive until every asset's ownership and release rights are reviewed.

The plotted values come from the 2026 AI-assisted Python reconstruction. The piecewise cubics use the interpreted waypoint tables and zero velocity at each knot. Exact agreement with the historical MATLAB output remains unverified.

The 2024 team project and the 2026 AI-assisted code have separate attribution. This repository is a software-only education/research demonstration, **not an autonomous or physically validated robot cell**.
