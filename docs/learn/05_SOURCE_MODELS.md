# Lesson 5 — Reconstructing the historical DH models

**Level:** MSc robotics / advanced undergraduate · **Time:** 35–50 min · **Prerequisites:** homogeneous transforms and rotation matrices.

## What you will learn

- Identify which source record supplied each parameter.
- Recognize why a Denavit–Hartenberg (DH) parameter table is not automatically a manufacturer-calibrated robot model.
- Compare model variants without silently erasing original evidence.
- Verify numerical FK even when the CAD model is unavailable.

## Why this matters

The 2024 coursework records several DH parameter sets. A 300 mm change in the final offset or a change in twist signs can alter the computed tool position. Comparing the variants at the same joint angles shows how much the result depends on the source table.

### Original source records and the reconstruction

| Source | Parameter feature | Interpretation |
|---|---|---|
| `Fwd @ Work space rev 7.mlx` | `d6 = 453 mm`; twists `+90,0,+90,-90,+90,0` degrees | Published v1 end frame. The tool interpretation remains unconfirmed. |
| `Matlab Final+.docx` | Principal table gives `d6 = 153 mm` | Matches the KUKA tool0 pose under the verified joint mapping |
| `matrix formation LR.mlx` | Twists `-90,0,+90,+90,-90,0` degrees | Alternative source variant |
| `Path Planning XYZ.mlx` | O is at `z=0`; B at `z=2800 mm` | Adopted waypoint reference |
| `Fwd @ Work space rev 7.mlx` | B and O both at `z=2800 mm` | Historical discrepancy retained |

The [DH reconciliation](../provenance/dh_reconciliation.md) tests the two offsets against the pinned KUKA model. The numerical fit does not establish a physical roller offset.

### The math

Under the **standard** DH convention used here, each transform is:

$$
T_{i-1}^{i}=R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i).
$$

The full transform is $T_0^6=\prod_{i=1}^{6}T_{i-1}^{i}$. The last column gives the model end-frame position; the upper-left 3×3 is the end-frame orientation.

The original lengths are in millimetres. New Python computations use **metres internally**, so all `a` and `d` values are divided by 1000. The Python functions take joint angles in radians, not degrees. The figures annotate angles and positions in readable units.

## Reproduce the comparison

```python
import numpy as np
from wall_painting.model_variants import VARIANTS
from wall_painting.kinematics import forward_kinematics

q = np.deg2rad([25, -15, 75, 10, 20, -30])
for name, v in VARIANTS.items():
    p = forward_kinematics(q, v.dh_si())[:3, 3]
    print(name, np.round(p, 4), 'metres')
```

Compare your results with the [model-variant figure](../media/research/08_model_variants.png). Each chain uses the same joint vector and a different source table.

## Practical checks

1. `R.T @ R` should be close to identity and `det(R)` close to +1.
2. A zero angle should not be confused with a home/ready robot posture.
3. Track `base`, flange and roller TCP frames separately; the original MATLAB end frame is not a verified painting roller TCP.
4. Check whether joint offsets and signs match actual Inventor revolute axes before comparing to CAD.

## Try it yourself

- Change only `d6` and predict which parts of the FK chain move. Explain why all upstream joints do not change positions.
- In a notebook, sweep q2 through ±10° while holding the others fixed. Plot end-frame X/Y/Z.
- Identify what additional data are required to compare a manufacturer URDF or Autodesk CAD output numerically.

**Answer check:** changing `d6` shifts the final transform along its local Z axis; it should not change earlier link frames. A successful numerical comparison against CAD requires matching reference frames, joint signs, tool offsets and units.

[Previous: fault recovery](04_FAULT_RECOVERY.md) · [Next: workspace](06_WORKSPACE.md) · [Gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html)
