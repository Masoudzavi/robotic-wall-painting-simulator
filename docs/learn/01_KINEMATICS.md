# Lesson 1 — 6R forward kinematics and Jacobians

**Goal:** compute the position and orientation of the final model frame from joint angles.

## A. Represent one revolute joint

For standard Denavit–Hartenberg parameters `(a, alpha, d, theta)`, the homogeneous transform is

\[
T_{i-1}^{i} = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i).
\]

The top-left 3×3 block encodes rotation, the first three entries of the last column encode translation, and the final row is `[0,0,0,1]`.

For six links:

\[
T_{0}^{6}(q)=T_{0}^{1}(q_1)T_{1}^{2}(q_2)\cdots T_{5}^{6}(q_6).
\]

See [`dh_transform`, `forward_kinematics`, and `chain_transforms`](../../src/wall_painting/kinematics.py) and [the documented DH parameters](../methodology.md#1-source-based-model). All lengths in Python are in **metres**, all joint angles are in **radians**. The original course table was converted from millimetres.

## B. Run and inspect

```bash
python examples/01_forward_kinematics.py
```

The example computes a transform for a nonzero six-joint configuration, then nudges joint 1 by 0.1 radians and prints the resulting change in position. No manufacturer robot is connected.

## C. Jacobian and a numerical check

For a revolute joint with unit z-axis `z_i`, joint origin `p_i`, and tool position `p_e`:

\[
J_{v,i} = z_i \times (p_e-p_i), \qquad J_{\omega,i}=z_i.
\]

The code combines those as a 6×6 geometric Jacobian. The [kinematics regression tests](../../tests/test_kinematics.py) compare its translational rows with finite differences in the forward-kinematics function.

**Important distinction:** this checks internal numerical consistency, not physical accuracy. You still need correct link frames, a verified tool centre point (TCP), real joint limits, and independent CAD/URDF comparison.

## Questions

1. What happens to the Jacobian when two joint axes become aligned?
2. How can two different joint configurations produce the same Cartesian position?
3. Why is unit conversion especially dangerous when progressing from kinematics to inverse dynamics?

Continue to [Lesson 2 — IK](02_INVERSE_KINEMATICS.md).
