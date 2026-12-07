# Lesson 6 — Sampling a robot workspace and reading the plots

**Level:** MSc robotics · **Time:** 40–60 min · **Prerequisites:** Lesson 5 and basic Python loops/arrays.

## The question

*Where can the end frame reach when certain joint angles are allowed to vary?* In coursework, this is commonly approximated by a cloud of FK points. The resulting cloud is **not** equivalent to a collision-free, orientation-constrained feasible painting region.

## Reproducing the source procedure

The `Fwd @ Work space rev 7.mlx` code steps joint 1 from −185° to +185°, joint 2 from −175° to +60°, and joint 3 from −30° to +260°, using 20° increments. Joints 4–6 remain fixed at zero. The result is a discrete end-frame sample cloud.

The `workspace XZ.mlx` study fixes joint 1 at **0°** and varies joints 2 and 3 in **4°** increments. The gallery projects the resulting XYZ coordinates onto X–Z by omitting the Y coordinate from the plot.

```python
from wall_painting.workspace_analysis import workspace_sample

points3d, joint_sets = workspace_sample(mode='full')
points_xz, joint_sets_xz = workspace_sample(mode='xz')
print('full samples:', len(points3d))
print('XZ samples:', len(points_xz))
```

Expected sample counts with the MATLAB-like colon stop convention: **3420** samples in the 20° full grid and **4307** in the 4° XZ grid. Sampling density, fixed wrist configuration and joint-limit assumptions affect the cloud's shape.

## Reading the graphics

![Reconstructed 3D workspace](../media/research/02_workspace_3d.png)

**Figure A: 3D workspace.** Every dot is one end-frame position obtained from one sampled joint vector. A sparse region could simply reflect sampling density. It is not necessarily physically unreachable.

![Reconstructed X–Z projection](../media/research/03_workspace_xz.png)

**Figure B: X–Z projection.** This removes Y from the plot; it does not mean all plotted points lie at the wall depth. Different Y positions can overlap at the same X–Z coordinates.

![Robot and precision points](../media/research/04_workspace_targets.png)

**Figure C: source planning targets overlay.** A/S/B/O/C/H coordinates come from the Cartesian path source; the yellow skeleton shows one *independent* FK pose. This is not a solved IK trajectory. B and C, and O and H, are near one another and may visually overlap.

## What workspace sampling can and cannot tell us

**Can:** illustrate reach envelopes under specific sampling assumptions; compare parameter variants; screen obvious out-of-range points; teach FK.

**Cannot:** prove complete reachability of a continuous task; guarantee joint and tool orientations; avoid wall or self-collisions; establish feasible speed/torque; prove the real robot's manufacturer geometry.

A useful *next* engineering step is solving full tool-pose IK at every waypoint, then checking continuous trajectories, collision clearance and drive limits. The present coursework reconstruction intentionally does not claim that step is complete.

## Student exercises

1. Change the full-grid step from 20° to 10°. Predict the approximate multiplication in point count, then run it. Why are the point positions not evenly distributed in Cartesian space?
2. In [the sampling function](../../src/wall_painting/workspace_analysis.py), change the fixed q1 value from 0° to 20° and regenerate the X–Z plot. How does the projection change?
3. Repeat with `report_153` and `alternate_twists`. Explain why the plots differ without declaring one automatically correct.
4. Implement a nearest-sampled-point test for B and C. Explain why a small nearest distance does **not** prove continuous feasible motion.

**Answer direction:** FK is nonlinear, so a uniform joint grid maps to a nonuniform Cartesian point distribution. Nearest-neighbor sampling does not check orientation, intermediate path or collision.

[Previous: DH variants](05_SOURCE_MODELS.md) · [Next: joint trajectories](07_JOINT_TRAJECTORIES.md) · [Gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html)
