# Lesson 8 — Cartesian XYZ paths versus joint-space paths

**Level:** MSc robotics · **Time:** 45 min · **Prerequisites:** Lesson 7 and 3D coordinates.

## Two different ways to describe motion

A **Cartesian** path specifies a sequence of tool positions in XYZ space. A **joint** path specifies angles to command at the joints. They are connected by FK and IK, but one is not automatically a valid realization of the other.

The 2024 `Path Planning XYZ.mlx` source defines the following six points in millimetres. We convert to metres in Python:

| Point | X [m] | Y [m] | Z [m] | Interpretation in coursework |
|---|---:|---:|---:|---|
| A | 1.0 | 0.0 | 0.020 | Near paint container |
| S | 1.0 | 0.0 | 0.800 | Approach/stop above container |
| B | −0.4 | 1.0 | 2.800 | High wall point |
| O | −0.4 | 1.0 | 0.000 | Low wall point |
| C | −0.2 | 1.0 | 2.800 | Adjacent high wall point |
| H | −0.2 | 1.0 | 0.000 | Adjacent low wall point |

The source uses cubic interpolation to produce XYZ position, velocity and acceleration. Python uses the piecewise cubic from Lesson 7. All three axes share the same blend factor, so each segment traces a straight line in space and comes to zero velocity at its endpoints. The original MATLAB output has not been independently matched.

![XYZ position/velocity/acceleration](../media/research/06_cartesian_trajectory.png)

The position graph describes the commanded *ideal geometric targets*. Derivative graphs describe their mathematical time derivatives. They are not measurements from a robot.

![3D waypoint route](../media/research/07_cartesian_path.png)

## What the curve does not show

- It does **not** constrain the roller's orientation against the wall.
- It does **not** enforce collision clearance with the container, wall, or robot links.
- It does **not** prove that consecutive Cartesian points have a smoothly connecting 6R IK path.
- It does **not** apply the proposed 2 N contact force.

In the current Python package, the old A–S–B–O–C–H path and the newer 116-target wall raster are kept **separate**. They serve different educational demonstrations.

## Reproduce

```python
from wall_painting.trajectory_analysis import cartesian_trajectory

t, pos, vel, acc = cartesian_trajectory()
print('At B (2 s):', pos[200], 'metres')
print('At O (3 s):', pos[300], 'metres')
```

## Exercises

1. Plot Y vs Z for the Cartesian samples. Identify which segments leave the wall plane `Y = 1.0 m`.
2. Compare the geometric path to the four-stroke raster. Why does one not imply the other?
3. Implement a Cartesian path length calculation. Do not equate path length to robot movement time without speed limits.
4. Outline the IK, orientation, collision, torque and force-control checks required before using this path on hardware.

[Previous: joint trajectories](07_JOINT_TRAJECTORIES.md) · [Next: validation](09_VERIFICATION.md) · [Gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html)
