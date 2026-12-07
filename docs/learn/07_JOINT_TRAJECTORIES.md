# Lesson 7 — Joint angles, angular velocity and acceleration

**Level:** MSc robotics · **Time:** 45–65 min · **Prerequisites:** cubic polynomials and degrees/radians.

## Original task

`Path Planning dg.mlx` supplies **six named waypoint configurations**, each containing six joint angles in degrees: A, S, B, O, C, H. The source attempts `cubicpolytraj` and creates position, velocity and acceleration panels.

The source constructs `waypoints = [A; S; B; O; C; H]`, a 6×6 array. [MATLAB `cubicpolytraj`](https://www.mathworks.com/help/robotics/ref/cubicpolytraj.html) reads waypoints from columns and defaults to zero velocity at every knot. Transposing this particular array leaves its shape unchanged. The Python reconstruction treats each named row as one six-joint configuration. Matching the original MATLAB output would require verifying the intended orientation and rerunning the source example.

## Our interpolation choice

For one joint moving from $q_0$ to $q_1$ in a segment of duration $h$, define normalized time $u=(t-t_0)/h$. We use:

$$
q(t)=q_0+(q_1-q_0)(3u^2-2u^3),
\quad \dot q(t)=\frac{q_1-q_0}{h}(6u-6u^2),
\quad \ddot q(t)=\frac{q_1-q_0}{h^2}(6-12u).
$$

Position and velocity are continuous at the waypoints, with zero velocity at every knot. Acceleration can jump because adjoining segments have different second derivatives. At a shared knot, the CSV records the acceleration from the arriving segment. The sample immediately after the knot belongs to the departing segment.

![Source-derived joint trajectory reconstruction](../media/research/05_joint_trajectory.png)

### How to read the plot

- Top: all six joint **positions** in degrees. Colored traces use the original named configurations as endpoints.
- Middle: **angular velocity**, degrees/s. It returns to zero at each integer-second knot.
- Bottom: **angular acceleration**, degrees/s². Abrupt transitions at knots mean this is not a jerk-limited drive trajectory.

The source joint angles are not checked against the real robot manufacturer's limits. Even a mathematically smooth curve cannot be used directly on a physical robot without validation.

## Reproduce in Python

```python
from wall_painting.trajectory_analysis import (
    JOINT_WAYPOINTS_DEG, joint_trajectory, piecewise_stop_cubic,
)

t, q, qdot, qddot = joint_trajectory()
print(q.shape, t[0], t[-1])  # (501, 6), 0.0, 5.0
print('A configuration:', JOINT_WAYPOINTS_DEG[0])
print('H configuration:', JOINT_WAYPOINTS_DEG[-1])
```

### Student exercises

1. Verify numerically that every integer-second timestamp passes through the specified historical joint configuration.
2. Compute the left and right acceleration at one knot. Explain the discontinuity.
3. Call `piecewise_stop_cubic(JOINT_WAYPOINTS_DEG, interval_s=2)` to double the segment duration. How do the peak velocity and acceleration scale?
4. Try quintic interpolation with zero endpoint velocity **and** acceleration; compare the shape, then discuss jerk and real drive limits.

**Answer check:** at fixed angular displacement, doubling duration halves the peak velocity and quarters the peak acceleration for the same normalized polynomial.

[Previous: workspace](06_WORKSPACE.md) · [Next: Cartesian motion](08_CARTESIAN_TRAJECTORIES.md) · [Gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html)
