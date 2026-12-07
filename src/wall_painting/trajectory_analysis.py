"""Piecewise cubic interpolation of the 2024 waypoint tables.

The source MATLAB joint script passes six rows as waypoint vectors, which is an
ambiguous orientation for MATLAB cubicpolytraj (expects dimensions-by-knots).
Here each historical row is explicitly treated as one six-joint configuration.
Between each pair a zero-endpoint-speed cubic is used. It is C1 across knot
boundaries but acceleration can jump. This choice is a documented educational
reconstruction. MATLAB also defaults to zero velocity at the waypoints, but
the original MATLAB output and square waypoint array have not been matched.
"""

from __future__ import annotations

from itertools import pairwise
from numbers import Integral

import numpy as np

from .trajectory import cubic_joint_trajectory
from .workspace_analysis import JOINT_LIMITS_DEG, PRECISION_POINTS_M

WAYPOINT_ORDER = ("A", "S", "B", "O", "C", "H")
# Historical values [degrees] from "Path Planning dg.mlx". Rows=A,S,B,O,C,H.
JOINT_WAYPOINTS_DEG = np.asarray(
    [
        [140, 141.383, 181.87, 176.27, -61.222, 84.4672],
        [140, 177.181, 172.09, 177.083, -14.168, 84.4672],
        [78.48, 118.78, -41.927, -43.641, -43.038, -88.077],
        [78.48, 171.978, -110.83, -154.259, -6.117, 58.155],
        [60.25, 116.351, -43.375, -18.616, -48.879, -88.077],
        [60.25, 171.596, -113.311, -172.631, -4.787, -100.9],
    ],
    dtype=float,
)
CARTESIAN_WAYPOINTS_M = np.asarray(
    [PRECISION_POINTS_M[x] for x in WAYPOINT_ORDER], dtype=float
)


def joint_limit_compatibility() -> dict:
    """Compare the recorded waypoint angles with the inclusive workspace bounds."""
    outside_range = []
    for waypoint, angles in zip(WAYPOINT_ORDER, JOINT_WAYPOINTS_DEG, strict=True):
        for joint, (angle, (lower, upper)) in enumerate(
            zip(angles, JOINT_LIMITS_DEG, strict=True), start=1
        ):
            if lower <= angle <= upper:
                continue
            below = angle < lower
            outside_range.append(
                {
                    "waypoint": waypoint,
                    "joint": joint,
                    "angle_deg": float(angle),
                    "bound": "lower" if below else "upper",
                    "bound_deg": float(lower if below else upper),
                }
            )
    return {
        "scope": (
            "Recorded coursework angles compared with workspace study bounds in degrees. "
            "Physical joint limits and coordinate conventions remain unverified."
        ),
        "workspace_ranges_deg": JOINT_LIMITS_DEG.tolist(),
        "waypoints_checked": list(WAYPOINT_ORDER),
        "outside_range": outside_range,
    }


def piecewise_stop_cubic(
    points: np.ndarray, *, interval_s=1.0, samples_per_interval=100
):
    """Return time, positions, velocities and accelerations in input units.

    Each shared knot appears once. Its reported acceleration is the incoming
    segment's limit. Acceleration can jump across a knot even at zero velocity.
    """
    points = np.asarray(points, dtype=float)
    if (
        points.ndim != 2
        or points.shape[0] < 2
        or not points.shape[1]
        or not np.isfinite(points).all()
    ):
        raise ValueError(
            "points must contain at least two finite waypoint rows and one dimension"
        )
    if not np.isfinite(interval_s) or interval_s <= 0:
        raise ValueError("interval_s must be positive and finite")
    if not isinstance(samples_per_interval, Integral) or samples_per_interval < 2:
        raise ValueError("samples_per_interval must be an integer of at least two")

    times, positions, velocities, accelerations = [], [], [], []
    for segment, (start, end) in enumerate(pairwise(points)):
        local_time, position, velocity = cubic_joint_trajectory(
            start,
            end,
            duration_s=interval_s,
            samples=samples_per_interval + 1,
        )
        u = local_time / interval_s
        acceleration = ((6 - 12 * u) / interval_s**2)[:, None] * (end - start)
        first = 0 if segment == 0 else 1
        times.append(segment * interval_s + local_time[first:])
        positions.append(position[first:])
        velocities.append(velocity[first:])
        accelerations.append(acceleration[first:])
    return tuple(
        np.concatenate(values)
        for values in (times, positions, velocities, accelerations)
    )


def joint_trajectory():
    """Interpolate the historical joint waypoint table in degrees."""
    return piecewise_stop_cubic(JOINT_WAYPOINTS_DEG)


def cartesian_trajectory():
    """Interpolate the independent Cartesian waypoint table in metres."""
    return piecewise_stop_cubic(CARTESIAN_WAYPOINTS_M)
