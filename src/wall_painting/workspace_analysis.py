"""Sample end-frame positions over the historical joint grids."""

import numpy as np

from .kinematics import forward_kinematics, joint_positions
from .model_variants import get_variant

# Sweep limits transcribed from the coursework, in degrees.
JOINT_LIMITS_DEG = np.array(
    [
        [-185, 185],
        [-175, 60],
        [-30, 260],
        [-350, 350],
        [-130, 130],
        [-350, 350],
    ],
    dtype=float,
)

# Planning coordinates come from the XYZ script. An intermediate workspace
# script assigned O the same coordinates as B.
PRECISION_POINTS_M = {
    "A": (1.0, 0.0, 0.020),
    "S": (1.0, 0.0, 0.800),
    "B": (-0.4, 1.0, 2.800),
    "O": (-0.4, 1.0, 0.0),
    "C": (-0.2, 1.0, 2.800),
    "H": (-0.2, 1.0, 0.0),
}


def matlab_colon(start: float, stop: float, step: float) -> np.ndarray:
    """Return a positive-step grid up to the last sample at or below stop."""
    if not np.isfinite([start, stop, step]).all() or step <= 0 or stop < start:
        raise ValueError("Require finite endpoints, positive step and stop >= start")
    count = int(np.floor((stop - start) / step + 1e-10)) + 1
    return start + step * np.arange(count, dtype=float)


def workspace_sample(*, variant="course_453", mode="full", step_deg=None):
    """Return end-frame XYZ in metres and the sampled joint angles in radians.

    The full grid samples q1 through q3 every 20°. The X–Z study fixes q1
    at zero and samples q2 and q3 every 4°. Both hold q4 through q6 at zero.
    The X–Z study still returns three coordinates per point.
    """
    if mode not in {"full", "xz"}:
        raise ValueError("mode must be full or xz")
    step = (20 if mode == "full" else 4) if step_deg is None else float(step_deg)
    q1 = matlab_colon(*JOINT_LIMITS_DEG[0], step) if mode == "full" else [0.0]
    q2 = matlab_colon(*JOINT_LIMITS_DEG[1], step)
    q3 = matlab_colon(*JOINT_LIMITS_DEG[2], step)
    grid = np.stack(np.meshgrid(q1, q2, q3, indexing="ij"), axis=-1).reshape(-1, 3)
    joints = np.zeros((len(grid), 6))
    joints[:, :3] = np.deg2rad(grid)
    dh = get_variant(variant).dh_si()
    positions = np.array([forward_kinematics(q, dh)[:3, 3] for q in joints])
    return positions, joints


def reference_skeleton(q_deg=(0, 90, 0, 0, 0, 0), variant="course_453"):
    """Return the base and six frame origins for the stated reference pose."""
    return joint_positions(np.deg2rad(q_deg), get_variant(variant).dh_si())
