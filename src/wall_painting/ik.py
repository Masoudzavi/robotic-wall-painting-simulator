"""Position-only IK diagnostics, not a validated tool-pose or physical-motion planner."""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from scipy.optimize import least_squares
from .kinematics import forward_kinematics, geometric_jacobian
from .model.legacy import coursework_joint_bounds

@dataclass(frozen=True)
class PositionIKResult:
    joints_rad: np.ndarray
    residual_m: float
    success: bool
    evaluations: int


def position_ik(target_xyz: np.ndarray, q0: np.ndarray | None = None,
                n_restarts: int = 8, seed: int = 42,
                tolerance_m: float = 1e-4, *,
                joint_bounds: tuple[np.ndarray, np.ndarray] | None = None) -> PositionIKResult:
    """Find a position-only solution using the converted KUKA limits by default.

    Targets use the historical modeled end frame. Its roller geometry is unconfirmed.
    Do not interpret an IK success as evidence of feasible safe painting.
    """
    target = np.asarray(target_xyz,dtype=float).reshape(-1)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise ValueError("target_xyz must be a finite length-three vector in meters")
    if n_restarts < 0:
        raise ValueError("n_restarts must be non-negative")
    lower, upper = coursework_joint_bounds() if joint_bounds is None else joint_bounds
    rng = np.random.default_rng(seed)
    starters = [np.zeros(6)] if q0 is None else [np.asarray(q0,dtype=float).copy()]
    starters.extend(rng.uniform(lower, upper) for _ in range(n_restarts))
    best = None
    total = 0
    for start in starters:
        start = np.clip(start, lower + 1e-7, upper - 1e-7)
        sol = least_squares(
            fun=lambda q:forward_kinematics(q)[:3,3]-target,
            x0=start,
            jac=lambda q:geometric_jacobian(q)[:3,:],
            bounds=(lower, upper),
            max_nfev=120, ftol=1e-10, xtol=1e-10, gtol=1e-10,
        )
        total += sol.nfev
        err = float(np.linalg.norm(forward_kinematics(sol.x)[:3,3]-target))
        if best is None or err < best[0]:
            best = (err, sol.x.copy())
        if err <= tolerance_m:
            break
    return PositionIKResult(best[1], best[0], best[0] <= tolerance_m, total)
