"""Full-pose IK with KUKA joint limits in coursework DH coordinates.

Geometry, singularity avoidance, wall collision and contact are separate checks.
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from .kinematics import LEGACY_DH_SI, forward_kinematics
from .model.legacy import coursework_joint_bounds


@dataclass(frozen=True)
class PoseIKResult:
    joints_rad: np.ndarray
    translation_error_m: float
    orientation_error_rad: float
    success: bool
    evaluations: int


def pose_ik(target_pose: np.ndarray, q0: np.ndarray | None = None,
            n_restarts: int = 3, seed: int = 32,
            position_tolerance_m: float = 1e-4,
            orientation_tolerance_rad: float = 1e-3, *,
            dh: np.ndarray = LEGACY_DH_SI,
            joint_bounds: tuple[np.ndarray, np.ndarray] | None = None) -> PoseIKResult:
    target = np.asarray(target_pose, dtype=float)
    if target.shape != (4, 4) or not np.all(np.isfinite(target)):
        raise ValueError('target_pose must be a finite 4×4 rigid transform')
    if not np.allclose(target[3], [0., 0., 0., 1.], atol=1e-9):
        raise ValueError('target_pose must have a homogeneous last row')
    R = target[:3, :3]
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(R), 1., atol=1e-6):
        raise ValueError('target_pose requires a valid rotation matrix')
    if n_restarts < 0:
        raise ValueError('n_restarts must be >= 0')
    lower, upper = coursework_joint_bounds() if joint_bounds is None else joint_bounds
    rng = np.random.default_rng(seed)
    starters = [np.zeros(6)] if q0 is None else [np.asarray(q0, dtype=float)]
    if starters[0].shape != (6,) or not np.all(np.isfinite(starters[0])):
        raise ValueError('q0 must be a finite six-element joint vector')
    starters += [rng.uniform(lower, upper) for _ in range(n_restarts)]
    best = None
    evaluations = 0

    def residual(q: np.ndarray) -> np.ndarray:
        actual = forward_kinematics(q, dh)
        position = actual[:3, 3] - target[:3, 3]
        rotation = Rotation.from_matrix(R @ actual[:3, :3].T).as_rotvec()
        return np.r_[position, rotation]

    for start in starters:
        sol = least_squares(residual, np.clip(start, lower + 1e-8, upper - 1e-8),
                            bounds=(lower, upper),
                            max_nfev=140, ftol=1e-10, xtol=1e-10, gtol=1e-10)
        evaluations += sol.nfev
        e = residual(sol.x)
        pos_error = float(np.linalg.norm(e[:3]))
        ori_error = float(np.linalg.norm(e[3:]))
        score = pos_error / position_tolerance_m + ori_error / orientation_tolerance_rad
        if best is None or score < best[0]:
            best = score, sol.x.copy(), pos_error, ori_error
        if pos_error <= position_tolerance_m and ori_error <= orientation_tolerance_rad:
            break
    _, q, pos_error, ori_error = best
    return PoseIKResult(q, pos_error, ori_error,
                        pos_error <= position_tolerance_m and ori_error <= orientation_tolerance_rad,
                        evaluations)
