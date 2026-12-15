"""Full-pose IK with KUKA joint limits in coursework DH coordinates.

Geometry, singularity avoidance, wall collision and contact are separate checks.
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from .kinematics import LEGACY_DH_SI, chain_transforms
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

    cached_q = frames = error = None

    def residual(q: np.ndarray) -> np.ndarray:
        nonlocal cached_q, frames, error
        cached_q = np.array(q, copy=True)
        frames = np.asarray(chain_transforms(q, dh))
        actual = frames[-1]
        rotation = Rotation.from_matrix(R @ actual[:3, :3].T).as_rotvec()
        error = np.r_[actual[:3, 3] - target[:3, 3], rotation]
        return error

    def jacobian(q: np.ndarray) -> np.ndarray:
        if cached_q is None or not np.array_equal(cached_q, q):
            residual(q)
        axes = frames[:-1, :3, 2]
        linear = np.cross(axes, frames[-1, :3, 3] - frames[:-1, :3, 3])
        phi = error[3:]
        x, y, z = phi
        hat = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
        theta = np.linalg.norm(phi)
        # Right inverse SO(3) Jacobian for log(R_target R_actual^T).
        factor = (1 / 12 if theta < 1e-4 else
                  (1 - theta / (2 * np.tan(theta / 2))) / theta**2)
        right_inverse = np.eye(3) + .5 * hat + factor * hat @ hat
        return np.vstack((linear.T, -right_inverse @ axes.T))

    for start in starters:
        initial = np.clip(start, lower + 1e-8, upper - 1e-8)
        sol = least_squares(residual, initial, jac=jacobian,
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
