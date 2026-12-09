"""Standard DH forward kinematics recovered from the 2024 group MATLAB script.

Every length in LEGACY_DH_SI is in meters; angles are radians.
The default is the historical 453 mm end frame. See model.legacy for the independently verified 153 mm variant.
"""
from __future__ import annotations
import numpy as np

# Legacy course [a (mm), alpha (rad), d (mm), theta offset (rad)] converted to SI.
# The historical offset is retained here for reproducible v1 artifacts.
LEGACY_DH_SI = np.array([
    [0.175, np.pi / 2, 0.575, 0.0],
    [1.290, 0.0,       0.0,   0.0],
    [0.050, np.pi / 2, 0.0,   0.0],
    [0.0,  -np.pi / 2, 1.635, 0.0],
    [0.0,   np.pi / 2, 0.0,   0.0],
    [0.0,   0.0,       0.453, 0.0],
], dtype=float)


def dh_transform(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    """Standard Denavit-Hartenberg transform: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.,  sa,       ca,      d],
        [0.,  0.,       0.,      1.],
    ], dtype=float)


def _check_q(q: np.ndarray, dh: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=float).reshape(-1)
    if q.shape != (dh.shape[0],) or not np.all(np.isfinite(q)):
        raise ValueError(f"Expected {dh.shape[0]} finite joint angles in radians")
    return q


def chain_transforms(q: np.ndarray, dh: np.ndarray = LEGACY_DH_SI) -> list[np.ndarray]:
    """Return base and every link transform in the WORLD=BASE coordinate frame."""
    q = _check_q(q, dh)
    T = np.eye(4)
    result = [T.copy()]
    for angle, (a, alpha, d, offset) in zip(q, dh):
        T = T @ dh_transform(a, alpha, d, angle + offset)
        result.append(T.copy())
    return result


def forward_kinematics(q: np.ndarray, dh: np.ndarray = LEGACY_DH_SI) -> np.ndarray:
    return chain_transforms(q, dh)[-1]


def joint_positions(q: np.ndarray, dh: np.ndarray = LEGACY_DH_SI) -> np.ndarray:
    return np.stack([T[:3, 3] for T in chain_transforms(q, dh)])


def geometric_jacobian(q: np.ndarray, dh: np.ndarray = LEGACY_DH_SI) -> np.ndarray:
    """6×N geometric Jacobian for a serial revolute chain; linear rows first."""
    frames = chain_transforms(q, dh)
    p_end = frames[-1][:3, 3]
    columns = []
    for T in frames[:-1]:
        z_axis = T[:3, 2]
        p_origin = T[:3, 3]
        columns.append(np.r_[np.cross(z_axis, p_end-p_origin), z_axis])
    return np.column_stack(columns)
