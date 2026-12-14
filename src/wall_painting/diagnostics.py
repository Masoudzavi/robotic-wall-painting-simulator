"""Finite-sample Cartesian reachability diagnostics, not collision-aware planning."""
from __future__ import annotations
import numpy as np
from .ik import position_ik
from .kinematics import geometric_jacobian


def sample_position_reachability(path: np.ndarray, count: int = 12, seed: int = 42, *, joint_bounds=None) -> dict:
    arr = np.asarray(path, dtype=float)
    if arr.ndim != 2 or arr.shape[1] != 3 or len(arr) < 1 or not np.all(np.isfinite(arr)):
        raise ValueError('path must be a non-empty finite N×3 array')
    if count < 1:
        raise ValueError('count must be positive')
    indices = np.unique(np.linspace(0, len(arr) - 1, min(count, len(arr)), dtype=int))
    records = []
    warm_start = None
    for i in indices:
        solution = position_ik(arr[i], q0=warm_start, n_restarts=3, seed=seed + int(i), tolerance_m=1e-3,
                               joint_bounds=joint_bounds)
        if solution.success:
            warm_start = solution.joints_rad.copy()
        condition = float(np.linalg.cond(geometric_jacobian(solution.joints_rad)))
        records.append({
            'waypoint_id': int(i),
            'target_xyz_m': arr[i].round(4).tolist(),
            'position_only_ik_success': bool(solution.success),
            'residual_m': round(float(solution.residual_m), 6),
            'jacobian_condition_number': round(condition, 3) if np.isfinite(condition) else None,
            'joint_configuration_rad': solution.joints_rad.round(5).tolist(),
        })
    return {
        'checked_sample_waypoints': len(records),
        'sample_successes_position_only': sum(r['position_only_ik_success'] for r in records),
        'note': 'Independent position IK checks at sparse waypoints; does NOT establish a continuous, oriented, collision-free arm motion.',
        'records': records,
    }
