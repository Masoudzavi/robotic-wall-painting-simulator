"""Position-only robot joint samples following a given Cartesian target sequence.

CAUTION: The resulting samples are not a collision-checked, time-parameterized,
full-pose, contact-controlled or physically validated painting trajectory.
The DH tree is a coursework reconstruction, not verified KUKA OEM geometry.
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from scipy.optimize import least_squares
from .ik import position_ik
from .kinematics import forward_kinematics, geometric_jacobian
from .model.legacy import coursework_joint_bounds


@dataclass(frozen=True)
class TrackingResult:
    joint_samples_rad: np.ndarray
    position_errors_m: np.ndarray
    largest_absolute_joint_step_rad: float
    achieved_sample_count: int
    within_tolerance: np.ndarray
    tolerance_m: float

    @property
    def all_positions_reached(self) -> bool:
        return bool(np.all(self.within_tolerance))


def position_only_joint_samples(
    cartesian_targets_m: np.ndarray,
    tolerance_m: float = 1e-3,
    smoothness_weight: float = 1e-3,
    random_seed: int = 24,
    *,
    joint_bounds: tuple[np.ndarray, np.ndarray] | None = None,
) -> TrackingResult:
    """Solve position-only IK with a weak joint-change regularizer for sample smoothness.

    Achieved sampling is *not* a collision, force, orientation, velocity or safety check.
    For each target minimize [FK(q)-target, weight*(q-q_prev)]. Joint bounds
    are the converted KUKA intervals unless explicitly supplied.
    """
    points=np.asarray(cartesian_targets_m,dtype=float)
    if points.ndim!=2 or points.shape[1]!=3 or not len(points) or not np.all(np.isfinite(points)):
        raise ValueError('Targets must be non-empty finite N×3 Cartesian points in meters')
    if not np.isfinite(tolerance_m) or tolerance_m<=0:
        raise ValueError('tolerance_m must be positive and finite')
    if not np.isfinite(smoothness_weight) or smoothness_weight<=0:
        raise ValueError('smoothness_weight must be positive and finite')
    qs=np.empty((len(points),6),dtype=float)
    residuals=np.empty(len(points),dtype=float)
    lower, upper = coursework_joint_bounds() if joint_bounds is None else joint_bounds
    first=position_ik(points[0],n_restarts=18,seed=random_seed,tolerance_m=tolerance_m,
                      joint_bounds=(lower, upper))
    qs[0]=first.joints_rad
    residuals[0]=first.residual_m
    regularizer=smoothness_weight*np.eye(6)
    for i in range(1,len(points)):
        prior=qs[i-1].copy();target=points[i]
        def residual(q):
            return np.r_[forward_kinematics(q)[:3,3]-target,smoothness_weight*(q-prior)]
        def jacobian(q):
            return np.vstack((geometric_jacobian(q)[:3,:],regularizer))
        sol=least_squares(residual,np.clip(prior, lower + 1e-7, upper - 1e-7),
                          jac=jacobian,bounds=(lower, upper),
                          max_nfev=120,ftol=1e-10,xtol=1e-10,gtol=1e-10)
        qs[i]=sol.x
        residuals[i]=np.linalg.norm(forward_kinematics(sol.x)[:3,3]-target)
    steps=np.abs(np.diff(qs,axis=0))
    return TrackingResult(qs,residuals,float(np.max(steps)) if steps.size else 0.,
                          int(np.count_nonzero(residuals<=tolerance_m)),
                          residuals<=tolerance_m,tolerance_m)
