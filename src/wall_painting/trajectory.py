"""Mathematically defined cubic, zero-endpoint-speed joint interpolation."""
import numpy as np

def cubic_joint_trajectory(q_start, q_goal, duration_s: float=2., samples: int=101):
    q0 = np.asarray(q_start,dtype=float)
    q1 = np.asarray(q_goal,dtype=float)
    if q0.shape != q1.shape or q0.ndim != 1 or not np.all(np.isfinite(q0)) or not np.all(np.isfinite(q1)):
        raise ValueError("Both joint vectors must be finite, equally shaped 1D arrays")
    if not np.isfinite(duration_s) or duration_s <= 0 or samples < 2:
        raise ValueError("duration_s must be positive and samples >= 2")
    t = np.linspace(0,duration_s,samples)
    u = (t/duration_s)[:,None]
    blend = 3*u*u-2*u*u*u
    d_blend = (6*u-6*u*u)/duration_s
    return t, q0[None,:]+blend*(q1-q0)[None,:], d_blend*(q1-q0)[None,:]
