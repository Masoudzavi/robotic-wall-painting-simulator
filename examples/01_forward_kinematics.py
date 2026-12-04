"""Lesson 1: a small reproducible forward-kinematics experiment."""
import numpy as np
from wall_painting.kinematics import forward_kinematics, geometric_jacobian

q = np.deg2rad([10, -20, 15, 5, -12, 8])
T = forward_kinematics(q)
q2 = q.copy()
q2[0] += 0.1
T2 = forward_kinematics(q2)
print("End-frame XYZ [m] (source-derived model):", np.round(T[:3, 3], 4))
print("XYZ after +0.1 rad on joint 1 [m]:", np.round(T2[:3, 3], 4))
print("Change in XYZ [m]:", np.round(T2[:3, 3] - T[:3, 3], 4))
print("Geometric Jacobian shape:", geometric_jacobian(q).shape)
print("NOT calibrated KUKA robot geometry or a real hardware measurement.")
