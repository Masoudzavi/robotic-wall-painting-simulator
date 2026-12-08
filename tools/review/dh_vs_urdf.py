"""Compare the coursework DH chain with the KUKA KR 20 R3100 URDF (kuka-ros/kuka_robot_descriptions,
kuka_iontec_support/urdf/kr20_r3100_macro.xacro, Apache-2.0). Joint origins below are copied from that file.
Finds a per-joint sign and offset so that q_urdf = sign*q_dh + offset gives the same FLANGE position.
Run from the repository root:  python dh_vs_urdf.py src     (about 1.5 minutes; 32 sign patterns are tried)
Offsets are only defined modulo 360 deg; A6 is not constrained by flange position."""
import sys, itertools, numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else 'src')
from wall_painting.kinematics import chain_transforms, LEGACY_DH_SI

# (xyz, rpy) of each revolute joint origin in its parent frame, all axes are local +z (from kr20_r3100_macro.xacro)
URDF = [((0, 0, 0.236), (np.pi, 0, 0)),
        ((0.175, 0.054, -0.339), (np.pi/2, 0, 0)),
        ((1.29, 0, -0.0975), (0, 0, 0)),
        ((1.407, -0.05, 0.1515), (np.pi/2, 0, -np.pi/2)),
        ((0, 0.0728, -0.228), (0, np.pi/2, np.pi/2)),
        ((0.138, 0, -0.0728), (np.pi/2, 0, -np.pi/2))]
FLANGE = ((0, 0, -0.015), (0, np.pi/2, 0))
LIMITS = np.array([[-3.2289, 3.2289], [-3.0543, 1.0472], [-2.0944, 2.9671],
                   [-6.1087, 6.1087], [-2.2689, 2.2689], [-6.1087, 6.1087]])

def tf(xyz, rpy):
    T = np.eye(4); T[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix(); T[:3, 3] = xyz; return T

def urdf_frames(q):
    T = np.eye(4); out = []
    for (xyz, rpy), qi in zip(URDF, q):
        T = T @ tf(xyz, rpy) @ tf((0, 0, 0), (0, 0, qi)); out.append(T.copy())
    out.append(T @ tf(*FLANGE)); return out

def urdf_points(q):
    return urdf_frames(q)[-1][:3, 3]   # flange origin (J5 frame origins are offset along their axes, so not compared)

def dh_points(q, dh):
    return chain_transforms(q, dh)[-1][:3, 3]

rng = np.random.default_rng(0)
Qs = rng.uniform(LIMITS[:, 0], LIMITS[:, 1], (14, 6))
print("URDF zero-pose flange", urdf_points(np.zeros(6)).round(4), "| coursework zero-pose flange", chain_transforms(np.zeros(6))[-1][:3,3].round(4))
for label, d6 in [("coursework d6=0.453", 0.453), ("coursework d6=0.153", 0.153)]:
    dh = LEGACY_DH_SI.copy(); dh[5, 2] = d6
    best = None
    for signs in (tuple(p)+(1,) for p in itertools.product([1, -1], repeat=5)):  # J6 does not move the flange origin
        s = np.array(signs)
        def res(o): return np.concatenate([urdf_points(s * q + o) - dh_points(q, dh) for q in Qs])
        for o0 in ([0, -np.pi/2, np.pi/2, 0, 0, 0],):
            r = least_squares(res, np.array(o0, float), max_nfev=60)
            rms = np.sqrt(np.mean(r.fun**2))
            if best is None or rms < best[0]: best = (rms, s, r.x)
    rms, s, o = best
    print(f"{label}: best RMS flange position mismatch {rms*1000:.2f} mm; signs {s.tolist()}; offsets deg {np.degrees(o).round(2).tolist()}")
