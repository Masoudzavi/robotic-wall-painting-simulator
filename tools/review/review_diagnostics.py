"""Reproduce the v1 review findings for robotic-wall-painting-simulator.

Run from the repository root (after `pip install -e .`):
    python review_diagnostics.py               # checks on the published joint samples (seconds)
    python review_diagnostics.py --oriented    # also tries roller-normal full-pose IK (a few minutes)

What it measures, on docs/data/position_ik_joint_samples.csv:
  1. Wall penetration: points sampled along each link segment of the stick-figure
     chain (no link thickness), compared with the wall plane y = 1.0 m.
  2. Floor penetration: the same points compared with z = 0.
  3. Tool orientation: angle between the last frame's z axis and the wall normal (+y).
  4. Joint continuity: largest per-sample joint step.

Limits of this check: links are lines, not volumes, so real collisions are UNDER-counted.
The model is the repository's coursework DH chain (d6 = 0.453 m) as published.
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, "src")
from wall_painting.coverage import Wall, raster_path  # noqa: E402
from wall_painting.kinematics import forward_kinematics, joint_positions  # noqa: E402

WALL = Wall()
SEGMENT_NAMES = ["base-J2", "J2-J3 (upper arm)", "J3-J4", "J4-J5 (forearm)", "J5-J6", "J6-flange"]


def load_published(path: Path) -> np.ndarray:
    with path.open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    return np.array([[float(r[f"joint{i}_rad"]) for i in range(1, 7)] for r in rows])


def segment_extremes(q: np.ndarray, n: int = 30) -> np.ndarray:
    """Per link segment: (max distance beyond wall plane, min height). Shape (6, 2)."""
    P = joint_positions(q)
    out = []
    for k in range(len(P) - 1):
        s = np.linspace(P[k], P[k + 1], n)
        out.append((s[:, 1].max() - WALL.y, s[:, 2].min()))
    return np.array(out)


def tool_normal_angle_deg(q: np.ndarray) -> float:
    z_tool = forward_kinematics(q)[:3, 2]
    return float(np.degrees(np.arccos(np.clip(z_tool @ np.array([0.0, 1.0, 0.0]), -1, 1))))


def report(Q: np.ndarray, label: str, tol: float = 0.01, skip_last_segment: bool = False) -> None:
    E = np.array([segment_extremes(q) for q in Q])
    print(f"\n== {label} ({len(Q)} samples) ==")
    for k, name in enumerate(SEGMENT_NAMES):
        if skip_last_segment and k == len(SEGMENT_NAMES) - 1:
            continue
        through = int((E[:, k, 0] > tol).sum())
        below = int((E[:, k, 1] < -tol).sum())
        print(f"  {name:18s} through wall >{tol*100:.0f} cm: {through:3d}  (worst {E[:, k, 0].max():+.3f} m)"
              f" | below floor: {below}")
    worst = E[:, :, 0].max(axis=1) if not skip_last_segment else E[:, :-1, 0].max(axis=1)
    print(f"  samples with ANY link through the wall: {(worst > tol).sum()} / {len(Q)}")
    ang = np.array([tool_normal_angle_deg(q) for q in Q])
    print(f"  tool z vs wall normal [deg]: min {ang.min():.1f}  median {np.median(ang):.1f}  max {ang.max():.1f}"
          f"  | within 30 deg: {(ang < 30).sum()}")
    steps = np.abs(np.diff(Q, axis=0)).max(axis=1)
    print(f"  largest joint step: {steps.max():.3f} rad | steps > 0.5 rad: {(steps > 0.5).sum()}")


def oriented_attempt(tool_length: float) -> np.ndarray:
    """Sequential full-pose IK with roller axis = world x and tool z pointing into the wall."""
    from wall_painting.pose_ik import pose_ik

    R = np.column_stack([[1, 0, 0], [0, 0, -1], [0, 1, 0]])  # tool x, y, z in world coordinates
    q_prev, Q = None, []
    for p in raster_path(WALL):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = p - np.array([0.0, tool_length, 0.0])  # flange stands off the wall by the tool length
        sol = pose_ik(T, q0=q_prev, n_restarts=10, seed=1)
        Q.append(sol.joints_rad)
        q_prev = sol.joints_rad
    return np.array(Q)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="docs/data/position_ik_joint_samples.csv")
    ap.add_argument("--oriented", action="store_true", help="also run roller-normal full-pose IK")
    args = ap.parse_args()

    report(load_published(Path(args.csv)), "published v1 position-only samples")
    if args.oriented:
        for tool in (0.0, 0.2):
            # the last segment ends ON the wall by construction when tool = 0, so it is excluded
            report(oriented_attempt(tool), f"roller-normal full-pose IK, tool length {tool} m",
                   skip_last_segment=True)
        print("\nNote: seeding each waypoint with the previous solution still produces branch jumps;"
              " Milestone 2 replaces this with a ladder-graph search.")


if __name__ == "__main__":
    main()
