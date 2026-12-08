"""Measure the published coursework-DH baseline against idealized planes."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from .coverage import Wall
from .kinematics import forward_kinematics, joint_positions

WALL_THRESHOLD_M = 0.01
TOOL_ANGLE_THRESHOLD_DEG = 30.0


def wall_penetration(q: np.ndarray, wall: Wall) -> float:
    """Return the greatest signed +Y distance from the infinite wall plane."""
    # Distance changes affinely along each straight link segment. The
    # extrema are at its endpoints, so interior samples cannot exceed them.
    return float(np.max(joint_positions(q)[:, 1]) - wall.y)


def floor_penetration(q: np.ndarray) -> float:
    """Return the lowest centreline height in metres, signed from z = 0."""
    return float(np.min(joint_positions(q)[:, 2]))


def tool_normal_angle_deg(q: np.ndarray, wall_normal: np.ndarray) -> float:
    """Return the angle in degrees between the DH end-frame +Z and the normal."""
    normal = np.asarray(wall_normal, dtype=float)
    if normal.shape != (3,) or not np.isfinite(normal).all():
        raise ValueError("wall_normal must be a finite 3D vector")
    length = np.linalg.norm(normal)
    if not np.isfinite(length) or length == 0:
        raise ValueError("wall_normal must have finite, nonzero length")
    end_z = forward_kinematics(q)[:3, 2]
    cosine = np.clip(end_z @ (normal / length), -1.0, 1.0)
    return float(np.rad2deg(np.arccos(cosine)))


def max_joint_step(Q: np.ndarray) -> float:
    """Return the largest raw angle change between successive rows, in radians."""
    samples = np.asarray(Q, dtype=float)
    if samples.ndim != 2 or not samples.shape[1] or not np.isfinite(samples).all():
        raise ValueError("Q must be a finite 2D array with at least one joint column")
    return float(np.max(np.abs(np.diff(samples, axis=0)), initial=0.0))


def audit_published_baseline(csv_path: Path) -> dict:
    """Measure the stored samples using the published 453 mm coursework chain."""
    columns = [f"joint{joint}_rad" for joint in range(1, 7)]
    with csv_path.open(encoding="utf-8", newline="") as stream:
        samples = np.asarray(
            [
                [float(row[column]) for column in columns]
                for row in csv.DictReader(stream)
            ]
        )
    if not len(samples):
        raise ValueError("The published joint CSV contains no samples")

    wall = Wall()
    normal = np.array([0.0, 1.0, 0.0])
    penetration = np.array([wall_penetration(q, wall) for q in samples])
    angle = np.array([tool_normal_angle_deg(q, normal) for q in samples])
    return {
        "model": "Published coursework DH chain with d6 = 0.453 m",
        "scope": "Straight link centrelines, infinite planes, and sampled poses only. The DH end frame has no calibrated roller tool.",
        "sample_count": len(samples),
        "wall_plane_y_m": wall.y,
        "wall_penetration_threshold_m": WALL_THRESHOLD_M,
        "samples_through_wall": int(np.count_nonzero(penetration > WALL_THRESHOLD_M)),
        "worst_wall_penetration_m": round(float(penetration.max()), 9),
        "minimum_link_height_m": round(min(floor_penetration(q) for q in samples), 9),
        "tool_normal_angle_deg": {
            "min": round(float(angle.min()), 9),
            "median": round(float(np.median(angle)), 9),
            "max": round(float(angle.max()), 9),
        },
        "samples_within_30_deg": int(
            np.count_nonzero(angle <= TOOL_ANGLE_THRESHOLD_DEG)
        ),
        "max_joint_step_rad": round(max_joint_step(samples), 9),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--csv", type=Path, default=Path("docs/data/position_ik_joint_samples.csv")
    )
    parser.add_argument("--out", type=Path, default=Path("docs/data/baseline_v1.json"))
    args = parser.parse_args()
    report = json.dumps(audit_published_baseline(args.csv), indent=2) + "\n"
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(report, encoding="utf-8", newline="\n")
    print(report, end="")


if __name__ == "__main__":
    main()
