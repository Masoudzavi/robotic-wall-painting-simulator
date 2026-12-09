"""Measure how far the transcribed joint waypoints miss their separate targets."""

import json

import numpy as np

from .kinematics import forward_kinematics
from .model.legacy import legacy_dh
from .trajectory_analysis import CARTESIAN_WAYPOINTS_M, JOINT_WAYPOINTS_DEG, WAYPOINT_ORDER


def waypoint_errors_m() -> dict[str, float]:
    """Reproduce the 2024 numerical convention, including its 453 mm offset."""
    chain = legacy_dh(0.453)
    angles = np.deg2rad(JOINT_WAYPOINTS_DEG)
    errors = [
        float(np.linalg.norm(forward_kinematics(q, chain)[:3, 3] - target))
        for q, target in zip(angles, CARTESIAN_WAYPOINTS_M, strict=True)
    ]
    return dict(zip(WAYPOINT_ORDER, errors, strict=True))


if __name__ == "__main__":
    print(json.dumps(waypoint_errors_m(), indent=2))
