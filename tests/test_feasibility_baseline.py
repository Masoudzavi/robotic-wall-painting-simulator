"""Check the geometry and document the expected failures of the old samples."""

import json
from pathlib import Path

import numpy as np
import pytest

from wall_painting.coverage import Wall
from wall_painting.feasibility import (
    audit_published_baseline,
    floor_penetration,
    max_joint_step,
    tool_normal_angle_deg,
    wall_penetration,
)

DATA = Path(__file__).resolve().parents[1] / "docs/data"


def test_wall_penetration_for_a_quarter_turn_at_the_base():
    wall = Wall()
    q = np.zeros(6)
    assert wall_penetration(q, wall) == pytest.approx(-1.0)
    q[0] = np.pi / 2
    # Base yaw rotates the three positive X offsets onto +Y.
    assert wall_penetration(q, wall) == pytest.approx(0.175 + 1.290 + 0.050 - 1.0)


def test_floor_penetration_for_the_zero_pose():
    # The fourth link and final offset point downward in this pose.
    assert floor_penetration(np.zeros(6)) == pytest.approx(0.575 - 1.635 - 0.453)


def test_tool_angle_measures_the_signed_direction_and_normalizes_the_normal():
    q = np.zeros(6)
    # The zero-pose end-frame +Z points along world -Z.
    assert tool_normal_angle_deg(q, [0, 0, -2]) == pytest.approx(0)
    assert tool_normal_angle_deg(q, [0, 1, 0]) == pytest.approx(90)
    assert tool_normal_angle_deg(q, [0, 0, 1]) == pytest.approx(180)


def test_max_joint_step_between_adjacent_configurations():
    q = [[0, 0], [0.25, -0.5], [0.75, 0.25]]
    assert max_joint_step(q) == pytest.approx(0.75)
    assert max_joint_step(q[:1]) == 0


def test_published_baseline_fails_orientation_and_wall_checks():
    report = audit_published_baseline(DATA / "position_ik_joint_samples.csv")
    assert report["sample_count"] == 116
    assert 78 <= report["samples_through_wall"] <= 82
    assert report["worst_wall_penetration_m"] > 0.01
    assert report["samples_within_30_deg"] == 0


def test_committed_report_matches_the_published_samples():
    report = json.loads((DATA / "baseline_v1.json").read_text(encoding="utf-8"))
    assert report == audit_published_baseline(DATA / "position_ik_joint_samples.csv")


def test_published_baseline_caption_matches_report():
    report = json.loads((DATA / "baseline_v1.json").read_text(encoding="utf-8"))
    caption = (
        f"v1 result: in {report['samples_through_wall']} of {report['sample_count']} samples "
        f"the wrist crosses the wall plane (worst {report['worst_wall_penetration_m']:.2f} m), "
        "and no sample holds the tool within 30° of the wall normal. "
        "Measured in docs/data/baseline_v1.json. Kept as the starting point for v2."
    )
    root = DATA.parents[1]
    for path in (root / "docs/errata.md", root / "docs/index.html"):
        assert caption in path.read_text(encoding="utf-8"), path
