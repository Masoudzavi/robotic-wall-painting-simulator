"""Source-informed checks for reconstructed 2024 MATLAB workspace/trajectory study."""

import csv
import json

import numpy as np
import pytest

from wall_painting import trajectory_analysis
from wall_painting.kinematics import LEGACY_DH_SI, forward_kinematics
from wall_painting.model_variants import VARIANTS, get_variant
from wall_painting.trajectory_analysis import (
    CARTESIAN_WAYPOINTS_M,
    JOINT_WAYPOINTS_DEG,
    WAYPOINT_ORDER,
    cartesian_trajectory,
    joint_trajectory,
    piecewise_stop_cubic,
)
from wall_painting.workspace_analysis import (
    PRECISION_POINTS_M,
    matlab_colon,
    reference_skeleton,
    workspace_sample,
)


def test_source_variants_are_explicit_and_distinct():
    assert set(VARIANTS) == {"course_453", "report_153", "alternate_twists"}
    assert np.isclose(get_variant("course_453").dh_si()[5, 2], 0.453)
    assert np.isclose(get_variant("report_153").dh_si()[5, 2], 0.153)
    assert np.isclose(get_variant("alternate_twists").dh_si()[0, 1], -np.pi / 2)
    with pytest.raises(ValueError):
        get_variant("bogus")


def test_report_offset_shifts_the_end_frame_along_its_final_z_axis():
    q = np.deg2rad([25, -15, 75, 10, 20, -30])
    default_dh = get_variant("course_453").dh_si()
    np.testing.assert_allclose(default_dh, LEGACY_DH_SI)
    default = forward_kinematics(q, default_dh)
    report = forward_kinematics(q, get_variant("report_153").dh_si())
    np.testing.assert_allclose(default[:3, :3], report[:3, :3])
    np.testing.assert_allclose(default[:3, 3] - report[:3, 3], 0.3 * default[:3, 2])


def test_fk_produces_valid_rigid_transform_for_every_variant():
    q = np.deg2rad([25, -15, 75, 10, 20, -30])
    for variant in VARIANTS.values():
        H = forward_kinematics(q, variant.dh_si())
        R = H[:3, :3]
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-11)
        assert np.isclose(np.linalg.det(R), 1, atol=1e-11)
        assert np.allclose(H[3, :], [0, 0, 0, 1])


def test_matlab_colon_endpoints_and_sizes():
    assert len(matlab_colon(-185, 185, 20)) == 19
    assert len(matlab_colon(-175, 60, 20)) == 12
    assert len(matlab_colon(-30, 260, 20)) == 15
    assert len(matlab_colon(-175, 60, 4)) == 59
    assert len(matlab_colon(-30, 260, 4)) == 73
    with pytest.raises(ValueError):
        matlab_colon(1, 2, -1)
    with pytest.raises(ValueError):
        matlab_colon(1, 2, float("nan"))


def test_workspace_sampling_matches_original_loop_constraints():
    points, joints = workspace_sample(mode="full")
    assert points.shape == (3420, 3)
    assert joints.shape == (3420, 6)
    assert np.all(joints[:, 3:] == 0)
    np.testing.assert_allclose(
        points[0], forward_kinematics(joints[0])[:3, 3], atol=1e-10
    )
    np.testing.assert_allclose(
        points[-1], forward_kinematics(joints[-1])[:3, 3], atol=1e-10
    )
    assert np.rad2deg(joints[:, 0]).max() <= 185
    assert np.rad2deg(joints[:, 1]).max() <= 60


def test_xz_source_slice_is_2d_projection_from_3d_xyz():
    p, q = workspace_sample(mode="xz")
    assert p.shape == (4307, 3) and np.all(q[:, 0] == 0)
    assert not np.all(p[:, 1] == 0), "Projection must not be confused with Y=0 plane"


def test_reference_skeleton_has_seven_frame_origins():
    p = reference_skeleton()
    assert p.shape == (7, 3) and np.allclose(p[0], [0, 0, 0])


def test_original_waypoint_values_retained():
    assert WAYPOINT_ORDER == ("A", "S", "B", "O", "C", "H")
    assert JOINT_WAYPOINTS_DEG.shape == (6, 6)
    assert np.isclose(JOINT_WAYPOINTS_DEG[0, 0], 140)
    assert np.isclose(JOINT_WAYPOINTS_DEG[-1, -1], -100.9)
    np.testing.assert_allclose(CARTESIAN_WAYPOINTS_M[3], [-0.4, 1, 0])
    assert np.allclose(PRECISION_POINTS_M["B"], [-0.4, 1, 2.8])


def test_cubic_samples_hit_every_historical_joint_configuration():
    t, p, v, _ = joint_trajectory()
    assert p.shape == (501, 6)
    for i in range(6):
        assert np.isclose(t[i * 100], i)
        np.testing.assert_allclose(p[i * 100], JOINT_WAYPOINTS_DEG[i], atol=1e-10)
        np.testing.assert_allclose(v[i * 100], 0, atol=1e-9)


def test_joint_limit_compatibility_reports_each_affected_waypoint_and_joint():
    report = trajectory_analysis.joint_limit_compatibility()
    assert report["waypoints_checked"] == ["A", "S", "B", "O", "C", "H"]
    assert report["workspace_ranges_deg"][1:3] == [[-175, 60], [-30, 260]]
    assert [
        (
            entry["waypoint"],
            entry["joint"],
            entry["angle_deg"],
            entry["bound"],
            entry["bound_deg"],
        )
        for entry in report["outside_range"]
    ] == [
        ("A", 2, 141.383, "upper", 60),
        ("S", 2, 177.181, "upper", 60),
        ("B", 2, 118.780, "upper", 60),
        ("B", 3, -41.927, "lower", -30),
        ("O", 2, 171.978, "upper", 60),
        ("O", 3, -110.830, "lower", -30),
        ("C", 2, 116.351, "upper", 60),
        ("C", 3, -43.375, "lower", -30),
        ("H", 2, 171.596, "upper", 60),
        ("H", 3, -113.311, "lower", -30),
    ]


def test_joint_limit_compatibility_treats_study_bounds_as_inclusive(monkeypatch):
    bounds = trajectory_analysis.JOINT_LIMITS_DEG
    at_bounds = np.tile(bounds.T, (3, 1))
    monkeypatch.setattr(trajectory_analysis, "JOINT_WAYPOINTS_DEG", at_bounds)
    assert trajectory_analysis.joint_limit_compatibility()["outside_range"] == []


def test_xyz_cubic_interpolation_derivatives_and_shapes():
    t, p, v, a = cartesian_trajectory()
    assert p.shape == v.shape == a.shape == (501, 3)
    for i in range(6):
        np.testing.assert_allclose(p[100 * i], CARTESIAN_WAYPOINTS_M[i])
    # Compare one interior time derivative to the exact analytic velocity
    idx = 50
    h = t[1] - t[0]
    np.testing.assert_allclose((p[idx + 1] - p[idx - 1]) / (2 * h), v[idx], atol=2e-4)


def test_piecewise_acceleration_is_not_silently_smoothed():
    time, position, velocity, acceleration = piecewise_stop_cubic(
        [[0.0], [1.0], [3.0]],
        interval_s=2,
        samples_per_interval=4,
    )
    np.testing.assert_allclose(time, np.arange(9) / 2)
    np.testing.assert_allclose(position[::4, 0], [0, 1, 3])
    np.testing.assert_allclose(velocity[::4], 0)
    # At t=2 only the incoming limit is exported. At t=2.5 the
    # outgoing segment is at u=0.25, with acceleration +1.5 units/s^2.
    np.testing.assert_allclose(acceleration[[4, 5], 0], [-1.5, 1.5])
    with pytest.raises(ValueError):
        piecewise_stop_cubic(np.array([[0.0]]))
    with pytest.raises(ValueError):
        piecewise_stop_cubic([[0], [1]], samples_per_interval=2.5)


def test_gallery_regeneration(tmp_path):
    from wall_painting.research_gallery import regenerate

    meta = regenerate(tmp_path / "docs")
    assert meta["workspace_sample_count"] == 3420
    assert meta["xz_sample_count"] == 4307
    assert len(list((tmp_path / "docs/media/research").glob("*.png"))) == 8
    data = tmp_path / "docs/data/research"
    report = json.loads(
        (data / "joint_limit_compatibility.json").read_text(encoding="utf-8")
    )
    assert report == trajectory_analysis.joint_limit_compatibility()
    for name, count in {
        "workspace_full": 3420,
        "workspace_xz": 4307,
        "joint_trajectory": 501,
        "cartesian_trajectory": 501,
    }.items():
        with (data / f"{name}.csv").open(encoding="utf-8", newline="") as stream:
            assert sum(1 for _ in csv.DictReader(stream)) == count
    interactive = json.loads(
        (data / "interactive_trajectory.json").read_text(encoding="utf-8")
    )
    time, joint_positions, *_ = joint_trajectory()
    _, xyz, *_ = cartesian_trajectory()
    np.testing.assert_allclose(interactive["timeline_s"], time[::10])
    np.testing.assert_allclose(
        interactive["joint_angle_deg"], joint_positions[::10], atol=0.0005
    )
    np.testing.assert_allclose(
        interactive["cartesian_position_m"], xyz[::10], atol=0.000005
    )
