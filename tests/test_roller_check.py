import csv
import html
import json
from math import fsum
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from wall_painting.check.release_assets import (
    BASELINE_MARKERS,
    ROLLER_MARKERS,
    STATUS_GATE_MARKERS,
    STATUS_CONTINUITY_MARKERS,
    STATUS_SENSITIVITY_MARKERS,
    SUMMARY_MARKERS,
    WALL_CAPTION_MARKERS,
    base_distance_cases,
    baseline_caption,
    render_results,
    render_status_gates,
    render_status_continuity,
    render_status_sensitivity,
    complete_distance_groups,
    distance_summary,
    speed_cases,
    render_summary,
    wall_caption,
)
from wall_painting.check.roller_task import (
    Candidate,
    PlaneClearances,
    capsule_plane_gap,
    check_stroke,
    contact_candidates,
    describe_stroke_runs,
    flange_target,
    load_config,
    plane_clearances,
    samples_by_stroke,
    select_continuous_path,
    velocity_fractions,
)
from wall_painting.model.kuka import load_kuka
from wall_painting.model.legacy import kuka_to_legacy, wrapped_joint_delta


ROOT = Path(__file__).resolve().parents[1]


def settings():
    return {name: item["value"] for name, item in load_config().items()}


def test_capsule_distance_matches_analytic_plane_gap():
    gap = capsule_plane_gap(
        np.array([0., .1, .2]), np.array([.3, .1, .4]), .05, np.zeros(3), np.array([0., 0., 1.])
    )
    np.testing.assert_allclose(gap, .15, atol=1e-12)


def test_known_wall_crossing_is_rejected():
    cfg = settings()
    q_kuka = np.deg2rad([-90., 0., 0., 0., 0., 0.])
    clearance = plane_clearances(kuka_to_legacy(q_kuka), cfg)
    assert any(gaps[0] < 0 for name, gaps in clearance.gaps_m.items() if name.startswith("A"))
    assert clearance.wall_gap_m < 0


def test_nominal_contact_shaft_clears_wall_without_the_arm(monkeypatch):
    cfg = dict(settings(), link_radii_m=[0.] * 6)
    contact = np.array([0., cfg["wall_y_m"], 1.])
    flange, axis = flange_target(contact, 0., cfg)
    model = SimpleNamespace(chain_frames=lambda q: np.repeat(flange[None, :, :], 8, axis=0))
    monkeypatch.setattr("wall_painting.check.roller_task.load_kuka", lambda: model)
    clearance = plane_clearances(np.zeros(6), cfg)
    assert clearance.wall_gap_m > 0
    np.testing.assert_allclose(clearance.gaps_m["tool_shaft"][0], .075, atol=1e-12)
    roller_wall, roller_floor = clearance.gaps_m["roller"]
    assert roller_wall is None
    np.testing.assert_allclose(roller_floor, axis[2] - cfg["roller_radius_m"], atol=1e-12)
    np.testing.assert_allclose(np.linalg.norm(np.diff(clearance.roller_axis_ends_m, axis=0)),
                               cfg["roller_width_m"], atol=1e-12)

    # Recreating the old capsule as a test fixture identifies its failure by name.
    old_geometry = plane_clearances(np.zeros(6), dict(cfg, tool_bracket_offset_m=0.))
    closest = old_geometry.report()["closest_clearance"]
    assert (closest["body"], closest["plane"]) == ("tool_shaft", "wall")
    np.testing.assert_allclose(closest["gap_m"], -.025, atol=1e-12)


def test_bracket_joins_the_shaft_and_roller_and_checks_the_oriented_box(monkeypatch):
    cfg = dict(settings(), link_radii_m=[0.] * 6)
    flange, roller_axis = flange_target(np.array([0., cfg["wall_y_m"], 1.]), 30., cfg)
    model = SimpleNamespace(chain_frames=lambda q: np.repeat(flange[None, :, :], 8, axis=0))
    monkeypatch.setattr("wall_painting.check.roller_task.load_kuka", lambda: model)
    clearance = plane_clearances(np.zeros(6), cfg)
    ends = clearance.bracket_endpoints_m
    np.testing.assert_allclose(ends[0], clearance.chain_m[-1], atol=1e-12)
    np.testing.assert_allclose(ends[1], roller_axis, atol=1e-12)
    np.testing.assert_allclose(ends[1], np.mean(clearance.roller_axis_ends_m, axis=0), atol=1e-12)
    side = cfg["tool_bracket_cross_section_m"]
    corners = [end + side / 2 * (sx * flange[:3, 0] + sy * flange[:3, 1])
               for end in ends for sx in (-1, 1) for sy in (-1, 1)]
    wall, floor = clearance.gaps_m["tool_bracket"]
    np.testing.assert_allclose(wall, cfg["wall_y_m"] - max(point[1] for point in corners), atol=1e-12)
    np.testing.assert_allclose(floor, min(point[2] for point in corners) - cfg["floor_z_m"], atol=1e-12)
    assert wall < cfg["clearance_margin_m"]
    assert clearance.report()["closest_clearance"]["body"] == "tool_bracket"


def test_computed_full_pose_reproduces_target_and_axis():
    cfg = settings()
    contact = samples_by_stroke(cfg)[0][60]
    valid, rejected, reason, solves = contact_candidates(contact, cfg, np.random.default_rng(42))
    sample = valid[0] if valid else rejected
    assert sample is not None
    assert solves >= cfg["minimum_seed_count"]
    wanted, correct_axis = flange_target(contact, sample.tilt_deg, cfg)
    achieved = load_kuka().forward(np.deg2rad(sample.report()["joints_kuka_deg"]))
    assert np.linalg.norm(achieved[:3, 3] - wanted[:3, 3]) < 1e-6
    orientation = Rotation.from_matrix(achieved[:3, :3].T @ wanted[:3, :3]).magnitude()
    assert orientation < 1e-6
    np.testing.assert_allclose(achieved[:3, 0], [1., 0., 0.], atol=1e-6)
    np.testing.assert_allclose(achieved[:3, 3] + cfg["tool_length_m"] * achieved[:3, 2], correct_axis, atol=1e-6)


def test_bounded_a1_cannot_wrap_across_opposite_travel_limits():
    before, after = [np.deg2rad([a, 0., 0., 0., 0., 0.]) for a in (179., -179.)]
    np.testing.assert_allclose(np.rad2deg(wrapped_joint_delta(after - before)), [2., 0., 0., 0., 0., 0.], atol=1e-10)
    rungs = [[SimpleNamespace(joints=pose)] for pose in (before, after)]
    assert sorted(select_continuous_path(rungs, settings())) == [0]


def test_crossing_180_uses_the_retained_bounded_wrist_representation():
    def pose(angle):
        return SimpleNamespace(joints=np.deg2rad([0., 0., 0., angle, 0., 0.]))
    left, wrapped, unwrapped = pose(-179.), pose(179.), pose(-181.)
    # All three A4 positions lie inside the manufacturer range with margin.
    lower, upper = np.rad2deg(load_kuka().position_limits_rad[3])
    assert lower + 5. < -181. < 179. < upper - 5.
    rungs = [[left], [wrapped, unwrapped]]
    assert select_continuous_path(rungs, settings())[1] is unwrapped


def test_continuity_reporting_keeps_gaps_and_single_samples_separate():
    reasons = ("feasible", "feasible", "continuity", "feasible", "clearance", "feasible", "feasible")
    rows = [{"reason": reason, "contact_m": [0., 1., 0.02 * index]}
            for index, reason in enumerate(reasons)]
    report = describe_stroke_runs(rows)
    assert [(run["first_sample"], run["last_sample"]) for run in report["segments"]] == [(1, 2), (4, 4), (6, 7)]
    np.testing.assert_allclose([run["length_m"] for run in report["segments"]], [.02, 0., .02], atol=1e-12)
    assert report["continuity_breaks"] == [{"sample": 3, "contact_m": [0., 1., .04]}]


def test_wall_at_four_metres_has_no_feasible_samples():
    cfg = dict(settings(), wall_y_m=4.0)
    cases = [check_stroke((cfg, samples, 42)) for samples in samples_by_stroke(cfg)]
    rows = [row for case in cases for row in case["rows"]]
    assert len(rows) == 544
    assert all(row["reason"] == "no_ik_solution" and row["solution"] is None for row in rows)


def test_report_accounts_for_all_samples_and_validates_released_pose_errors():
    report = json.loads((ROOT / "docs/data/v1_1/roller_check.json").read_text(encoding="utf-8"))
    cfg = load_config(ROOT / "configs/cell.yaml")
    assert report["config"] == cfg
    default = report["default"]
    bracket_series = {case["tool_bracket_offset_m"] for case in report["sensitivity"]
                      if case["wall_distance_m"] == default["wall_distance_m"]
                      and case["tool_length_m"] == default["tool_length_m"]}
    assert bracket_series == set(cfg["sensitivity_tool_bracket_offsets_m"]["value"])
    for case in report["sensitivity"]:
        assert sum(case["reasons"].values()) == case["sample_count"]
        assert case["feasible_share"] == case["feasible_samples"] / case["sample_count"]
        assert case["worst_position_error_m"] < 1e-6
        assert case["worst_orientation_error_rad"] < 1e-6
        assert sum(case["clearance_failures_by_body"].values()) == case["reasons"].get("clearance", 0)
        if case["feasible_samples"]:
            assert case["minimum_accepted_clearance_m"] >= cfg["clearance_margin_m"]["value"]
            assert case["peak_velocity_fraction"] <= cfg["velocity_margin"]["value"]
    lower, upper = np.rad2deg(load_kuka().position_limits_rad).T
    joint_margin = cfg["joint_margin_deg"]["value"]
    assert len(report["sensitivity"]) == 25
    assert sum(case["roller_speed_m_s"] == default["roller_speed_m_s"] for case in report["sensitivity"]) == 21
    for case in report["sensitivity"]:
        assert case["uninterrupted_segment_count"] == len(case["segment_lengths_m"])
        assert case["total_sampled_segment_length_m"] == fsum(case["segment_lengths_m"])
        longest = case["longest_segments_by_stroke"]
        assert len(longest) == 4
        assert sum(run["segment_count"] for run in longest) == case["uninterrupted_segment_count"]
        assert fsum(run["length_m"] for run in longest) == case["longest_sampled_stroke_length_sum_m"]
        for run in longest:
            if run["z_range_m"] is None:
                assert run["segment_count"] == 0
                assert run["length_m"] == 0
            else:
                z_low, z_high = run["z_range_m"]
                assert run["segment_count"] > 0
                np.testing.assert_allclose(run["length_m"], z_high - z_low, atol=1e-12, rtol=0)
        if case["feasible_samples"]:
            assert case["minimum_accepted_joint_limit_margin_deg"] >= joint_margin - 1e-10
    for stroke in report["default"]["strokes"]:
        assert sum(segment["sample_count"] for segment in stroke["segments"]) == stroke["feasible_samples"]
        assert describe_stroke_runs(stroke["rows"]) == {
            key: stroke[key] for key in ("segments", "continuity_breaks")
        }
        for row in stroke["rows"]:
            solution = row["solution"] or row["diagnostic_candidate"]
            if solution:
                assert row["seed_solves"] >= cfg["minimum_seed_count"]["value"]
                assert solution["position_error_m"] < 1e-6
                assert solution["orientation_error_rad"] < 1e-6
                gaps = solution["clearance_by_body_m"]
                assert gaps["roller"]["wall_gap_m"] is None
                assert len(gaps) == 9
                assert set(gaps["tool_bracket"]) == {"wall_gap_m", "floor_gap_m"}
                closest = solution["closest_clearance"]
                expected_gap = min(g for body in gaps.values() for g in body.values() if g is not None)
                assert closest["gap_m"] == expected_gap
                assert gaps[closest["body"]][closest["plane"] + "_gap_m"] == expected_gap
            assert (row["solution"] is not None) == (row["reason"] == "feasible")
            if row["solution"]:
                angles = row["solution"]["joints_kuka_deg"]
                assert min(row["solution"]["wall_gap_m"], row["solution"]["floor_gap_m"]) >= cfg["clearance_margin_m"]["value"]
                assert np.all(angles >= lower + joint_margin - 1e-10)
                assert np.all(angles <= upper - joint_margin + 1e-10)


def test_reviewed_break_archive_and_downloads_match_report():
    data = ROOT / "docs/data/v1_1"
    report = json.loads((data / "roller_check.json").read_text(encoding="utf-8"))
    archive = json.loads((data / "reviewed_continuity.json").read_text(encoding="utf-8"))
    assert report["reviewed_continuity"] == archive
    assert archive["source_commit"].startswith("33d3ae8")
    assert [[point["sample"] for point in stroke["continuity_breaks"]] for stroke in archive["strokes"]] == [
        [8, 18], [124, 129, 133], [5, 9, 14], [125, 133],
    ]
    with (data / "continuity_breaks.csv").open(newline="", encoding="utf-8") as stream:
        breaks = list(csv.DictReader(stream))
    archived_breaks = [row for row in breaks if row["study"] == "reviewed_33d3ae8"]
    assert len(archived_breaks) == 10
    assert len(breaks) - 10 == report["default"]["reasons"].get("continuity", 0)
    with (data / "stroke_segments.csv").open(newline="", encoding="utf-8") as stream:
        lengths = [float(row["length_m"]) for row in csv.DictReader(stream) if row["study"] == "revised_bracket"]
    np.testing.assert_allclose(lengths, report["default"]["segment_lengths_m"], atol=1e-9)


def test_sweep_distances_longest_runs_and_csv_match_report():
    data = ROOT / "docs/data/v1_1"
    report = json.loads((data / "roller_check.json").read_text(encoding="utf-8"))
    sweep = base_distance_cases(report)
    assert [case["wall_distance_m"] for case in sweep] == [i / 100 for i in range(80, 161, 5)]
    qualifying = [case["wall_distance_m"] for case in sweep
                  if case["feasible_samples"] == case["sample_count"]
                  and all(run["segment_count"] == 1 for run in case["longest_segments_by_stroke"])]
    assert [d for group in complete_distance_groups(report) for d in group] == qualifying
    default = report["default"]
    for stroke, longest in zip(default["strokes"], default["longest_segments_by_stroke"], strict=True):
        np.testing.assert_allclose(longest["length_m"], max(segment["length_m"] for segment in stroke["segments"]),
                                   atol=1e-12, rtol=0)
    with (data / "sensitivity.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == len(report["sensitivity"])
    for row, case in zip(rows, report["sensitivity"], strict=True):
        for field in ("wall_distance_m", "feasible_share", "longest_sampled_stroke_length_sum_m", "roller_speed_m_s",
                      "peak_velocity_fraction", "minimum_abs_a5_deg", "largest_joint_step_deg", "steps_over_reference"):
            assert float(row[field]) == case[field]
        assert int(row["uninterrupted_segment_count"]) == case["uninterrupted_segment_count"]
        for index, run in enumerate(case["longest_segments_by_stroke"], start=1):
            assert float(row[f"stroke_{index}_x_m"]) == run["x_m"]
            assert float(row[f"stroke_{index}_longest_length_m"]) == run["length_m"]
            z_low, z_high = (row[f"stroke_{index}_z_low_m"], row[f"stroke_{index}_z_high_m"])
            assert (None if not z_low and not z_high else [float(z_low), float(z_high)]) == run["z_range_m"]


def _block(text, markers):
    start, end = markers
    return text.split(start, 1)[1].split(end, 1)[0].strip()


def test_public_result_claims_match_generated_reports_and_keep_contribution_section():
    report = json.loads((ROOT / "docs/data/v1_1/roller_check.json").read_text(encoding="utf-8"))
    archived = json.loads((ROOT / "docs/data/baseline_v1.json").read_text(encoding="utf-8"))
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    page = (ROOT / "docs/index.html").read_text(encoding="utf-8")
    status = (ROOT / "docs/v1_1_status.md").read_text(encoding="utf-8")
    assert _block(status, STATUS_GATE_MARKERS) == render_status_gates(report)
    assert _block(status, STATUS_SENSITIVITY_MARKERS) == render_status_sensitivity(report)
    assert _block(status, STATUS_CONTINUITY_MARKERS) == render_status_continuity(report)
    for document in (readme, page):
        for limitation in ("Swept motion", "self-collision", "complete KUKA link meshes",
                           "dynamics", "physical roller contact force"):
            assert limitation in document
    summary = render_summary(report)
    assert _block(readme, SUMMARY_MARKERS) == summary
    assert "%" not in summary.split("\n\n")[0]
    assert _block(readme, WALL_CAPTION_MARKERS) == wall_caption(report)
    assert _block(page, WALL_CAPTION_MARKERS) == html.escape(wall_caption(report))
    assert _block(readme, ROLLER_MARKERS) == render_results(report)
    assert _block(page, SUMMARY_MARKERS) == render_summary(report, html=True)
    assert _block(page, ROLLER_MARKERS) == render_results(report, html=True)
    assert _block(page, BASELINE_MARKERS) == html.escape(baseline_caption(archived))
    assert readme.splitlines().count("### My contribution") == 1
    contribution = readme.split("### My contribution\n\n", 1)[1].split("\n## ", 1)[0].strip()
    assert contribution == """I developed the original robotic wall-painting project during my MSc in Mechatronics Engineering at the University of Rome Tor Vergata in 2024.

My work focused on robot kinematics, workspace analysis, trajectory planning, mathematical modelling, and simulation. I subsequently extended the project through KUKA model verification, constrained inverse kinematics, geometric clearance analysis, velocity-constrained path planning, and systematic feasibility studies.

This repository represents the evolution of my original engineering work into a reproducible, technically documented, open-source robotics project."""
    assert "Longest sampled stroke length (summed)" in readme
    assert "interval-average rates" in readme and "interval-average rates" in page


def test_velocity_budget_depends_on_joint_speed_and_spacing_without_a_step_gate():
    cfg = settings()
    assert cfg["velocity_margin"] == .8 and cfg["roller_speed_m_s"] == .25
    assert cfg["sample_spacing_m"] == .02 and cfg["diagnostic_joint_step_deg"] == 5
    limits = np.array([j.velocity_rad_s for j in load_kuka().joints])
    np.testing.assert_allclose(velocity_fractions(np.deg2rad(np.full(6, -12.)), cfg),
                               np.deg2rad(12.) / .08 / limits, atol=1e-14, rtol=0)

    def accepted(joint, degrees, **overrides):
        q = np.zeros(6)
        q[joint] = np.deg2rad(degrees)
        rungs = [[SimpleNamespace(joints=pose)] for pose in (np.zeros(6), q)]
        return 1 in select_continuous_path(rungs, dict(cfg, **overrides))

    assert not accepted(0, 12.)  # 150 deg/s is above 80% of A1's limit.
    assert accepted(3, 12.)  # Same interval on the faster wrist axis.
    assert accepted(0, 12., roller_speed_m_s=.15)
    assert accepted(0, 12., sample_spacing_m=.04)
    assert not accepted(0, 4., roller_speed_m_s=1.)
    assert accepted(3, 12., diagnostic_joint_step_deg=1.)
    for axis, limit in enumerate(limits):
        boundary = np.rad2deg(limit * cfg["velocity_margin"] * .08)
        assert accepted(axis, boundary - 1e-6)
        assert not accepted(axis, boundary + 1e-6)


def test_summary_separates_isolated_distances_ranges_and_partial_strokes():
    def case(d, full):
        return dict(wall_distance_m=d, tool_length_m=.3, tool_bracket_offset_m=.1, roller_speed_m_s=.25,
                    feasible_samples=544 if full else 543, sample_count=544,
                    longest_segments_by_stroke=[{"segment_count": 1}] * 4)

    report = {"default": case(1., False), "sensitivity": [case(1.15, False), case(1.2, True), case(1.25, False)]}
    assert complete_distance_groups(report) == [[1.2]]
    assert "isolated" in distance_summary(report)
    report["sensitivity"].extend([case(1.3, True), case(1.35, True)])
    assert complete_distance_groups(report) == [[1.2], [1.3, 1.35]]
    assert "1.20 m, 1.30–1.35 m" in distance_summary(report)
    report["sensitivity"] = [case(1.15, False)]
    assert "no tested" in distance_summary(report)


def test_speed_study_uses_longest_total_then_velocity_headroom():
    report = json.loads((ROOT / "docs/data/v1_1/roller_check.json").read_text(encoding="utf-8"))
    best = min(base_distance_cases(report), key=lambda c: (
        -c["longest_sampled_stroke_length_sum_m"], c["peak_velocity_fraction"], c["wall_distance_m"]
    ))
    assert report["best_wall_distance_m"] == best["wall_distance_m"]
    assert [(c["wall_distance_m"], c["roller_speed_m_s"]) for c in speed_cases(report)] == [
        (d, speed) for d in sorted({1., best["wall_distance_m"]}) for speed in (.15, .25, .40)
    ]
    assert any(case["largest_joint_step_deg"] > settings()["diagnostic_joint_step_deg"]
               for case in report["sensitivity"])
    assert "wrist" in render_summary(report) and "singularity" in render_summary(report)


def test_velocity_csv_and_peak_locations_for_every_case():
    folder = ROOT / "docs/data/v1_1"
    report = json.loads((folder / "roller_check.json").read_text(encoding="utf-8"))
    limits = [joint.velocity_rad_s for joint in load_kuka().joints]
    assert report["velocity_limits_rad_s"] == limits
    with (folder / "stroke_velocities.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == len(report["sensitivity"]) * 4 * 6
    records = iter(rows)
    for case in report["sensitivity"]:
        peaks = []
        samples = samples_by_stroke(dict(settings(), wall_y_m=case["wall_distance_m"]))
        for index, (diag, path) in enumerate(zip(case["velocity_by_stroke"], samples, strict=True), 1):
            assert diag["x_m"] == path[0, 0]
            assert diag["minimum_abs_a5_z_m"] == path[diag["minimum_abs_a5_sample"] - 1, 2]
            for joint, limit in enumerate(limits, 1):
                row = next(records)
                for key in ("wall_distance_m", "tool_length_m", "tool_bracket_offset_m", "roller_speed_m_s"):
                    assert float(row[key]) == case[key]
                for key in ("x_m", "minimum_abs_a5_deg", "minimum_abs_a5_sample", "minimum_abs_a5_z_m"):
                    assert float(row[key]) == diag[key]
                assert int(row["stroke"]) == index and row["joint"] == f"A{joint}"
                assert float(row["limit_rad_s"]) == limit
                peak = diag["peak_velocity_by_joint"][row["joint"]]
                assert float(row["peak_velocity_fraction"]) == peak["fraction"]
                peaks.append(peak["fraction"])
                assert peak["to_sample"] == peak["from_sample"] + 1
                for end in ("from", "to"):
                    assert float(row[end + "_z_m"]) == peak[end + "_z_m"]
                    assert int(row[end + "_sample"]) == peak[end + "_sample"]
                    assert peak[end + "_z_m"] == path[peak[end + "_sample"] - 1, 2]
        assert case["peak_velocity_fraction"] == max(peaks)
        assert case["minimum_abs_a5_deg"] == min(d["minimum_abs_a5_deg"] for d in case["velocity_by_stroke"])


def test_default_peak_fractions_recomputed_from_exported_kuka_positions():
    report = json.loads((ROOT / "docs/data/v1_1/roller_check.json").read_text(encoding="utf-8"))
    default = report["default"]
    limits = np.rad2deg(report["velocity_limits_rad_s"])
    for stroke, diag in zip(default["strokes"], default["velocity_by_stroke"], strict=True):
        assert all(stroke[key] == value for key, value in diag.items())
        angles = {i: row["solution"]["joints_kuka_deg"] for i, row in enumerate(stroke["rows"], 1)
                  if row["solution"]}
        assert abs(angles[diag["minimum_abs_a5_sample"]][4]) == min(abs(q[4]) for q in angles.values())
        starts = [i for i in angles if i + 1 in angles]
        delta = np.array([np.subtract(angles[i + 1], angles[i]) for i in starts])
        steps = np.abs(delta)
        rates = steps * default["roller_speed_m_s"] / settings()["sample_spacing_m"] / limits
        assert np.all(rates <= settings()["velocity_margin"])
        assert diag["steps_over_reference"] == np.count_nonzero(steps.max(axis=1) > settings()["diagnostic_joint_step_deg"])
        for axis in range(6):
            peak = diag["peak_velocity_by_joint"][f"A{axis + 1}"]
            np.testing.assert_allclose(peak["fraction"], rates[:, axis].max(), atol=1e-12, rtol=0)
            np.testing.assert_allclose(peak["fraction"], rates[starts.index(peak["from_sample"]), axis],
                                       atol=1e-12, rtol=0)


def test_all_released_transitions_respect_stored_kuka_coordinates():
    report = json.loads((ROOT / "docs/data/v1_1/roller_check.json").read_text(encoding="utf-8"))
    audit = report["joint_coordinate_audit"]
    assert audit["reviewed_commit"].startswith("1b7ea08")
    cfg = settings()
    axes = load_kuka().joints
    lower, upper = np.rad2deg([axis.limits_rad for axis in axes]).T
    limits = np.rad2deg([axis.velocity_rad_s for axis in axes])
    assert len(audit["cases"]) == 25
    dimensions = ("wall_distance_m", "tool_length_m", "tool_bracket_offset_m", "roller_speed_m_s")
    for result, case in zip(report["sensitivity"], audit["cases"], strict=True):
        assert all(result[key] == case[key] for key in dimensions)
        peaks = []
        poses = intervals = 0
        for stroke, aggregate in zip(case["strokes"], result["velocity_by_stroke"], strict=True):
            stored = stroke["joints_kuka_deg_by_sample"]
            assert len(stored) == result["sample_count"] // len(case["strokes"])
            samples = [q for q in stored if q is not None]
            raw = np.array([np.subtract(end, start)
                            for start, end in zip(stored[:-1], stored[1:], strict=True)
                            if start is not None and end is not None])
            as_array = np.array(samples)
            assert np.all(as_array >= lower + cfg["joint_margin_deg"] - 1e-10)
            assert np.all(as_array <= upper - cfg["joint_margin_deg"] + 1e-10)
            assert np.all(np.abs(raw) <= 180.)
            rates = np.abs(raw) * case["roller_speed_m_s"] / cfg["sample_spacing_m"] / limits
            assert np.all(rates <= cfg["velocity_margin"])
            measured = stroke["stored_coordinate_audit"]
            assert not (measured["wraparound_intervals"] or measured["joint_margin_violations"]
                        or measured["velocity_violations"])
            assert measured["adjacent_intervals"] == len(raw)
            np.testing.assert_allclose(measured["peak_velocity_fraction"], rates.max(), rtol=0, atol=1e-12)
            for i, peak in enumerate(aggregate["peak_velocity_by_joint"].values()):
                np.testing.assert_allclose(peak["fraction"], rates[:, i].max(), rtol=0, atol=1e-12)
                step = np.subtract(stored[peak["to_sample"] - 1], stored[peak["from_sample"] - 1])
                fraction = abs(step[i]) * case["roller_speed_m_s"] / cfg["sample_spacing_m"] / limits[i]
                np.testing.assert_allclose(peak["fraction"], fraction, rtol=0, atol=1e-12)
            peaks.append(rates.max())
            poses += len(samples)
            intervals += len(raw)
        assert poses == result["feasible_samples"]
        assert intervals == poses - result["uninterrupted_segment_count"]
        np.testing.assert_allclose(result["peak_velocity_fraction"], max(peaks), rtol=0, atol=1e-12)

    for stored, stroke in zip(audit["cases"][0]["strokes"], report["default"]["strokes"], strict=True):
        assert stored["joints_kuka_deg_by_sample"] == [
            row["solution"]["joints_kuka_deg"] if row["solution"] else None for row in stroke["rows"]
        ]
