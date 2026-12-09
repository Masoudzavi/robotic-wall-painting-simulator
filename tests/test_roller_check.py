import html
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from wall_painting.check.release_assets import (
    BASELINE_MARKERS,
    ROLLER_MARKERS,
    STATUS_GATE_MARKERS,
    STATUS_SENSITIVITY_MARKERS,
    SUMMARY_MARKERS,
    baseline_caption,
    render_results,
    render_status_gates,
    render_status_sensitivity,
    result_sentence,
)
from wall_painting.check.roller_task import (
    Candidate,
    PlaneClearances,
    capsule_plane_gap,
    check_stroke,
    contact_candidates,
    flange_target,
    load_config,
    plane_clearances,
    samples_by_stroke,
    select_continuous_path,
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


def test_continuity_uses_wrap_aware_steps_and_rejects_jumps():
    before, after, disconnected = [np.deg2rad([a, 0., 0., 0., 0., 0.]) for a in (179., -179., -150.)]
    np.testing.assert_allclose(np.rad2deg(wrapped_joint_delta(after - before)), [2., 0., 0., 0., 0., 0.], atol=1e-10)
    clearance = PlaneClearances({"tool_shaft": (.03, .03)}, np.zeros((2, 3)), np.zeros((2, 3)))
    rungs = [[Candidate(q, (0, 0, 0), 0., 0., 0., clearance)]
             for q in (before, after, disconnected)]
    assert sorted(select_continuous_path(rungs, np.deg2rad(5))) == [0, 1]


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
            assert case["largest_joint_step_deg"] <= cfg["maximum_joint_step_deg"]["value"]
    for stroke in report["default"]["strokes"]:
        for row in stroke["rows"]:
            solution = row["solution"] or row["diagnostic_candidate"]
            if solution:
                assert row["seed_solves"] >= cfg["minimum_seed_count"]["value"]
                assert solution["position_error_m"] < 1e-6
                assert solution["orientation_error_rad"] < 1e-6
                gaps = solution["clearance_by_body_m"]
                assert gaps["roller"]["wall_gap_m"] is None
                assert len(gaps) == 8
                closest = solution["closest_clearance"]
                expected_gap = min(g for body in gaps.values() for g in body.values() if g is not None)
                assert closest["gap_m"] == expected_gap
                assert gaps[closest["body"]][closest["plane"] + "_gap_m"] == expected_gap
            assert (row["solution"] is not None) == (row["reason"] == "feasible")


def _block(text, markers):
    start, end = markers
    return text.split(start, 1)[1].split(end, 1)[0].strip()


def test_public_result_claims_match_generated_reports_and_contribution_is_empty():
    report = json.loads((ROOT / "docs/data/v1_1/roller_check.json").read_text(encoding="utf-8"))
    archived = json.loads((ROOT / "docs/data/baseline_v1.json").read_text(encoding="utf-8"))
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    page = (ROOT / "docs/index.html").read_text(encoding="utf-8")
    status = (ROOT / "docs/v1_1_status.md").read_text(encoding="utf-8")
    assert _block(status, STATUS_GATE_MARKERS) == render_status_gates(report)
    assert _block(status, STATUS_SENSITIVITY_MARKERS) == render_status_sensitivity(report)
    assert _block(readme, SUMMARY_MARKERS) == result_sentence(report)
    assert _block(readme, ROLLER_MARKERS) == render_results(report)
    assert _block(page, SUMMARY_MARKERS) == f'<p class="result">{html.escape(result_sentence(report))}</p>'
    assert _block(page, ROLLER_MARKERS) == render_results(report, html=True)
    assert _block(page, BASELINE_MARKERS) == html.escape(baseline_caption(archived))
    contribution = readme.split("## My contribution", 1)[1].split("\n## ", 1)[0]
    assert contribution.strip() == "<!-- MASOUD: write this section yourself -->"
