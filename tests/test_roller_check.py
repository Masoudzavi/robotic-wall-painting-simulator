import html
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from wall_painting.check.release_assets import (
    BASELINE_MARKERS,
    ROLLER_MARKERS,
    SUMMARY_MARKERS,
    baseline_caption,
    render_results,
    result_sentence,
)
from wall_painting.check.roller_task import (
    Candidate,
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
    flange = load_kuka().forward(q_kuka)
    axis = flange[:3, 3] + cfg["tool_length_m"] * flange[:3, 2]
    wall_gap, _, points = plane_clearances(kuka_to_legacy(q_kuka), axis, cfg)
    assert np.max(points[:-1, 1]) > cfg["wall_y_m"]
    assert wall_gap < 0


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
    rungs = [[Candidate(q, (0, 0, 0), 0., 0., 0., .03, .03, np.zeros((2, 3)))]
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
    for case in report["sensitivity"]:
        assert sum(case["reasons"].values()) == case["sample_count"]
        assert case["feasible_share"] == case["feasible_samples"] / case["sample_count"]
        assert case["worst_position_error_m"] < 1e-6
        assert case["worst_orientation_error_rad"] < 1e-6
    for stroke in report["default"]["strokes"]:
        for row in stroke["rows"]:
            solution = row["solution"] or row["diagnostic_candidate"]
            if solution:
                assert row["seed_solves"] >= cfg["minimum_seed_count"]["value"]
                assert solution["position_error_m"] < 1e-6
                assert solution["orientation_error_rad"] < 1e-6
            assert (row["solution"] is not None) == (row["reason"] == "feasible")


def _block(text, markers):
    start, end = markers
    return text.split(start, 1)[1].split(end, 1)[0].strip()


def test_public_result_claims_match_generated_reports_and_contribution_is_empty():
    report = json.loads((ROOT / "docs/data/v1_1/roller_check.json").read_text(encoding="utf-8"))
    archived = json.loads((ROOT / "docs/data/baseline_v1.json").read_text(encoding="utf-8"))
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    page = (ROOT / "docs/index.html").read_text(encoding="utf-8")
    assert _block(readme, SUMMARY_MARKERS) == result_sentence(report)
    assert _block(readme, ROLLER_MARKERS) == render_results(report)
    assert _block(page, SUMMARY_MARKERS) == f'<p class="result">{html.escape(result_sentence(report))}</p>'
    assert _block(page, ROLLER_MARKERS) == render_results(report, html=True)
    assert _block(page, BASELINE_MARKERS) == html.escape(baseline_caption(archived))
    contribution = readme.split("## My contribution", 1)[1].split("\n## ", 1)[0]
    assert contribution.strip() == "<!-- MASOUD: write this section yourself -->"
