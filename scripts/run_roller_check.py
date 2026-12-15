"""Run the sourced roller study and regenerate the release assets."""

from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import argparse
import csv
import json
from math import fsum
import subprocess
import sys
from pathlib import Path

import numpy as np

from wall_painting.check.roller_task import (
    audit_stored_coordinates, check_stroke_variants, describe_stroke_runs, joint_velocity_limits, load_config, samples_by_stroke,
)
from wall_painting.model.kuka import load_kuka


DATA_DIR = Path("docs/data/v1_1")
REVIEWED_COMMIT = "33d3ae8faa3d90cb6ae852141b965240ce40d664"
REVIEWED_REPORT = "docs/data/v1_1/roller_check.json"


def run_cases(config, workers):
    settings = {key: entry["value"] for key, entry in config.items()}
    y, length = settings["wall_y_m"], settings["tool_length_m"]
    bracket = settings["tool_bracket_offset_m"]
    cases = [(y, length, bracket)]
    cases.extend((y, item, bracket) for item in settings["sensitivity_tool_lengths_m"])
    cases.extend((item, length, bracket) for item in settings["sensitivity_wall_distances_m"] if item != y)
    cases.extend((y, length, item) for item in settings["sensitivity_tool_bracket_offsets_m"] if item != bracket)
    speed = settings["roller_speed_m_s"]
    cases = [(*case, speed) for case in cases]
    # The best distance is unknown until the nominal sweep finishes. Evaluate
    # alternate speeds on the same IK candidates and retain the two study sites.
    cases.extend((distance, length, bracket, variant)
                 for distance in settings["sensitivity_wall_distances_m"]
                 for variant in settings["sensitivity_roller_speeds_m_s"] if variant != speed)
    settings_by_case = [
        dict(settings, wall_y_m=y_case, tool_length_m=length_case, tool_bracket_offset_m=bracket_case,
             roller_speed_m_s=case_speed)
        for y_case, length_case, bracket_case, case_speed in cases
    ]
    groups = defaultdict(list)
    for index, (case, variant) in enumerate(zip(cases, settings_by_case, strict=True)):
        groups[case[:2]].append((index, variant))
    jobs = []
    for group in groups.values():
        indices, variants = zip(*group, strict=True)
        for stroke in samples_by_stroke(variants[0]):
            jobs.append((indices, (variants, stroke, settings["rng_seed"])))
    tasks = [task for _, task in jobs]
    by_case = [[] for _ in cases]
    stroke_count = len(samples_by_stroke(settings))

    def collect(strokes):
        for (indices, _), variants in zip(jobs, strokes, strict=True):
            for index, stroke in zip(indices, variants, strict=True):
                by_case[index].append(stroke)
                if len(by_case[index]) == stroke_count:
                    wall, tool, setback, rate = cases[index]
                    print(f"Completed wall {wall:.2f} m, tool {tool:.2f} m, setback {setback:.2f} m, speed {rate:.2f} m/s",
                          file=sys.stderr, flush=True)

    if workers == 1:
        collect(map(check_stroke_variants, tasks))
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            collect(pool.map(check_stroke_variants, tasks))
    reports = [
        summarize(*case, group_strokes)
        for case, group_strokes in zip(cases, by_case, strict=True)
    ]
    nominal = [case for case in reports if case["roller_speed_m_s"] == speed]
    sweep = [case for case in nominal if case["tool_length_m"] == length
             and case["tool_bracket_offset_m"] == bracket]
    best = best_distance_case(sweep)
    sites = {y, best["wall_distance_m"]}
    retained = nominal + [case for case in reports if case["roller_speed_m_s"] != speed
                          and case["wall_distance_m"] in sites]
    return {
        "config": config,
        "velocity_limits_rad_s": joint_velocity_limits().tolist(),
        "best_wall_distance_m": best["wall_distance_m"],
        "default": nominal[0],
        "joint_coordinate_audit": coordinate_audit(retained, settings),
        "sensitivity": [
            {key: value for key, value in item.items() if key != "strokes"}
            for item in retained
        ],
    }


def coordinate_audit(cases, settings):
    """Export exact selected coordinates for independent checks in all retained cases."""
    results = []
    for case in cases:
        dimensions = {key: case[key] for key in
                      ("wall_distance_m", "tool_length_m", "tool_bracket_offset_m", "roller_speed_m_s")}
        strokes = []
        for stroke in case["strokes"]:
            positions = [
                row["solution"]["joints_kuka_deg"] if row["solution"] else None
                for row in stroke["rows"]
            ]
            checked = audit_stored_coordinates(positions, dict(settings, **dimensions))
            if checked["joint_margin_violations"] or checked["velocity_violations"]:
                raise ValueError(f"Invalid stored coordinates for {dimensions}, stroke X={stroke['x_m']}")
            strokes.append({
                "x_m": stroke["x_m"],
                "joints_kuka_deg_by_sample": positions,
                "stored_coordinate_audit": checked,
                "reviewed_wrapped_audit": stroke["reviewed_wrapped_audit"],
            })
        results.append({**dimensions, "strokes": strokes})
    return {"reviewed_commit": "1b7ea0830a600aefa36a06ad39a703fb3dc8f846", "cases": results}


def best_distance_case(sweep):
    """Prefer longest runs, then most velocity headroom, then shortest distance."""
    return min(sweep, key=lambda case: (
        -case["longest_sampled_stroke_length_sum_m"],
        case["peak_velocity_fraction"] if case["peak_velocity_fraction"] is not None else float("inf"),
        case["wall_distance_m"],
    ))


def reviewed_continuity() -> dict:
    """Archive the comparison derived directly from the reviewed Git blob."""
    archive = DATA_DIR / "reviewed_continuity.json"
    if archive.is_file():
        return json.loads(archive.read_text(encoding="utf-8"))
    old = json.loads(subprocess.check_output(["git", "show", f"{REVIEWED_COMMIT}:{REVIEWED_REPORT}"]))
    strokes = [{"x_m": stroke["x_m"], **describe_stroke_runs(stroke["rows"])}
               for stroke in old["default"]["strokes"]]
    report = {
        "source_commit": REVIEWED_COMMIT,
        "source_path": REVIEWED_REPORT,
        "feasible_samples": old["default"]["feasible_samples"],
        "sample_count": old["default"]["sample_count"],
        "strokes": strokes,
    }
    write_json(archive, report)
    return report


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8", newline="\n")


def write_continuity_csvs(report):
    sets = [
        ("revised_bracket", report["default"]["strokes"]),
        ("reviewed_33d3ae8", report["reviewed_continuity"]["strokes"]),
    ]
    with (DATA_DIR / "stroke_segments.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["study", "stroke", "segment", "first_sample", "last_sample", "sample_count",
                         "start_x_m", "start_y_m", "start_z_m", "end_x_m", "end_y_m", "end_z_m", "length_m"])
        for label, strokes in sets:
            for stroke_number, stroke in enumerate(strokes, start=1):
                for segment_number, run in enumerate(stroke["segments"], start=1):
                    writer.writerow([label, stroke_number, segment_number, run["first_sample"],
                                     run["last_sample"], run["sample_count"],
                                     *(f"{value:.6f}" for value in run["start_contact_m"]),
                                     *(f"{value:.6f}" for value in run["end_contact_m"]),
                                     f"{run['length_m']:.6f}"])
    with (DATA_DIR / "continuity_breaks.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["study", "stroke", "sample", "x_m", "y_m", "z_m"])
        for label, strokes in sets:
            for stroke_number, stroke in enumerate(strokes, start=1):
                for item in stroke["continuity_breaks"]:
                    writer.writerow([label, stroke_number, item["sample"],
                                     *(f"{value:.6f}" for value in item["contact_m"])])


def longest_run(stroke):
    """Report one sampled continuous run, choosing the lower Z range on ties."""
    def key(segment):
        endpoints = segment["start_contact_m"][2], segment["end_contact_m"][2]
        return segment["sample_count"], -min(endpoints)

    run = max(stroke["segments"], key=key, default=None)
    bounds = None if run is None else sorted((run["start_contact_m"][2], run["end_contact_m"][2]))
    return {
        "x_m": stroke["x_m"],
        "segment_count": len(stroke["segments"]),
        "length_m": 0.0 if run is None else run["length_m"],
        "z_range_m": bounds,
    }


def summarize(wall_y, tool_length, bracket_offset, speed, strokes):
    rows = [row for stroke in strokes for row in stroke["rows"]]
    counts = Counter(row["reason"] for row in rows)
    accepted = [row["solution"] for row in rows if row["solution"]]
    rejected = [row["diagnostic_candidate"] for row in rows if row["diagnostic_candidate"]]
    all_poses = accepted + rejected
    limiting_bodies = Counter(
        row["diagnostic_candidate"]["closest_clearance"]["body"]
        for row in rows
        if row["reason"] == "clearance"
    )
    lower, upper = np.rad2deg(load_kuka().position_limits_rad).T
    segment_lengths = [segment["length_m"] for stroke in strokes for segment in stroke["segments"]]
    longest_by_stroke = [longest_run(stroke) for stroke in strokes]
    accepted_joint_margins = [
        float(np.min(np.minimum(pose["joints_kuka_deg"] - lower, upper - pose["joints_kuka_deg"])))
        for pose in accepted
    ]
    steps = [stroke["max_joint_step_deg"] for stroke in strokes if stroke["max_joint_step_deg"] is not None]
    return {
        "wall_distance_m": wall_y,
        "roller_speed_m_s": speed,
        "velocity_by_stroke": [
            {key: stroke[key] for key in ("x_m", "minimum_abs_a5_deg", "minimum_abs_a5_sample",
                                          "minimum_abs_a5_z_m", "peak_velocity_by_joint",
                                          "steps_over_reference", "max_joint_step_deg")}
            for stroke in strokes
        ],
        "peak_velocity_fraction": max(
            (peak["fraction"] for stroke in strokes
             for peak in stroke["peak_velocity_by_joint"].values() if peak is not None), default=None
        ),
        "steps_over_reference": sum(stroke["steps_over_reference"] for stroke in strokes),
        "tool_length_m": tool_length,
        "tool_bracket_offset_m": bracket_offset,
        "sample_count": len(rows),
        "feasible_samples": counts["feasible"],
        "feasible_share": counts["feasible"] / len(rows),
        "reasons": dict(sorted(counts.items())),
        "uninterrupted_segment_count": len(segment_lengths),
        "segment_lengths_m": segment_lengths,
        "total_sampled_segment_length_m": fsum(segment_lengths),
        "longest_segments_by_stroke": longest_by_stroke,
        "longest_sampled_stroke_length_sum_m": fsum(run["length_m"] for run in longest_by_stroke),
        "minimum_accepted_joint_limit_margin_deg": min(accepted_joint_margins, default=None),
        "clearance_failures_by_body": dict(sorted(limiting_bodies.items())),
        "seed_solves": sum(row["seed_solves"] for row in rows),
        "worst_orientation_error_rad": max((row["orientation_error_rad"] for row in all_poses), default=None),
        "worst_position_error_m": max((row["position_error_m"] for row in all_poses), default=None),
        "minimum_accepted_clearance_m": min((min(row["wall_gap_m"], row["floor_gap_m"]) for row in accepted), default=None),
        "best_rejected_clearance_m": max((min(row["wall_gap_m"], row["floor_gap_m"]) for row in rejected), default=None),
        "largest_joint_step_deg": max(steps, default=None),
        "branch_changes": sum(stroke["branch_changes"] or 0 for stroke in strokes) if accepted else None,
        "minimum_abs_a5_deg": min((abs(row["joints_kuka_deg"][4]) for row in accepted), default=None),
        "strokes": strokes,
    }


def write_velocity_csv(report):
    """One row per case, stroke and joint. Blank fields mean no accepted interval."""
    with (DATA_DIR / "stroke_velocities.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        dimensions = ("wall_distance_m", "tool_length_m", "tool_bracket_offset_m", "roller_speed_m_s")
        wrist = ("x_m", "minimum_abs_a5_deg", "minimum_abs_a5_sample", "minimum_abs_a5_z_m")
        interval = ("fraction", "from_sample", "to_sample", "from_z_m", "to_z_m")
        writer.writerow([*dimensions, "stroke", *wrist, "joint", "limit_rad_s",
                         "peak_velocity_fraction", *interval[1:]])
        for case in report["sensitivity"]:
            for index, stroke in enumerate(case["velocity_by_stroke"], 1):
                for axis, limit in enumerate(report["velocity_limits_rad_s"], 1):
                    name = f"A{axis}"
                    peak = stroke["peak_velocity_by_joint"][name] or {}
                    writer.writerow([*(case[key] for key in dimensions), index,
                                     *(stroke[key] for key in wrist), name, limit,
                                     *(peak.get(key) for key in interval)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--from-report", type=Path, help="Reuse a computed report to regenerate its presentation only")
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be at least one")
    config = load_config()
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    archived = reviewed_continuity()
    report = json.loads(args.from_report.read_text(encoding="utf-8")) if args.from_report else run_cases(config, args.workers)
    if report["config"] != config or report["velocity_limits_rad_s"] != joint_velocity_limits().tolist():
        raise ValueError("The study report does not match the current configuration")
    if "joint_coordinate_audit" not in report:
        raise ValueError("The input report predates the stored-coordinate audit. Rerun the sweep.")
    # Normalize derived totals when rendering a retained report from another Python version.
    if args.from_report:
        for case in (report["default"], *report["sensitivity"]):
            # Intermediate audit reports from before the public metric rename use the old key.
            case.pop("continuous_paintable_length_m", None)
            case["total_sampled_segment_length_m"] = fsum(case["segment_lengths_m"])
            case["longest_sampled_stroke_length_sum_m"] = fsum(run["length_m"] for run in case["longest_segments_by_stroke"])
    report["reviewed_continuity"] = archived
    media_dir = Path("docs/media/v1_1")
    media_dir.mkdir(parents=True, exist_ok=True)
    write_json(DATA_DIR / "roller_check.json", report)
    write_continuity_csvs(report)
    write_velocity_csv(report)
    with (DATA_DIR / "sensitivity.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        fields = ["wall_distance_m", "tool_length_m", "tool_bracket_offset_m", "roller_speed_m_s",
                  "peak_velocity_fraction", "minimum_abs_a5_deg", "largest_joint_step_deg",
                  "steps_over_reference", "feasible_samples",
                  "sample_count", "feasible_share", "uninterrupted_segment_count",
                  "total_sampled_segment_length_m", "longest_sampled_stroke_length_sum_m"]
        stroke_count = len(report["default"]["longest_segments_by_stroke"])
        per_stroke = ("x_m", "longest_length_m", "z_low_m", "z_high_m")
        writer.writerow([*fields, *(f"stroke_{index}_{field}" for index in range(1, stroke_count + 1)
                                    for field in per_stroke)])
        for case in report["sensitivity"]:
            values = [value for run in case["longest_segments_by_stroke"]
                      for value in (run["x_m"], run["length_m"], *(run["z_range_m"] or (None, None)))]
            writer.writerow([*(case[key] for key in fields), *values])
    from wall_painting.check.release_assets import render_figures, update_release_pages
    render_figures(report, media_dir)
    update_release_pages(report)
    metrics = {key: value for key, value in report["default"].items()
               if key not in {"strokes", "velocity_by_stroke"}}
    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    main()
