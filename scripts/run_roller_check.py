"""Run the sourced roller study and regenerate the release assets."""

from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from itertools import repeat
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from wall_painting.check.roller_task import check_stroke, load_config, samples_by_stroke


def run_cases(config, workers):
    settings = {key: entry["value"] for key, entry in config.items()}
    y, length = settings["wall_y_m"], settings["tool_length_m"]
    bracket = settings["tool_bracket_offset_m"]
    cases = [(y, length, bracket)]
    cases.extend((y, item, bracket) for item in settings["sensitivity_tool_lengths_m"])
    cases.extend((item, length, bracket) for item in settings["sensitivity_wall_distances_m"] if item != y)
    cases.extend((y, length, item) for item in settings["sensitivity_tool_bracket_offsets_m"] if item != bracket)
    settings_by_case = [
        dict(settings, wall_y_m=y_case, tool_length_m=length_case, tool_bracket_offset_m=bracket_case)
        for y_case, length_case, bracket_case in cases
    ]
    task_groups = [
        list(zip(repeat(case), samples_by_stroke(case), repeat(settings["rng_seed"])))
        for case in settings_by_case
    ]
    tasks = [task for group in task_groups for task in group]
    if workers == 1:
        strokes = list(map(check_stroke, tasks))
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            strokes = list(pool.map(check_stroke, tasks))
    reports = []
    cursor = 0
    for (wall, tool, bracket), group in zip(cases, task_groups, strict=True):
        group_strokes = strokes[cursor:cursor + len(group)]
        cursor += len(group)
        reports.append(summarize(wall, tool, bracket, group_strokes))
    primary, *sensitivity = reports
    return {
        "config": config,
        "default": primary,
        "sensitivity": [
            {key: value for key, value in item.items() if key != "strokes"}
            for item in [primary, *sensitivity]
        ],
    }


def summarize(wall_y, tool_length, bracket_offset, strokes):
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
    steps = [stroke["max_joint_step_deg"] for stroke in strokes if stroke["max_joint_step_deg"] is not None]
    return {
        "wall_distance_m": wall_y,
        "tool_length_m": tool_length,
        "tool_bracket_offset_m": bracket_offset,
        "sample_count": len(rows),
        "feasible_samples": counts["feasible"],
        "feasible_share": counts["feasible"] / len(rows),
        "reasons": dict(sorted(counts.items())),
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--from-report", type=Path, help="Reuse a computed report to regenerate its presentation only")
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be at least one")
    config = load_config()
    report = json.loads(args.from_report.read_text(encoding="utf-8")) if args.from_report else run_cases(config, args.workers)
    if report["config"] != config:
        raise ValueError("The study report does not match the current configuration")
    data_dir = Path("docs/data/v1_1")
    media_dir = Path("docs/media/v1_1")
    data_dir.mkdir(parents=True, exist_ok=True)
    media_dir.mkdir(parents=True, exist_ok=True)
    (data_dir / "roller_check.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\n")
    with (data_dir / "sensitivity.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["wall_distance_m", "tool_length_m", "tool_bracket_offset_m", "feasible_samples", "sample_count", "feasible_share"])
        for case in report["sensitivity"]:
            writer.writerow([case["wall_distance_m"], case["tool_length_m"], case["tool_bracket_offset_m"], case["feasible_samples"],
                             case["sample_count"], case["feasible_share"]])
    from wall_painting.check.release_assets import render_figures, update_release_pages
    render_figures(report, media_dir)
    update_release_pages(report)
    metrics = {key: value for key, value in report["default"].items() if key != "strokes"}
    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    main()
