"""Generate and validate the B2 figures and public results from the report."""

from html import escape
from itertools import groupby
import json
from math import fsum
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np
from PIL import Image

from ..model.kuka import load_kuka


COLORS = {
    "feasible": "#267358", "no_ik_solution": "#5c6e8d",
    "joint_limit": "#805b9b", "clearance": "#ae3b49", "continuity": "#ac6319",
}
LABELS = {
    "feasible": "Feasible", "no_ik_solution": "No IK solution",
    "joint_limit": "Joint limit", "clearance": "Clearance", "continuity": "Continuity",
}
ROLLER_MARKERS = ("<!-- BEGIN ROLLER RESULTS -->", "<!-- END ROLLER RESULTS -->")
SUMMARY_MARKERS = ("<!-- BEGIN ROLLER SUMMARY -->", "<!-- END ROLLER SUMMARY -->")
WALL_CAPTION_MARKERS = ("<!-- BEGIN WALL CAPTION -->", "<!-- END WALL CAPTION -->")
BASELINE_MARKERS = ("<!-- BEGIN V1 CAPTION -->", "<!-- END V1 CAPTION -->")
STATUS_GATE_MARKERS = ("<!-- BEGIN B2 GATES -->", "<!-- END B2 GATES -->")
STATUS_SENSITIVITY_MARKERS = ("<!-- BEGIN B2 CASES -->", "<!-- END B2 CASES -->")
STATUS_CONTINUITY_MARKERS = ("<!-- BEGIN B2 CONTINUITY -->", "<!-- END B2 CONTINUITY -->")
SENSITIVITY_HEADERS = ("Wall distance", "Tool length", "Shaft setback", "Feasible share",
                       "Segments", "Longest sampled stroke length (summed)")


def base_distance_cases(report):
    """Select the cases varying only the base-to-wall distance."""
    default = report["default"]
    return sorted(
        (case for case in report["sensitivity"]
         if case["tool_length_m"] == default["tool_length_m"]
         and case["tool_bracket_offset_m"] == default["tool_bracket_offset_m"]
         and case["roller_speed_m_s"] == default["roller_speed_m_s"]),
        key=lambda case: case["wall_distance_m"],
    )


def complete_distance_groups(report):
    """Group adjacent successful grid points without interpolating across gaps."""
    def complete(case):
        return (case["feasible_samples"] == case["sample_count"]
                and all(run["segment_count"] == 1 for run in case["longest_segments_by_stroke"]))

    return [[case["wall_distance_m"] for case in group]
            for passed, group in groupby(base_distance_cases(report), key=complete) if passed]


def distance_summary(report):
    groups = complete_distance_groups(report)
    speed = report["default"]["roller_speed_m_s"]
    distances = [f"{g[0]:.2f} m" if len(g) == 1 else f"{g[0]:.2f}–{g[-1]:.2f} m" for g in groups]
    if not groups:
        return f"At {speed:.2f} m/s, no tested base distance gives four uninterrupted full strokes."
    where = ", ".join(distances)
    if all(len(g) == 1 for g in groups):
        return (f"At {speed:.2f} m/s, all four strokes are uninterrupted only at isolated points "
                f"in the sweep ({where}). These samples do not establish a distance threshold.")
    return (f"At a roller speed of {speed:.2f} m/s, all four strokes passed at every sampled height "
            f"at {sum(map(len, groups))} tested base distances ({where}).")


def _blocked_band(stroke):
    """Find the largest consecutive band blocked by joint limits or clearance."""
    ordered = sorted(stroke["rows"], key=lambda row: row["contact_m"][2])
    blocked = lambda row: row["reason"] in ("joint_limit", "clearance")
    bands = [list(group) for rejected, group in groupby(ordered, key=blocked) if rejected]
    if not bands:
        return None
    band = max(bands, key=len)
    return band[0]["contact_m"][2], band[-1]["contact_m"][2]


def _range_text(bounds):
    return "None" if bounds is None else f"{bounds[0]:.2f}–{bounds[1]:.2f} m"


def result_sentence(report):
    result, config = report["default"], report["config"]
    lengths = result["longest_segments_by_stroke"]
    ranges = [run["z_range_m"] for run in lengths]
    if all(ranges):
        lo, hi = max(bounds[0] for bounds in ranges), min(bounds[1] for bounds in ranges)
        common = (
            f"all four strokes share an uninterrupted sampled run from z = {lo:.2f} to {hi:.2f} m. "
            if lo <= hi else "the longest sampled runs have no common height interval. "
        )
    else:
        common = "at least one stroke has no accepted sampled run. "
    intro = f"At the 2024 base distance of {result['wall_distance_m']:.2f} m, " + common
    bands = [_blocked_band(stroke) for stroke in result["strokes"]]
    if len(bands) == 4 and all(bands) and bands[0] == bands[-1] and bands[1] == bands[2]:
        intro += (
            f"Bracket clearance and joint limits block z = {_range_text(bands[1])} on the inner strokes "
            f"and {_range_text(bands[0])} on the outer strokes. "
            "Below these bands, accepted targets form short, disconnected sampled runs."
        )
    else:
        detail = ", ".join(f"stroke {i}: {_range_text(bounds)}" for i, bounds in enumerate(bands, 1))
        intro += f"The blocked height bands from clearance and joint limits are {detail}."

    sweep = distance_summary(report)
    distances = base_distance_cases(report)
    spacing = distances[1]["wall_distance_m"] - distances[0]["wall_distance_m"]
    assumptions = (
        f"The sweep tested {len(distances)} base distances at {spacing:.2f} m intervals using capsule links, "
        f"an assumed {result['tool_length_m']:.2f} m tool and an assumed "
        f"{config['tool_bracket_cross_section_m']['value'] * 1000:g} mm square bracket."
    )
    wrist = (
        "The inner strokes pass in front of the robot, where |A5| approaches zero (a wrist singularity) "
        "and the need for faster wrist rotation can limit continuity at larger base distances."
    )
    secondary = (
        f"At {result['wall_distance_m']:.2f} m, {result['feasible_samples']} of {result['sample_count']} "
        f"targets passed ({result['feasible_share']:.1%}) across {result['uninterrupted_segment_count']} "
        "separate sampled segments."
    )
    return "\n\n".join((sweep, assumptions, intro + " " + secondary, wrist))


def render_summary(report, *, html=False):
    summary = result_sentence(report)
    if not html:
        return summary
    headline, *details = summary.split("\n\n")
    return "\n".join([f'<p class="result">{escape(headline)}</p>',
                      *(f"<p>{escape(paragraph)}</p>" for paragraph in details)])


def wall_caption(report):
    result = report["default"]
    starts = [run["z_range_m"][0] for run in result["longest_segments_by_stroke"] if run["z_range_m"]]
    if not starts:
        return "Wall samples classified by their limiting gate. The default case has no accepted run."
    return (
        f"Wall samples at the {result['wall_distance_m']:.2f} m base distance. "
        f"The longest runs start at z = {min(starts):.2f}–{max(starts):.2f} m. "
        "The low accepted pieces are separated from the upper runs by clearance and joint-limit failures."
    )


def baseline_caption(baseline):
    return (
        f"v1 result: in {baseline['samples_through_wall']} of {baseline['sample_count']} samples the "
        f"wrist crosses the wall plane (worst {baseline['worst_wall_penetration_m']:.2f} m), and no sample "
        "holds the tool within 30° of the wall normal. Measured in docs/data/baseline_v1.json. "
        "Kept as the starting point for v2."
    )


def _value(value, format_spec, suffix):
    return "Unavailable" if value is None else f"{value:{format_spec}}{suffix}"


def result_rows(report):
    result, config = report["default"], report["config"]
    orientation = config["orientation_tolerance_rad"]["value"]
    clearance = config["clearance_margin_m"]["value"]
    step = config["diagnostic_joint_step_deg"]["value"]
    return [
        ("Longest sampled stroke length (summed)", f"{result['longest_sampled_stroke_length_sum_m']:.2f} m", "Sum of the longest sampled run per stroke"),
        ("Feasible share", f"{result['feasible_share']:.1%}", "All per-sample gates"),
        ("Worst orientation error at a computed IK pose",
         _value(result["worst_orientation_error_rad"], ".2e", " rad"), f"≤ {orientation:g} rad"),
        ("Minimum clearance among accepted samples",
         _value(result["minimum_accepted_clearance_m"], ".3f", " m"), f"≥ {clearance:.2f} m"),
        ("Peak interval-average joint velocity fraction", _value(result["peak_velocity_fraction"], ".1%", ""),
         f"≤ {config['velocity_margin']['value']:.0%} of each joint’s rated speed"),
        ("Largest stored joint step", _value(result["largest_joint_step_deg"], ".2f", "°"),
         f"Diagnostic only. {result['steps_over_reference']} intervals exceed {step:g}°"),
        ("Uninterrupted sampled stroke segments", str(result["uninterrupted_segment_count"]), "Resets at every gap and stroke boundary"),
        ("Branch changes", _value(result["branch_changes"], "d", ""), "Within velocity-checked segments"),
        ("Minimum |A5|", _value(result["minimum_abs_a5_deg"], ".2f", "°"), "Reported as a diagnostic"),
    ]


def _result_note(report):
    result, config = report["default"], report["config"]
    gap = (config["roller_radius_m"]["value"] + result["tool_bracket_offset_m"]
           - config["tool_radius_m"]["value"])
    section = config["tool_bracket_cross_section_m"]["value"]
    return (
        f"At nominal contact, the shaft capsule alone has {gap * 1000:g} mm of wall clearance. "
        f"An assumed {section * 1000:g} mm square bracket fills the space from the shaft endpoint "
        "to the roller axis and is checked against both planes. The separate roller cylinder "
        "is checked against the floor and allowed to touch the wall."
    )



def _offset_note(report):
    default = report["default"]
    cases = [case for case in report["sensitivity"]
             if case["wall_distance_m"] == default["wall_distance_m"]
             and case["tool_length_m"] == default["tool_length_m"]
             and case["roller_speed_m_s"] == default["roller_speed_m_s"]]
    metrics = {(case["feasible_samples"], case["longest_sampled_stroke_length_sum_m"]) for case in cases}
    if len(cases) > 1 and len(metrics) == 1:
        return ("The tested bracket offsets give the same accepted share and summed longest sampled stroke length "
                "because the binding bracket end stays at the roller axis as the shaft setback changes.")
    return "Changing the shaft setback keeps the bracket's roller-axis endpoint fixed."


def _case_dimensions(case):
    return tuple(f"{case[key]:.2f} m" for key in
                 ("wall_distance_m", "tool_length_m", "tool_bracket_offset_m"))


def render_status_gates(report):
    result = report["default"]
    config = report["config"]
    counts = result["reasons"]
    audit_cases = report["joint_coordinate_audit"]["cases"]
    audited = [stroke["stored_coordinate_audit"] for case in audit_cases for stroke in case["strokes"]]
    history = [stroke["reviewed_wrapped_audit"] for case in audit_cases for stroke in case["strokes"]]
    audited_intervals = sum(item["adjacent_intervals"] for item in audited)
    prior_hidden = sum(len(item["wraparound_intervals"]) for item in history)
    physical_passes = all(not (item["wraparound_intervals"] or item["joint_margin_violations"]
                              or item["velocity_violations"]) for item in audited)
    pose_passes = (
        (result["worst_position_error_m"] is None
         or result["worst_position_error_m"] <= config["position_tolerance_m"]["value"])
        and (result["worst_orientation_error_rad"] is None
             or result["worst_orientation_error_rad"] <= config["orientation_tolerance_rad"]["value"])
    )
    clearance_passes = (
        (result["minimum_accepted_clearance_m"] is None
         or result["minimum_accepted_clearance_m"] >= config["clearance_margin_m"]["value"])
        and sum(counts.values()) == result["sample_count"]
    )
    velocity_passes = all(case["peak_velocity_fraction"] is None
                          or case["peak_velocity_fraction"] <= config["velocity_margin"]["value"]
                          for case in report["sensitivity"])
    peak = max(case["peak_velocity_fraction"] for case in report["sensitivity"]
               if case["peak_velocity_fraction"] is not None)
    body_passes = all(sum(case["clearance_failures_by_body"].values()) == case["reasons"].get("clearance", 0)
                      for case in report["sensitivity"])
    position_error = _value(result["worst_position_error_m"], ".2e", " m")
    orientation_error = _value(result["worst_orientation_error_rad"], ".2e", " rad")
    gap = _value(result["minimum_accepted_clearance_m"], ".3f", " m")
    joint_margin = result["minimum_accepted_joint_limit_margin_deg"]
    case_margins = [case["minimum_accepted_joint_limit_margin_deg"] for case in report["sensitivity"]]
    study_margin = min((m for m in case_margins if m is not None), default=None)
    margin_limit = config["joint_margin_deg"]["value"]
    # Re-expressing radians in degrees can add floating-point roundoff.
    joint_passes = joint_margin is None or joint_margin + 1e-10 >= margin_limit
    step = _value(result["largest_joint_step_deg"], ".2f", "°")
    return _markdown_table(("Numerical gate", "Result", "Measured evidence"), [
        ("Full-pose IK", "PASS" if pose_passes else "FAIL",
         f"Worst position error {position_error} and orientation error {orientation_error}."),
        ("Joint margin", "PASS" if joint_passes else "FAIL",
         f"Minimum at the default setting {_value(joint_margin, '.3f', '°')}. "
         f"Minimum across {len(case_margins)} cases {_value(study_margin, '.3f', '°')}. Gate {margin_limit:g}°."),
        ("Clearance and counts", "PASS" if clearance_passes else "FAIL",
         f"{result['feasible_samples']}/{result['sample_count']} feasible. "
         f"{counts.get('joint_limit', 0)} joint-limit, {counts.get('clearance', 0)} clearance, "
         f"{counts.get('continuity', 0)} continuity and {counts.get('no_ik_solution', 0)} no-IK failures. "
         f"Minimum accepted clearance {gap}. Largest accepted joint step {step}. "
         f"{result['uninterrupted_segment_count']} uninterrupted sampled segments."),
        ("Sampled joint velocities", "PASS" if velocity_passes else "FAIL",
         f"Highest accepted fraction across all cases {peak:.2%}. "
         f"Gate {config['velocity_margin']['value']:.0%} per joint. Step size is diagnostic only."),
        ("Stored joint coordinates", "PASS" if physical_passes else "FAIL",
         f"{audited_intervals:,} intervals checked across {len(audit_cases)} cases. "
         f"The replay of the reviewed wrapped selector had {prior_hidden} wraparound intervals. "
         "The release check uses stored coordinates directly."),
        ("Per-body reporting", "PASS" if body_passes else "FAIL",
         "Clearance failures in every case are accounted for by the closest body on the best rejected pose."),
    ])


def render_status_sensitivity(report):
    rows = []
    for case in report["sensitivity"]:
        reasons = case["reasons"]
        bodies = ", ".join(f"{name} ({count})" for name, count in case["clearance_failures_by_body"].items())
        rows.append((f"{case['roller_speed_m_s']:.2f} m/s", *_case_dimensions(case),
                     f"{case['feasible_samples']}/{case['sample_count']}",
                     str(case["uninterrupted_segment_count"]), f"{case['longest_sampled_stroke_length_sum_m']:.2f} m",
                     str(reasons.get("joint_limit", 0)), str(reasons.get("continuity", 0)),
                     str(reasons.get("no_ik_solution", 0)), bodies or "None"))
    cases = _markdown_table(("Speed", *SENSITIVITY_HEADERS, "Joint limits", "Continuity", "No IK",
                             "Clearance by body"), rows)
    default = report["default"]
    details = []
    for case in speed_cases(report):
        if case["roller_speed_m_s"] != default["roller_speed_m_s"]:
            continue
        for stroke in case["velocity_by_stroke"]:
            peaks = stroke["peak_velocity_by_joint"]
            details.append((
                f"{case['wall_distance_m']:.2f}", f"{stroke['x_m']:+.2f}",
                _value(stroke["minimum_abs_a5_deg"], ".2f", "°") + " at "
                + _value(stroke["minimum_abs_a5_z_m"], ".2f", " m"),
                *(f"{v['fraction']:.1%} at {v['from_z_m']:.2f}→{v['to_z_m']:.2f}" if v else "No pair"
                  for v in peaks.values()),
            ))
    headings = ("Distance (m)", "Stroke X (m)", "Min |A5| and Z", "A1", "A2", "A3", "A4", "A5", "A6")
    return "\n\n".join((
        cases, f"### Joint peaks at {default['roller_speed_m_s']:.2f} m/s", velocity_note(report),
        "Each joint column gives its peak fraction and the corresponding start and end heights in metres.",
        _markdown_table(headings, details),
    ))


def render_status_continuity(report):
    reviewed = report["reviewed_continuity"]
    default = report["default"]
    rows = []
    summaries = []
    for label, study in ((f"Reviewed {reviewed['source_commit'][:7]}", reviewed),
                         ("Current study", default)):
        segments = [segment for stroke in study["strokes"] for segment in stroke["segments"]]
        breaks = [point for stroke in study["strokes"] for point in stroke["continuity_breaks"]]
        length = fsum(segment["length_m"] for segment in segments)
        summaries.append(
            f"{label} — {len(segments)} uninterrupted sampled segments spanning {length:.2f} m "
            f"in total and {len(breaks)} continuity breaks."
        )
        for number, stroke in enumerate(study["strokes"], start=1):
            lengths = ", ".join(f"{segment['length_m']:.2f}" for segment in stroke["segments"]) or "None"
            locations = ", ".join(f"{point['sample']} at z={point['contact_m'][2]:.2f}"
                                  for point in stroke["continuity_breaks"]) or "None"
            rows.append((label, str(number), f"{stroke['x_m']:.2f}", lengths, locations))
    header = ("Study", "Stroke", "X (m)", "Segment lengths (m)", "Breaks (sample and Z in m)")
    info = ("All break locations are at the default wall plane. Sample numbers follow each stroke's "
            "travel direction and start at one. Segment length is the distance between its first and last "
            "accepted samples. No motion is inferred across gaps.")
    return " ".join(summaries) + "\n\n" + _markdown_table(header, rows) + "\n\n" + info


def speed_cases(report):
    default = report["default"]
    sites = {default["wall_distance_m"], report["best_wall_distance_m"]}
    return sorted(
        (case for case in report["sensitivity"] if case["wall_distance_m"] in sites
         and case["tool_length_m"] == default["tool_length_m"]
         and case["tool_bracket_offset_m"] == default["tool_bracket_offset_m"]),
        key=lambda case: (case["wall_distance_m"], case["roller_speed_m_s"]),
    )


def velocity_note(report):
    config = report["config"]
    return (
        f"For each {config['sample_spacing_m']['value'] * 1000:g} mm interval, the checker subtracts the stored "
        "KUKA joint angles directly and divides the absolute differences by the travel time. "
        f"Each average rate must stay within {config['velocity_margin']['value']:.0%} of that joint’s "
        "KUKA limit. The table gives the highest of these interval-average rates as a fraction "
        "of the corresponding joint limit across accepted intervals."
    )


def render_results(report, *, html=False):
    note = _result_note(report)
    metrics = result_rows(report)
    default = report["default"]
    sensitivity = [
        (*_case_dimensions(case), f"{case['feasible_share']:.1%}", str(case["uninterrupted_segment_count"]),
         f"{case['longest_sampled_stroke_length_sum_m']:.2f} m")
        for case in report["sensitivity"] if case["wall_distance_m"] == default["wall_distance_m"]
        and case["roller_speed_m_s"] == default["roller_speed_m_s"]
    ]
    runs = [
        (f"{run['x_m']:.2f} m", _range_text(run["z_range_m"]), f"{run['length_m']:.2f} m")
        for run in default["longest_segments_by_stroke"]
    ]
    run_headings = ("Stroke X", "Longest sampled Z range", "Length")
    speed_headers = ("Distance", "Roller speed", "Accepted", "Segments", "Longest-run total", "Peak fraction")
    speeds = [
        (f"{case['wall_distance_m']:.2f} m", f"{case['roller_speed_m_s']:.2f} m/s",
         f"{case['feasible_samples']}/{case['sample_count']}", str(case["uninterrupted_segment_count"]),
         f"{case['longest_sampled_stroke_length_sum_m']:.2f} m", _value(case["peak_velocity_fraction"], ".2%", ""))
        for case in speed_cases(report)
    ]
    method = (
        f"At {default['roller_speed_m_s']:.2f} m/s, {report['best_wall_distance_m']:.2f} m ranks first "
        "among the tested distances. The ranking maximizes the sum of the longest sampled runs, "
        "then favors the lowest peak velocity fraction and finally the shorter distance. "
        "The solver searches for a path at each speed."
    )
    offset_note = _offset_note(report)
    definition = ("Add the endpoint-to-endpoint length of the longest accepted sequence on each stroke. "
                  "Each endpoint lies on the sampled grid.")
    if html:
        return ("<div class='table-wrap'>" + _html_table(("Measure", "Result", "Gate"), metrics) + "</div>\n"
                f"<p>{escape(note)}</p>\n<h3>Longest run on each stroke</h3>\n"
                f"<p>{escape(definition)}</p>\n"
                "<div class='table-wrap'>" + _html_table(run_headings, runs) + "</div>\n"
                "<h3>Tool length and shaft setback</h3>\n"
                "<div class='table-wrap'>" + _html_table(SENSITIVITY_HEADERS, sensitivity) + "</div>\n"
                f"<p>{escape(offset_note)}</p>\n<h3>Roller speed sensitivity</h3>\n"
                f"<p>{escape(method)}</p>\n<p>{escape(velocity_note(report))}</p>\n"
                "<div class='table-wrap'>" + _html_table(speed_headers, speeds) + "</div>")
    return "\n\n".join((
        _markdown_table(("Measure", "Result", "Gate"), metrics),
        note,
        "### Longest run on each stroke",
        definition,
        _markdown_table(run_headings, runs),
        "### Tool length and shaft setback",
        _markdown_table(SENSITIVITY_HEADERS, sensitivity),
        offset_note,
        "### Roller speed sensitivity",
        method,
        velocity_note(report),
        _markdown_table(speed_headers, speeds),
    ))


def _html_table(headers, rows):
    heading = "".join(f"<th scope='col'>{escape(label)}</th>" for label in headers)
    cells = "\n".join("<tr>" + "".join(f"<td>{escape(value)}</td>" for value in row) + "</tr>" for row in rows)
    return f"<table><thead><tr>{heading}</tr></thead><tbody>\n{cells}\n</tbody></table>"


def _markdown_table(headers, rows):
    header = "| " + " | ".join(label.replace("|", r"\|") for label in headers) + " |"
    divider = "| " + " | ".join("---" for _ in headers) + " |"
    content = ["| " + " | ".join(value.replace("|", r"\|") for value in row) + " |" for row in rows]
    return "\n".join([header, divider, *content])


def _replace_block(path, markers, rendered):
    content = path.read_text(encoding="utf-8")
    begin, end = markers
    if content.count(begin) != 1 or content.count(end) != 1:
        raise ValueError(f"{path} requires one set of generated markers")
    head, rest = content.split(begin, 1)
    _, tail = rest.split(end, 1)
    path.write_text(f"{head}{begin}\n{rendered}\n{end}{tail}", encoding="utf-8", newline="\n")


def update_release_pages(report):
    readme = Path("README.md")
    _replace_block(readme, SUMMARY_MARKERS, render_summary(report))
    _replace_block(readme, WALL_CAPTION_MARKERS, wall_caption(report))
    _replace_block(readme, ROLLER_MARKERS, render_results(report))
    page = Path("docs/index.html")
    _replace_block(page, SUMMARY_MARKERS, render_summary(report, html=True))
    _replace_block(page, WALL_CAPTION_MARKERS, escape(wall_caption(report)))
    _replace_block(page, ROLLER_MARKERS, render_results(report, html=True))
    baseline = json.loads(Path("docs/data/baseline_v1.json").read_text(encoding="utf-8"))
    caption = baseline_caption(baseline)
    _replace_block(page, BASELINE_MARKERS, escape(caption))
    _replace_block(Path("docs/errata.md"), BASELINE_MARKERS, caption)
    status = Path("docs/v1_1_status.md")
    _replace_block(status, STATUS_GATE_MARKERS, render_status_gates(report))
    _replace_block(status, STATUS_SENSITIVITY_MARKERS, render_status_sensitivity(report))
    _replace_block(status, STATUS_CONTINUITY_MARKERS, render_status_continuity(report))


def _plot_wall(report, out):
    rows = [row for stroke in report["default"]["strokes"] for row in stroke["rows"]]
    config = report["config"]
    fig, axis = plt.subplots(figsize=(6, 7))
    for reason, color in COLORS.items():
        points = np.array([row["contact_m"] for row in rows if row["reason"] == reason])
        if points.size:
            axis.scatter(points[:, 0], points[:, 2], marker="s", s=9, c=color, linewidths=0)
    axis.set(xlabel="Wall X (m)", ylabel="Height (m)", title="Sampled roller feasibility",
             xlim=config["wall_x_limits_m"]["value"],
             ylim=[config["wall_z_min_m"]["value"] - 0.02, config["wall_z_max_m"]["value"] + 0.02])
    axis.set_aspect("equal", adjustable="box")
    axis.grid(alpha=.22)
    axis.legend(handles=[Line2D([], [], marker="s", linestyle="None", color=color, label=LABELS[reason])
                         for reason, color in COLORS.items()], loc="center left", bbox_to_anchor=(1, .5))
    fig.savefig(out / "wall_feasibility.png", dpi=160, bbox_inches="tight")
    plt.close(fig)


def _plot_joints(report, out):
    rows = [row for stroke in report["default"]["strokes"] for row in stroke["rows"]]
    accepted = np.array([row["solution"]["joints_kuka_deg"] if row["solution"] else [np.nan] * 6 for row in rows])
    rejected = np.array([row["diagnostic_candidate"]["joints_kuka_deg"] if row["diagnostic_candidate"] else [np.nan] * 6
                         for row in rows])
    margin = report["config"]["joint_margin_deg"]["value"]
    bounds = np.rad2deg(load_kuka().position_limits_rad)
    fig, axes = plt.subplots(3, 2, figsize=(10, 7), sharex=True, constrained_layout=True)
    for index, axis in enumerate(axes.flat):
        lower, upper = bounds[index]
        axis.axhspan(lower + margin, upper - margin, color="#e2ece8", label="Allowed interval")
        axis.scatter(np.arange(len(rows)), accepted[:, index], s=3, color=COLORS["feasible"], label="Accepted samples")
        axis.scatter(np.arange(len(rows)), rejected[:, index], s=2, color="#a44954", label="Rejected diagnostic poses")
        axis.set_ylabel(f"A{index + 1} (°)")
    for axis in axes[-1, :]:
        axis.set_xlabel("Sample index")
    axes[0, 0].legend(loc="best", fontsize=8)
    figure_title = "Joint positions and limits" if np.any(np.isfinite(accepted)) else "Joint positions of rejected diagnostic poses"
    fig.suptitle(figure_title)
    fig.savefig(out / "joint_angles.png", dpi=145)
    plt.close(fig)


def _animate(report, out):
    default = report["default"]
    config = report["config"]
    accepted = [
        ((stroke_number, run_number), row)
        for stroke_number, stroke in enumerate(default["strokes"], start=1)
        for run_number, run in enumerate(stroke["segments"], start=1)
        for row in stroke["rows"][run["first_sample"] - 1:run["last_sample"]]
    ]
    chosen = []
    for _, segment in groupby(accepted, key=lambda pose: pose[0]):
        frames_for_run = list(segment)
        indices = np.linspace(0, len(frames_for_run) - 1, min(len(frames_for_run), 4), dtype=int)
        chosen.extend(frames_for_run[index] for index in indices)
    wall = default["wall_distance_m"]
    xs, zs = np.meshgrid(config["wall_x_limits_m"]["value"], [config["wall_z_min_m"]["value"], config["wall_z_max_m"]["value"]])
    poses = [row["solution"] for _, row in chosen]
    points = np.vstack([np.column_stack((xs.flat, np.full(xs.size, wall), zs.flat)),
                        *[pose["chain_m"] for pose in poses],
                        *[pose["roller_axis_ends_m"] for pose in poses],
                        *[pose["bracket_endpoints_m"] for pose in poses]])
    low, high = points.min(axis=0) - .14, points.max(axis=0) + .14
    extent = high - low
    clearance_limit = config["clearance_margin_m"]["value"]
    frames = []
    fig = plt.figure(figsize=(7, 5), dpi=98)
    axis = fig.add_subplot(projection="3d")
    durations = []
    previous_run = None
    sequence = []
    for run, row in chosen:
        if previous_run is not None and run != previous_run:
            label = "Gap between sampled runs" if previous_run[0] == run[0] else "Next stroke"
            sequence.append((label, None))
        sequence.append((run, row))
        previous_run = run
    if accepted:
        sequence.append(("End of sampled study", None))
    for run, row in sequence or [(None, None)]:
        axis.clear()
        axis.plot_surface(xs, np.full_like(xs, wall), zs, color="#75a4bd", alpha=.28)
        if row is not None:
            pose = row["solution"]
            chain = np.array(pose["chain_m"])
            clearance = min(pose["wall_gap_m"], pose["floor_gap_m"])
            color = "#ae3b49" if clearance < clearance_limit else "#ac6319" if clearance <= .05 else "#586775"
            axis.plot(*chain.T, "-o", linewidth=2.2, markersize=3.5, color=color)
            axis.plot(*np.array(pose["bracket_endpoints_m"]).T, linewidth=4, color="#9d5419")
            axis.plot(*np.array(pose["roller_axis_ends_m"]).T, linewidth=4, color="#174053")
            axis.scatter(*row["contact_m"], marker="x", color="#174053")
        axis.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), zlim=(low[2], high[2]),
                 xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)")
        axis.set_box_aspect(extent)
        for coordinates in (axis.xaxis, axis.yaxis, axis.zaxis):
            coordinates.set_major_locator(MaxNLocator(4))
        axis.view_init(elev=20, azim=-45)
        if row is not None:
            title = f"Sampled pose | stroke {run[0]}, segment {run[1]}"
        else:
            title = run or "No accepted samples"
        axis.set_title(title)
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba()).copy()).convert("RGB"))
        durations.append(220 if row is not None else 650)
    plt.close(fig)
    frames[0].save(out / "roller_check.gif", save_all=True, append_images=frames[1:], duration=durations, loop=0)


def _plot_base_distance(report, out):
    cases = base_distance_cases(report)
    distances = [case["wall_distance_m"] for case in cases]
    share = [100 * case["feasible_share"] for case in cases]
    lengths = [case["longest_sampled_stroke_length_sum_m"] for case in cases]
    default = report["default"]["wall_distance_m"]
    fig, axes = plt.subplots(2, 1, figsize=(6.2, 4.3), sharex=True, constrained_layout=True)
    for axis, values, label, color in zip(
        axes, (share, lengths), ("Accepted targets (%)", "Summed longest sampled length (m)"), ("#267358", "#31587d"), strict=True
    ):
        axis.plot(distances, values, "o-", color=color, linewidth=1.5, markersize=3.5)
        axis.axvline(default, color="#8b6d59", linestyle="--", linewidth=1, label="2024 distance")
        axis.set_ylabel(label)
        axis.grid(alpha=.22)
    axes[0].set_ylim(0, 105)
    axes[0].legend(loc="lower right", fontsize=8)
    axes[1].set_ylim(bottom=0)
    axes[1].set_xlabel("Base-to-wall distance (m)")
    axes[1].set_xticks(distances[::4])
    fig.suptitle(f"Base-distance sweep at {report['default']['roller_speed_m_s']:.2f} m/s")
    fig.savefig(out / "base_distance_sweep.png", dpi=155)
    plt.close(fig)


def render_figures(report, out):
    _plot_wall(report, out)
    _plot_base_distance(report, out)
    _plot_joints(report, out)
    _animate(report, out)
