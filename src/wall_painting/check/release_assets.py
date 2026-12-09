"""Generate and validate the B2 figures and public results from the report."""

from html import escape
import json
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
BASELINE_MARKERS = ("<!-- BEGIN V1 CAPTION -->", "<!-- END V1 CAPTION -->")
STATUS_GATE_MARKERS = ("<!-- BEGIN B2 GATES -->", "<!-- END B2 GATES -->")
STATUS_SENSITIVITY_MARKERS = ("<!-- BEGIN B2 CASES -->", "<!-- END B2 CASES -->")
SENSITIVITY_HEADERS = ("Wall distance", "Tool length", "Shaft setback", "Feasible share")


def result_sentence(report):
    result = report["default"]
    return (
        f"{result['feasible_samples']} of {result['sample_count']} sampled roller contact targets "
        f"({result['feasible_share']:.1%}) passed the orientation, joint-limit, clearance and continuity "
        f"checks with the assumed {result['tool_length_m']:.2f} m tool."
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
    step = config["maximum_joint_step_deg"]["value"]
    return [
        ("Feasible share", f"{result['feasible_share']:.1%}", "All per-sample gates"),
        ("Worst orientation error at a computed IK pose",
         _value(result["worst_orientation_error_rad"], ".2e", " rad"), f"≤ {orientation:g} rad"),
        ("Minimum clearance among accepted samples",
         _value(result["minimum_accepted_clearance_m"], ".3f", " m"), f"≥ {clearance:.2f} m"),
        ("Largest accepted joint step", _value(result["largest_joint_step_deg"], ".2f", "°"), f"≤ {step:g}°"),
        ("Branch changes", _value(result["branch_changes"], "d", ""), "Subject to the joint-step gate"),
        ("Minimum |A5|", _value(result["minimum_abs_a5_deg"], ".2f", "°"), "Reported as a diagnostic"),
    ]


def _result_note(report):
    result, config = report["default"], report["config"]
    gap = (config["roller_radius_m"]["value"] + result["tool_bracket_offset_m"]
           - config["tool_radius_m"]["value"])
    note = (
        f"At nominal contact, the shaft capsule alone has {gap * 1000:g} mm of wall clearance. "
        f"The shaft stops {result['tool_bracket_offset_m'] * 1000:g} mm short of the roller axis. "
        "The separate roller cylinder is checked against the floor and allowed to touch the wall. "
    )
    failed = sum(result["clearance_failures_by_body"].values())
    note += f"{failed} default targets failed clearance; the JSON report identifies the limiting bodies."
    return note


def _case_dimensions(case):
    return tuple(f"{case[key]:.2f} m" for key in
                 ("wall_distance_m", "tool_length_m", "tool_bracket_offset_m"))


def render_status_gates(report):
    result = report["default"]
    config = report["config"]
    counts = result["reasons"]
    pose_passes = (
        (result["worst_position_error_m"] is None
         or result["worst_position_error_m"] <= config["position_tolerance_m"]["value"])
        and (result["worst_orientation_error_rad"] is None
             or result["worst_orientation_error_rad"] <= config["orientation_tolerance_rad"]["value"])
    )
    clearance_passes = (
        (result["minimum_accepted_clearance_m"] is None
         or result["minimum_accepted_clearance_m"] >= config["clearance_margin_m"]["value"])
        and (result["largest_joint_step_deg"] is None
             or result["largest_joint_step_deg"] <= config["maximum_joint_step_deg"]["value"])
        and sum(counts.values()) == result["sample_count"]
    )
    body_passes = all(sum(case["clearance_failures_by_body"].values()) == case["reasons"].get("clearance", 0)
                      for case in report["sensitivity"])
    position_error = _value(result["worst_position_error_m"], ".2e", " m")
    orientation_error = _value(result["worst_orientation_error_rad"], ".2e", " rad")
    gap = _value(result["minimum_accepted_clearance_m"], ".3f", " m")
    step = _value(result["largest_joint_step_deg"], ".2f", "°")
    return _markdown_table(("Numerical gate", "Result", "Measured evidence"), [
        ("Full-pose IK", "PASS" if pose_passes else "FAIL",
         f"Worst position error {position_error} and orientation error {orientation_error}."),
        ("Clearance and continuity", "PASS" if clearance_passes else "FAIL",
         f"{result['feasible_samples']}/{result['sample_count']} feasible. "
         f"{counts.get('joint_limit', 0)} joint-limit, {counts.get('clearance', 0)} clearance, "
         f"{counts.get('continuity', 0)} continuity and {counts.get('no_ik_solution', 0)} no-IK failures. "
         f"Minimum accepted clearance {gap}. Largest accepted joint step {step}."),
        ("Per-body reporting", "PASS" if body_passes else "FAIL",
         "Clearance failures in every case are accounted for by the closest body on the best rejected pose."),
    ])


def render_status_sensitivity(report):
    rows = []
    for case in report["sensitivity"]:
        reasons = case["reasons"]
        bodies = ", ".join(f"{name} ({count})" for name, count in case["clearance_failures_by_body"].items())
        rows.append((*_case_dimensions(case),
                     f"{case['feasible_samples']}/{case['sample_count']}",
                     str(reasons.get("joint_limit", 0)), str(reasons.get("continuity", 0)),
                     str(reasons.get("no_ik_solution", 0)), bodies or "None"))
    return _markdown_table((*SENSITIVITY_HEADERS, "Joint limits", "Continuity", "No IK", "Clearance by body"), rows)


def render_results(report, *, html=False):
    note = _result_note(report)
    metrics = result_rows(report)
    sensitivity = [
        (*_case_dimensions(case), f"{case['feasible_share']:.1%}")
        for case in report["sensitivity"]
    ]
    if html:
        return ("<div class='table-wrap'>" + _html_table(("Measure", "Result", "Gate"), metrics) + "</div>\n"
                f"<p>{escape(note)}</p>\n<h3>Sensitivity</h3>\n"
                "<div class='table-wrap'>" + _html_table(SENSITIVITY_HEADERS, sensitivity) + "</div>")
    return ("\n\n".join((
        _markdown_table(("Measure", "Result", "Gate"), metrics),
        note,
        "### Sensitivity\n\n" + _markdown_table(SENSITIVITY_HEADERS, sensitivity),
    )))


def _html_table(headers, rows):
    heading = "".join(f"<th scope='col'>{escape(label)}</th>" for label in headers)
    cells = "\n".join("<tr>" + "".join(f"<td>{escape(value)}</td>" for value in row) + "</tr>" for row in rows)
    return f"<table><thead><tr>{heading}</tr></thead><tbody>\n{cells}\n</tbody></table>"


def _markdown_table(headers, rows):
    header = "| " + " | ".join(headers) + " |"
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
    sentence = result_sentence(report)
    _replace_block(readme, SUMMARY_MARKERS, sentence)
    _replace_block(readme, ROLLER_MARKERS, render_results(report))
    page = Path("docs/index.html")
    _replace_block(page, SUMMARY_MARKERS, f'<p class="result">{escape(sentence)}</p>')
    _replace_block(page, ROLLER_MARKERS, render_results(report, html=True))
    baseline = json.loads(Path("docs/data/baseline_v1.json").read_text(encoding="utf-8"))
    caption = baseline_caption(baseline)
    _replace_block(page, BASELINE_MARKERS, escape(caption))
    _replace_block(Path("docs/errata.md"), BASELINE_MARKERS, caption)
    status = Path("docs/v1_1_status.md")
    _replace_block(status, STATUS_GATE_MARKERS, render_status_gates(report))
    _replace_block(status, STATUS_SENSITIVITY_MARKERS, render_status_sensitivity(report))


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
        axis.plot(accepted[:, index], color=COLORS["feasible"], label="Accepted")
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
    rows = [row for stroke in default["strokes"] for row in stroke["rows"]]
    accepted = [row for row in rows if row["solution"]]
    available = accepted or [row for row in rows if row["diagnostic_candidate"]]
    indices = np.unique(np.linspace(0, len(available) - 1, min(len(available), 28), dtype=int))
    chosen = [available[index] for index in indices] or [None]
    wall = default["wall_distance_m"]
    xs, zs = np.meshgrid(config["wall_x_limits_m"]["value"], [config["wall_z_min_m"]["value"], config["wall_z_max_m"]["value"]])
    poses = [row["solution"] or row["diagnostic_candidate"] for row in chosen if row]
    points = np.vstack([np.column_stack((xs.flat, np.full(xs.size, wall), zs.flat)),
                        *[pose["chain_m"] for pose in poses],
                        *[pose["roller_axis_ends_m"] for pose in poses]])
    low, high = points.min(axis=0) - .14, points.max(axis=0) + .14
    extent = high - low
    clearance_limit = config["clearance_margin_m"]["value"]
    frames = []
    fig = plt.figure(figsize=(7, 5), dpi=98)
    axis = fig.add_subplot(projection="3d")
    for row in chosen:
        axis.clear()
        axis.plot_surface(xs, np.full_like(xs, wall), zs, color="#75a4bd", alpha=.28)
        if row:
            pose = row["solution"] or row["diagnostic_candidate"]
            chain = np.array(pose["chain_m"])
            clearance = min(pose["wall_gap_m"], pose["floor_gap_m"])
            color = "#ae3b49" if clearance < clearance_limit else "#ac6319" if clearance <= .05 else "#586775"
            axis.plot(*chain.T, "-o", linewidth=2.2, markersize=3.5, color=color)
            roller_ends = np.array(pose["roller_axis_ends_m"])
            axis.plot(*roller_ends.T, linewidth=4, color="#174053")
            axis.scatter(*row["contact_m"], marker="x", color="#174053")
        axis.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), zlim=(low[2], high[2]),
                 xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)")
        axis.set_box_aspect(extent)
        for coordinates in (axis.xaxis, axis.yaxis, axis.zaxis):
            coordinates.set_major_locator(MaxNLocator(4))
        axis.view_init(elev=20, azim=-45)
        axis.set_title("Accepted sampled poses" if accepted else "Rejected diagnostic poses · no accepted motion")
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba()).copy()).convert("RGB"))
    plt.close(fig)
    frames[0].save(out / "roller_check.gif", save_all=True, append_images=frames[1:], duration=175, loop=0)


def render_figures(report, out):
    _plot_wall(report, out)
    _plot_joints(report, out)
    _animate(report, out)
