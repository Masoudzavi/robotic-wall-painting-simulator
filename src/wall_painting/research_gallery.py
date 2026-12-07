"""Regenerate the educational 2024-source analysis gallery.

Python outputs are NEW computations following the original source parameters,
not imported images, validated KUKA kinematics or measured Autodesk results.

Usage: python -m wall_painting.research_gallery --out docs
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from .kinematics import joint_positions
from .model_variants import get_variant
from .trajectory_analysis import (
    CARTESIAN_WAYPOINTS_M,
    JOINT_WAYPOINTS_DEG,
    WAYPOINT_ORDER,
    cartesian_trajectory,
    joint_limit_compatibility,
    joint_trajectory,
)
from .workspace_analysis import PRECISION_POINTS_M, reference_skeleton, workspace_sample

plt.switch_backend("Agg")

# Editorial palette consistent with the site's midnight-blue design.
BG = "#0b1628"
PANEL = "#14243a"
GRID = "#364b62"
TEXT = "#e9f2f7"
MUTED = "#aec0d2"
MINT = "#4fe3ba"
GOLD = "#ffbb7a"
BLUE = "#79b8ff"
PINK = "#ff809f"
VIOLET = "#c5abff"
CYAN = "#61d9eb"
COLORS = [MINT, GOLD, BLUE, PINK, VIOLET, CYAN]


def _fig(size=(13.2, 6.6)):
    f = plt.figure(figsize=size, dpi=135, facecolor=BG)
    return f


def _ax(ax, three=False):
    ax.set_facecolor(PANEL)
    ax.tick_params(colors=MUTED, labelsize=9)
    ax.xaxis.label.set_color(MUTED)
    ax.yaxis.label.set_color(MUTED)
    if three:
        ax.zaxis.label.set_color(MUTED)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.fill = False
            axis._axinfo["grid"]["color"] = GRID
    else:
        ax.grid(color=GRID, alpha=0.52, lw=0.6)
        for spine in ax.spines.values():
            spine.set_color(GRID)
    return ax


def _annotate(f, title, kicker, desc):
    f.text(0.055, 0.964, kicker, fontsize=9, color=MINT, fontweight="bold", va="top")
    f.text(0.055, 0.925, title, fontsize=20, color=TEXT, fontweight="bold", va="top")
    f.text(0.055, 0.875, desc, fontsize=10, color=MUTED, va="top")


def _equal_metric_axes(ax):
    # Expand the nearly flat reference pose's Y limits as well. A metre must
    # have the same scale on all three axes, including the nearly zero axis.
    ax.set_box_aspect((1, 1, 1))
    ax.set_aspect("equal", adjustable="datalim")


def _save(f, path):
    f.savefig(path, dpi=145, facecolor=BG, bbox_inches="tight", pad_inches=0.20)
    plt.close(f)


def _write_csv(path, columns, rows):
    with open(path, "w", encoding="utf-8", newline="") as h:
        w = csv.writer(h)
        w.writerow(columns)
        w.writerows(rows)


def regenerate(out: Path):
    out = Path(out)
    media = out / "media" / "research"
    data = out / "data" / "research"
    media.mkdir(parents=True, exist_ok=True)
    data.mkdir(parents=True, exist_ok=True)
    (data / "joint_limit_compatibility.json").write_text(
        json.dumps(joint_limit_compatibility(), indent=2) + "\n", encoding="utf-8"
    )
    xyz, q = workspace_sample(mode="full")
    xz, qxz = workspace_sample(mode="xz")
    t, jp, jv, ja = joint_trajectory()
    tc, cp, cv, ca = cartesian_trajectory()
    _write_csv(
        data / "workspace_full.csv",
        [
            "x_m",
            "y_m",
            "z_m",
            "q1_rad",
            "q2_rad",
            "q3_rad",
            "q4_rad",
            "q5_rad",
            "q6_rad",
        ],
        np.column_stack([xyz, q]),
    )
    _write_csv(
        data / "workspace_xz.csv",
        [
            "x_m",
            "y_m",
            "z_m",
            "q1_rad",
            "q2_rad",
            "q3_rad",
            "q4_rad",
            "q5_rad",
            "q6_rad",
        ],
        np.column_stack([xz, qxz]),
    )
    _write_csv(
        data / "joint_trajectory.csv",
        ["time_s"]
        + [
            f"q{i + 1}_{unit}"
            for unit in ("deg", "deg_per_s", "deg_per_s2")
            for i in range(6)
        ],
        np.column_stack([t, jp, jv, ja]),
    )
    _write_csv(
        data / "cartesian_trajectory.csv",
        ["time_s"]
        + [
            f"{axis}_{unit}"
            for unit in ("m", "m_per_s", "m_per_s2")
            for axis in ("x", "y", "z")
        ],
        np.column_stack([tc, cp, cv, ca]),
    )
    # Interactive client data at 100 ms / source-derived reconstructed values.
    use = np.arange(0, len(t), 10)
    interactive = {
        "timeline_s": np.round(t[use], 3).tolist(),
        "joint_angle_deg": np.round(jp[use], 3).tolist(),
        "cartesian_position_m": np.round(cp[use], 5).tolist(),
        "joint_labels": [f"θ{i}" for i in range(1, 7)],
        "source": "2024 waypoint values; 2026 zero-endpoint-speed cubic interpolation; not MATLAB exact",
    }
    (data / "interactive_trajectory.json").write_text(
        json.dumps(interactive, indent=2) + "\n", encoding="utf-8"
    )
    pts = reference_skeleton()
    target = CARTESIAN_WAYPOINTS_M
    # Fig 1: actual educational chain under stated q reference.
    f = _fig((12, 7))
    _annotate(
        f,
        "Six-joint kinematic chain",
        "01  /  FORWARD KINEMATICS",
        "Standard-DH skeleton, q=[0°, 90°, 0°, 0°, 0°, 0°]. This is not a calibrated KUKA CAD model.",
    )
    ax = f.add_axes([0.09, 0.12, 0.79, 0.69], projection="3d")
    _ax(ax, True)
    ax.plot(*pts.T, "-o", color=GOLD, lw=3.6, markersize=7, markeredgecolor=BG)
    for frame, label in ((0, "J0"), (1, "J1"), (2, "J2 / J3"), (4, "J4 / J5"), (6, "J6")):
        ax.text(*pts[frame], f"  {label}", fontsize=9, color=TEXT)
    ax.scatter(*pts[-1], c=MINT, s=100, marker="*")
    ax.set(xlabel="X [m]", ylabel="Y [m]", zlabel="Z [m]")
    ax.view_init(22, -55)
    _equal_metric_axes(ax)
    _save(f, media / "01_fk_skeleton.png")
    # Fig 2: 3D workspace
    f = _fig((13, 7.3))
    _annotate(
        f,
        "Sampled 3D workspace",
        "02  /  WORKSPACE",
        "q1–q3: source joint limits, 20° grid; q4–q6=0. Sampled end-effector points, not safe robot trajectories.",
    )
    ax = f.add_axes([0.08, 0.12, 0.82, 0.67], projection="3d")
    _ax(ax, True)
    ax.scatter(
        xyz[:, 0], xyz[:, 1], xyz[:, 2], s=2.2, alpha=0.55, c=BLUE, rasterized=True
    )
    ax.set(xlabel="X [m]", ylabel="Y [m]", zlabel="Z [m]")
    ax.view_init(20, -70)
    _equal_metric_axes(ax)
    _save(f, media / "02_workspace_3d.png")
    # Fig 3: XZ projection
    f = _fig()
    _annotate(
        f,
        "Workspace projected onto the X–Z plane",
        "03  /  2D WORKSPACE",
        "q1=0°, q2–q3 sampled at 4°; all wrist joints fixed at zero. Axis projection ≠ reachable paint footprint.",
    )
    ax = f.add_axes([0.09, 0.14, 0.82, 0.64])
    _ax(ax)
    ax.scatter(xz[:, 0], xz[:, 2], c=CYAN, s=5, alpha=0.48, rasterized=True)
    ax.set(xlabel="X [m]", ylabel="Z [m]")
    ax.set_aspect("equal", adjustable="box")
    _save(f, media / "03_workspace_xz.png")
    # Fig 4 overlay
    f = _fig((14, 7.4))
    _annotate(
        f,
        "Workspace, reference points & robot skeleton",
        "04  /  PLANNING CONTEXT",
        "Historical A / S / B / O / C / H positions from Cartesian path script; reference arm pose is independent of targets.",
    )
    # Design sidebar puts the numerical source coordinates alongside the 3D projection.
    f.text(
        0.055,
        0.740,
        "SOURCE PLANNING POINTS",
        fontsize=11,
        color=MINT,
        fontweight="bold",
    )
    f.text(0.055, 0.704, "Coordinates in metres", fontsize=9, color=MUTED)
    for i, (label, v) in enumerate(PRECISION_POINTS_M.items()):
        f.text(
            0.055, 0.65 - i * 0.069, label, fontsize=15, color=GOLD, fontweight="bold"
        )
        f.text(
            0.09,
            0.65 - i * 0.069,
            f"({v[0]:+.2f}, {v[1]:+.2f}, {v[2]:+.2f})",
            fontsize=10,
            color=TEXT,
        )
    f.text(0.055, 0.160, "3,420 sampled workspace points", fontsize=10, color=CYAN)
    f.text(0.055, 0.128, "20° q1/q2/q3 grid · wrist fixed", fontsize=9, color=MUTED)
    ax = f.add_axes([0.40, 0.13, 0.55, 0.65], projection="3d")
    _ax(ax, True)
    ax.scatter(
        xyz[:, 0], xyz[:, 1], xyz[:, 2], s=1.6, c=BLUE, alpha=0.18, rasterized=True
    )
    ax.plot(*pts.T, color=GOLD, lw=4, marker="o", markersize=5)
    for label, p in zip(WAYPOINT_ORDER, target):
        ax.scatter(*p, c=MINT, s=55, edgecolor=BG)
        ax.text(
            *(p + np.array([0.07, 0.05, 0.06])),
            label,
            color=TEXT,
            fontsize=10,
            fontweight="bold",
        )
    ax.set(xlabel="X [m]", ylabel="Y [m]", zlabel="Z [m]")
    ax.view_init(17, -57)
    _equal_metric_axes(ax)
    _save(f, media / "04_workspace_targets.png")

    # Joint and XYZ trajectory 3-panel, common styling.
    def panel(title, kicker, desc, times, arrs, labels, units, filename):
        f = _fig((14.6, 10.0))
        _annotate(f, title, kicker, desc)
        axes = [f.add_axes([0.09, 0.64 - i * 0.255, 0.82, 0.18]) for i in range(3)]
        for j, (ax, series, unit) in enumerate(zip(axes, arrs, units)):
            _ax(ax)
            for i, (lab, color) in enumerate(zip(labels, COLORS)):
                ax.plot(times, series[:, i], color=color, lw=1.65, label=lab)
            for knot in np.linspace(times[0], times[-1], len(WAYPOINT_ORDER)):
                ax.axvline(knot, color=GRID, alpha=0.55, lw=0.7)
            ax.set_ylabel(unit, fontsize=10)
            if j == 0:
                ax.legend(
                    ncol=len(labels),
                    loc="upper right",
                    fontsize=8,
                    facecolor=PANEL,
                    edgecolor=GRID,
                    labelcolor=TEXT,
                )
            if j == 2:
                ax.set_xlabel("Time [s]")
        f.text(
            0.08,
            0.02,
            "A → S → B → O → C → H   •   reconstructed zero-velocity cubics   •   not physical motor or acceleration validation",
            fontsize=9,
            color=MUTED,
        )
        _save(f, media / filename)

    panel(
        "Joint-space motion: six articulated axes",
        "05  /  JOINT TRAJECTORY",
        "Historical joint waypoint values (degrees) with reconstructed piecewise cubics.",
        t,
        (jp, jv, ja),
        [f"θ{i}" for i in range(1, 7)],
        ("Position [deg]", "Velocity [deg/s]", "Acceleration [deg/s²]"),
        "05_joint_trajectory.png",
    )
    panel(
        "Cartesian motion: positions and derivatives",
        "06  /  CARTESIAN TRAJECTORY",
        "A/S/B/O/C/H waypoints from MATLAB Path Planning XYZ with numerical interpolation.",
        tc,
        (cp, cv, ca),
        ["X", "Y", "Z"],
        ("Position [m]", "Velocity [m/s]", "Acceleration [m/s²]"),
        "06_cartesian_trajectory.png",
    )
    # Cart path spatial
    f = _fig((13.3, 7.2))
    _annotate(
        f,
        "Planned Cartesian waypoint path",
        "07  /  TOOL TARGET PATH",
        "Geometric XYZ interpolation between the six historical points; inverse kinematics & collisions not evaluated here.",
    )
    ax = f.add_axes([0.08, 0.12, 0.82, 0.65], projection="3d")
    _ax(ax, True)
    ax.plot(cp[:, 0], cp[:, 1], cp[:, 2], color=MINT, lw=2.8)
    ax.scatter(target[:, 0], target[:, 1], target[:, 2], color=GOLD, s=52)
    for k, p in zip(WAYPOINT_ORDER, target):
        ax.text(*(p + 0.05), k, color=TEXT, fontsize=12, fontweight="bold")
    ax.set(xlabel="X [m]", ylabel="Y [m]", zlabel="Z [m]")
    ax.view_init(19, -63)
    _equal_metric_axes(ax)
    _save(f, media / "07_cartesian_path.png")
    # Variant comparisons: isolate effect of d6 and alpha sign on FK sample pose.
    f = _fig((13.5, 6.6))
    _annotate(
        f,
        "Three historical parameter variants",
        "08  /  SOURCE PROVENANCE",
        "Same joint values, three different parameter tables. Separation illustrates why variants cannot be quietly mixed.",
    )
    ax = f.add_axes([0.1, 0.16, 0.82, 0.60], projection="3d")
    _ax(ax, True)
    qtest = np.deg2rad([25, -15, 75, 10, 20, -30])
    data_variant = {}
    for name, color in [
        ("course_453", MINT),
        ("report_153", GOLD),
        ("alternate_twists", PINK),
    ]:
        dh = get_variant(name).dh_si()
        body = joint_positions(qtest, dh)
        ax.plot(*body.T, "-o", color=color, lw=2.6, markersize=3.5, label=name)
        data_variant[name] = body[-1].tolist()
    ax.set(xlabel="X [m]", ylabel="Y [m]", zlabel="Z [m]")
    ax.view_init(20, -61)
    ax.legend(
        loc="upper right", facecolor=PANEL, edgecolor=GRID, labelcolor=TEXT, fontsize=9
    )
    _equal_metric_axes(ax)
    _save(f, media / "08_model_variants.png")
    meta = {
        "generated_by": "python -m wall_painting.research_gallery --out docs",
        "research_basis": "2024 Group 9 MATLAB Live Scripts (parameter and waypoint reference)",
        "interpretation": "independent source-informed numerical reconstruction, not validated KUKA/Inventor/painting data",
        "workspace_sample_count": len(xyz),
        "xz_sample_count": len(xz),
        "joint_waypoint_count": len(JOINT_WAYPOINTS_DEG),
        "joint_time_samples": len(t),
        "cartesian_time_samples": len(tc),
        "source_variants_FK_m": data_variant,
    }
    (data / "research_metrics.json").write_text(
        json.dumps(meta, indent=2) + "\n", encoding="utf-8"
    )
    return meta


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, default=Path("docs"))
    args = p.parse_args()
    print(json.dumps(regenerate(args.out), indent=2))


if __name__ == "__main__":
    main()
