"""Sampled roller feasibility with full-pose IK and simplified collision bodies."""

from __future__ import annotations

from dataclasses import dataclass
from itertools import groupby
import json
from pathlib import Path
import re
import warnings

import numpy as np
from scipy.spatial.transform import Rotation

from ..kinematics import chain_transforms
from ..model.kuka import load_kuka
from ..model.legacy import (
    OFFSETS_RAD,
    SIGNS,
    coursework_joint_bounds,
    legacy_dh,
    wrapped_joint_delta,
)
from ..pose_ik import pose_ik


DEFAULT_CONFIG = Path("configs/cell.yaml")
CONTACT_FRAME = np.array([[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]])


def load_config(path: Path = DEFAULT_CONFIG) -> dict:
    """Read the repository's fixed YAML subset with JSON-compatible scalar values."""
    text = path.read_text(encoding="utf-8")
    fields = re.findall(r"^([a-z0-9_]+):\n  value: (.+)\n  source: (.+)$", text, re.M)
    if 3 * len(fields) != len(text.splitlines()):
        raise ValueError(f"{path} requires a value and a source for every setting")
    return {name: {"value": json.loads(value), "source": json.loads(source)}
            for name, value, source in fields}


def samples_by_stroke(settings: dict) -> list[np.ndarray]:
    x0, x1 = settings["wall_x_limits_m"]
    roller_width = settings["roller_width_m"]
    z0, z1 = settings["wall_z_min_m"], settings["wall_z_max_m"]
    count = round((z1 - z0) / settings["sample_spacing_m"])
    heights = np.linspace(z0, z1, count + 1)
    centers = np.arange(x0 + roller_width / 2, x1, roller_width)
    return [np.column_stack((np.full_like(heights, center),
                             np.full_like(heights, settings["wall_y_m"]),
                             heights if index % 2 == 0 else heights[::-1]))
            for index, center in enumerate(centers)]


def flange_target(contact: np.ndarray, tilt_deg: float, settings: dict) -> tuple[np.ndarray, np.ndarray]:
    """Tilt the flange about the roller axis, keeping the contact frame aligned."""
    wall_normal = CONTACT_FRAME[:, 2]
    roller_axis = contact - settings["roller_radius_m"] * wall_normal
    rotation = CONTACT_FRAME @ Rotation.from_euler("x", tilt_deg, degrees=True).as_matrix()
    flange = np.eye(4)
    flange[:3, :3] = rotation
    flange[:3, 3] = roller_axis - settings["tool_length_m"] * rotation[:, 2]
    return flange, roller_axis


def capsule_plane_gap(a: np.ndarray, b: np.ndarray, radius: float,
                      point: np.ndarray, toward_free_space: np.ndarray) -> float:
    """Signed gap of the entire capsule to a plane with a unit normal."""
    return float(min((a - point) @ toward_free_space, (b - point) @ toward_free_space) - radius)


CAPSULE_BODIES = ("A1_to_A2", "A2_to_A3", "A3_to_A4", "A4_to_A5",
                  "A5_to_A6", "A6_to_flange", "tool_shaft")


@dataclass(frozen=True)
class PlaneClearances:
    gaps_m: dict[str, tuple[float | None, float]]
    chain_m: np.ndarray
    roller_axis_ends_m: np.ndarray
    bracket_endpoints_m: np.ndarray

    @property
    def wall_gap_m(self) -> float:
        return min(wall for wall, _ in self.gaps_m.values() if wall is not None)

    @property
    def floor_gap_m(self) -> float:
        return min(floor for _, floor in self.gaps_m.values())

    def report(self) -> dict:
        measurements = (
            (gap, body, plane)
            for body, gaps in self.gaps_m.items()
            for plane, gap in zip(("wall", "floor"), gaps, strict=True)
            if gap is not None
        )
        gap, body, plane = min(measurements)
        return {
            "wall_gap_m": self.wall_gap_m,
            "floor_gap_m": self.floor_gap_m,
            "clearance_by_body_m": {
                name: {"wall_gap_m": wall, "floor_gap_m": floor}
                for name, (wall, floor) in self.gaps_m.items()
            },
            "closest_clearance": {"body": body, "plane": plane, "gap_m": gap},
            "chain_m": self.chain_m.tolist(),
            "roller_axis_ends_m": self.roller_axis_ends_m.tolist(),
            "bracket_endpoints_m": self.bracket_endpoints_m.tolist(),
        }


def plane_clearances(q_dh: np.ndarray, settings: dict) -> PlaneClearances:
    """Check the moving capsules, bracket box and roller against the planes."""
    model = load_kuka()
    q_kuka = q_dh * SIGNS + OFFSETS_RAD
    frames = model.chain_frames(q_kuka)
    flange = frames[-1]
    tool_origin, tool_z, roller_direction = flange[:3, 3], flange[:3, 2], flange[:3, 0]
    tool_length = settings["tool_length_m"]
    bracket_offset = settings["tool_bracket_offset_m"]
    if not 0 <= bracket_offset < tool_length:
        raise ValueError("The bracket offset must be smaller than the tool length")
    shaft_end = tool_origin + (tool_length - bracket_offset) * tool_z
    roller_center = tool_origin + tool_length * tool_z
    half_width = settings["roller_width_m"] / 2
    roller_axis_ends = roller_center + np.array([-half_width, half_width])[:, None] * roller_direction

    # The moving capsules start at A1, leaving the anchored base out of the check.
    points = np.vstack((frames[1:, :3, 3], shaft_end))
    radii = np.array([*settings["link_radii_m"], settings["tool_radius_m"]])
    wall = settings["wall_y_m"] - np.maximum(points[:-1, 1], points[1:, 1]) - radii
    floor = np.minimum(points[:-1, 2], points[1:, 2]) - settings["floor_z_m"] - radii
    gaps = {body: (float(w), float(f)) for body, w, f in zip(CAPSULE_BODIES, wall, floor, strict=True)}

    # Flat ends coincide with the shaft endpoint and roller axis. The square
    # cross-section lies in tool XY. Its oriented support is exact for each plane.
    square_half_side = settings["tool_bracket_cross_section_m"] / 2
    cross_support = square_half_side * np.sum(np.abs(flange[:3, :2]), axis=1)
    bracket_wall = settings["wall_y_m"] - max(shaft_end[1], roller_center[1]) - cross_support[1]
    bracket_floor = min(shaft_end[2], roller_center[2]) - settings["floor_z_m"] - cross_support[2]
    gaps["tool_bracket"] = (float(bracket_wall), float(bracket_floor))

    # For a finite cylinder the lowest end face is offset by the axial half-width.
    # Within that face the vertical support of the circular section is r*sin(angle).
    vertical_axis_component = float(np.clip(roller_direction[2], -1, 1))
    rim_depth = settings["roller_radius_m"] * np.sqrt(1 - vertical_axis_component**2)
    roller_floor = float(np.min(roller_axis_ends[:, 2]) - settings["floor_z_m"] - rim_depth)
    gaps["roller"] = (None, roller_floor)  # Deliberate contact with the wall.
    return PlaneClearances(gaps, points, roller_axis_ends, np.stack((shaft_end, roller_center)))


def _position_seeds(target: np.ndarray, dh: np.ndarray):
    """Supply candidate seeds by intersecting the two planar shoulder/elbow circles."""
    position = target[:3, 3] - dh[5, 2] * target[:3, 2]
    radial = np.hypot(*position[:2])
    if radial < 1e-12:
        return
    heading = np.arctan2(position[1], position[0])
    arm = dh[1, 0]
    forearm = np.hypot(dh[2, 0], dh[3, 2])
    elbow_zero = np.arctan2(dh[3, 2], dh[2, 0])
    up = position[2] - dh[0, 2]
    for shoulder, signed_radius in enumerate((radial, -radial)):
        outward = signed_radius - dh[0, 0]
        cosine = (outward**2 + up**2 - arm**2 - forearm**2) / (2 * arm * forearm)
        if abs(cosine) > 1 + 1e-12:
            continue
        bend = np.arccos(np.clip(cosine, -1., 1.))
        for elbow, gamma in enumerate((bend, -bend)):
            q2 = np.arctan2(up, outward) - np.arctan2(forearm * np.sin(gamma), arm + forearm * np.cos(gamma))
            first_three = np.array([heading + shoulder * np.pi, q2, gamma + elbow_zero])
            base_to_wrist = chain_transforms(first_three, dh[:3])[-1][:3, :3]
            wrist_rotation = base_to_wrist.T @ target[:3, :3]
            with warnings.catch_warnings():
                warnings.filterwarnings("ignore", message="Gimbal lock detected")
                q4, q5, q6 = Rotation.from_matrix(wrist_rotation).as_euler("ZYZ")
            yield np.r_[first_three, q4, q5, q6], (shoulder, elbow, 0)
            yield np.r_[first_three, q4 + np.pi, -q5, q6 + np.pi], (shoulder, elbow, 1)


@dataclass
class Candidate:
    joints: np.ndarray
    tag: tuple[int, int, int]
    tilt_deg: float
    position_error_m: float
    orientation_error_rad: float
    clearance: PlaneClearances

    @property
    def clearance_m(self) -> float:
        return min(self.clearance.wall_gap_m, self.clearance.floor_gap_m)

    def report(self) -> dict:
        return {
            "joints_kuka_deg": np.rad2deg(self.joints * SIGNS + OFFSETS_RAD).tolist(),
            "tilt_deg": self.tilt_deg,
            "position_error_m": self.position_error_m,
            "orientation_error_rad": self.orientation_error_rad,
            **self.clearance.report(),
            "branch": list(self.tag),
        }


def _solve_contact(contact: np.ndarray, settings: dict, rng: np.random.Generator):
    dh = legacy_dh()
    limit_low, limit_high = coursework_joint_bounds()
    margin = np.deg2rad(settings["joint_margin_deg"])
    lower, upper = limit_low + margin, limit_high - margin
    center = (lower + upper) / 2
    dedup = np.deg2rad(settings["solution_dedup_deg"])
    low_tilt, high_tilt = settings["tilt_range_deg"]
    tilt_angles = np.arange(low_tilt, high_tilt + 1, settings["tilt_step_deg"])
    had_pose = False
    checked = 0
    poses = []
    for tilt in tilt_angles:
        wanted, _ = flange_target(contact, tilt, settings)
        seeds = []
        for angles, tag in _position_seeds(wanted, dh):
            had_pose = True
            bounded = center + wrapped_joint_delta(angles - center)
            if np.all((bounded >= lower) & (bounded <= upper)):
                seeds.append((bounded, tag))
        if not seeds:
            continue
        order = rng.permutation(len(seeds))
        solved = []
        for index in range(max(len(seeds), settings["minimum_seed_count"])):
            start, tag = seeds[order[index % len(seeds)]]
            if index >= len(seeds):
                start = start + rng.normal(0, 1e-10, size=6)
            result = pose_ik(
                wanted, q0=start, n_restarts=0, dh=dh, joint_bounds=(lower, upper),
                position_tolerance_m=settings["position_tolerance_m"],
                orientation_tolerance_rad=settings["orientation_tolerance_rad"],
            )
            checked += 1
            q = result.joints_rad
            if not result.success or any(np.max(np.abs(wrapped_joint_delta(q - other))) < dedup for other in solved):
                continue
            solved.append(q)
            poses.append((q, tag, float(tilt), result.translation_error_m,
                          result.orientation_error_rad))
    return poses, had_pose, checked


def _check_clearance(solved, settings):
    poses, had_pose, checked = solved
    best_rejected = None
    valid = []
    for pose in poses:
        candidate = Candidate(*pose, plane_clearances(pose[0], settings))
        if candidate.clearance_m >= settings["clearance_margin_m"]:
            valid.append(candidate)
        elif best_rejected is None or candidate.clearance_m > best_rejected.clearance_m:
            best_rejected = candidate
    if valid:
        reason = "candidate"
    elif best_rejected is not None:
        reason = "clearance"
    elif had_pose and checked == 0:
        reason = "joint_limit"
    else:
        reason = "no_ik_solution"
    return valid, best_rejected, reason, checked


def contact_candidates(contact: np.ndarray, settings: dict, rng: np.random.Generator):
    return _check_clearance(_solve_contact(contact, settings, rng), settings)


def joint_velocity_limits() -> np.ndarray:
    """Vendored KUKA A1 through A6 limits in radians per second."""
    return np.array([joint.velocity_rad_s for joint in load_kuka().joints])


def velocity_fractions(delta_rad: np.ndarray, settings: dict) -> np.ndarray:
    """Absolute interval-average rates divided by the unscaled joint limits."""
    speed, spacing = settings["roller_speed_m_s"], settings["sample_spacing_m"]
    if not (speed > 0 and spacing > 0 and 0 < settings["velocity_margin"] <= 1):
        raise ValueError("Require positive speed and spacing and a velocity margin in (0, 1]")
    return np.abs(delta_rad) / spacing * speed / joint_velocity_limits()


def select_continuous_path(rungs: list[list[Candidate]], settings: dict) -> dict[int, Candidate]:
    """Minimize stored joint travel over mechanically bounded, velocity-checked edges."""
    return _select_path(rungs, settings)


def _select_path(rungs, settings, *, historical_wrapping=False):
    selected = {}
    blocks = []
    costs = None
    for index, candidates in enumerate(rungs):
        if not candidates:
            _backtrack(blocks, costs, selected)
            blocks, costs = [], None
            continue
        if not blocks:
            blocks.append((index, candidates, None))
            costs = np.zeros(len(candidates))
            continue
        before = blocks[-1][1]
        previous_angles = np.stack([candidate.joints for candidate in before])
        current_angles = np.stack([candidate.joints for candidate in candidates])
        delta = current_angles[None, :, :] - previous_angles[:, None, :]
        travel = wrapped_joint_delta(delta) if historical_wrapping else delta
        allowed = np.all(velocity_fractions(travel, settings) <= settings["velocity_margin"], axis=2)
        edges = np.where(allowed, np.sum(travel**2, axis=2) + costs[:, None], np.inf)
        parent = np.argmin(edges, axis=0)
        costs_next = edges[parent, np.arange(len(candidates))]
        if not np.any(np.isfinite(costs_next)):
            _backtrack(blocks, costs, selected)
            blocks, costs = [], None
            continue
        blocks.append((index, candidates, parent))
        costs = costs_next
    _backtrack(blocks, costs, selected)
    return selected


def _backtrack(blocks, costs, selected) -> None:
    if not blocks:
        return
    choice = int(np.argmin(costs))
    for index, candidates, parent in reversed(blocks):
        selected[index] = candidates[choice]
        if parent is not None:
            choice = parent[choice]


def describe_stroke_runs(rows: list[dict]) -> dict:
    """Summarize sampled runs and breaks using one-based stroke sample numbers."""
    accepted = (index for index, row in enumerate(rows) if row["reason"] == "feasible")
    segments = []
    for _, run in groupby(enumerate(accepted), key=lambda item: item[1] - item[0]):
        indices = [index for _, index in run]
        contacts = np.array([rows[index]["contact_m"] for index in indices])
        segments.append({
            "first_sample": indices[0] + 1,
            "last_sample": indices[-1] + 1,
            "sample_count": len(indices),
            "start_contact_m": contacts[0].tolist(),
            "end_contact_m": contacts[-1].tolist(),
            "length_m": float(np.linalg.norm(np.diff(contacts, axis=0), axis=1).sum()),
        })
    breaks = [
        {"sample": index, "contact_m": row["contact_m"]}
        for index, row in enumerate(rows, start=1) if row["reason"] == "continuity"
    ]
    return {"segments": segments, "continuity_breaks": breaks}


def check_stroke(task) -> dict:
    settings, samples, seed = task
    (stroke,) = check_stroke_variants(([settings], samples, seed))
    return stroke


def check_stroke_variants(task) -> list[dict]:
    """Reuse identical IK results across cases differing only in bracket length or speed."""
    variants, samples, seed = task
    rng = np.random.default_rng(seed)
    solutions = [_solve_contact(sample, variants[0], rng) for sample in samples]
    return [
        _summarize_stroke(settings, samples, [_check_clearance(pose, settings) for pose in solutions])
        for settings in variants
    ]


def audit_stored_coordinates(positions, settings):
    """Check stored KUKA coordinates in degrees, with None marking missing samples."""
    indices = [i for i, q in enumerate(positions) if q is not None]
    pairs = [i for i in indices if i + 1 < len(positions) and positions[i + 1] is not None]
    joints = np.asarray([positions[i] for i in indices]).reshape(-1, 6)
    lower, upper = np.rad2deg(load_kuka().position_limits_rad).T
    margins = np.minimum(joints - lower, upper - joints)
    deltas = np.asarray([np.subtract(positions[i + 1], positions[i]) for i in pairs]).reshape(-1, 6)
    fractions = velocity_fractions(np.deg2rad(deltas), settings)
    hidden = np.flatnonzero(np.any(np.abs(deltas) > 180.0, axis=1))
    # Degree conversion can introduce roundoff at an exact bound.
    limit_failures = np.flatnonzero(np.any(margins < settings["joint_margin_deg"] - 1e-10, axis=1))
    speed_failures = np.flatnonzero(np.any(fractions > settings["velocity_margin"] + 1e-12, axis=1))
    return {
        "accepted_poses": len(indices),
        "adjacent_intervals": len(pairs),
        "wraparound_intervals": [pairs[i] + 1 for i in hidden],
        "joint_margin_violations": [indices[i] + 1 for i in limit_failures],
        "velocity_violations": [pairs[i] + 1 for i in speed_failures],
        "peak_velocity_fraction": float(fractions.max()) if len(pairs) else None,
        "minimum_joint_margin_deg": float(margins.min()) if len(indices) else None,
    }


def _summarize_stroke(settings, samples, studied) -> dict:
    rungs = [entry[0] for entry in studied]
    selected = select_continuous_path(rungs, settings)
    historical = _select_path(rungs, settings, historical_wrapping=True)
    historical_positions = [
        np.rad2deg(historical[i].joints * SIGNS + OFFSETS_RAD).tolist() if i in historical else None
        for i in range(len(rungs))
    ]
    rows = []
    for index, (sample, (candidates, rejected, reason, solve_count)) in enumerate(zip(samples, studied, strict=True)):
        solution = selected.get(index)
        display = rejected if not candidates else max(candidates, key=lambda item: item.clearance_m)
        rows.append({
            "contact_m": sample.tolist(),
            "reason": "feasible" if solution else "continuity" if candidates else reason,
            "seed_solves": solve_count,
            "solution": solution.report() if solution else None,
            "diagnostic_candidate": display.report() if display and not solution else None,
        })
    intervals = sorted(k for k in selected if k + 1 in selected)
    deltas = np.array([selected[k + 1].joints - selected[k].joints for k in intervals]).reshape(-1, 6)
    steps = np.rad2deg(np.max(np.abs(deltas), axis=1))
    fractions = velocity_fractions(deltas, settings)
    peaks = {}
    for axis in range(6):
        peak = None
        if intervals:
            i = int(np.argmax(fractions[:, axis]))
            k = intervals[i]
            peak = {
                "fraction": float(fractions[i, axis]),
                "from_sample": k + 1,
                "to_sample": k + 2,
                "from_z_m": float(samples[k, 2]),
                "to_z_m": float(samples[k + 1, 2]),
            }
        peaks[f"A{axis + 1}"] = peak
    wrist = min(sorted(selected), key=lambda k: abs(selected[k].joints[4]), default=None)
    return {
        "x_m": float(samples[0, 0]),
        "feasible_samples": len(selected),
        "branch_changes": sum(selected[k].tag != selected[k + 1].tag for k in intervals) if selected else None,
        "max_joint_step_deg": float(max(steps)) if intervals else None,
        "steps_over_reference": int(np.count_nonzero(steps > settings["diagnostic_joint_step_deg"])),
        "peak_velocity_by_joint": peaks,
        "minimum_abs_a5_deg": abs(float(np.rad2deg(selected[wrist].joints[4]))) if wrist is not None else None,
        "minimum_abs_a5_sample": wrist + 1 if wrist is not None else None,
        "minimum_abs_a5_z_m": float(samples[wrist, 2]) if wrist is not None else None,
        "minimum_clearance_m": min((c.clearance_m for c in selected.values()), default=None),
        "reviewed_wrapped_audit": audit_stored_coordinates(historical_positions, settings),
        **describe_stroke_runs(rows),
        "rows": rows,
    }
