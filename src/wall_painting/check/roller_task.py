"""Sampled roller feasibility with full-pose IK and conservative capsules."""

from __future__ import annotations

from dataclasses import dataclass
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


def plane_clearances(q_dh: np.ndarray, roller_axis: np.ndarray, settings: dict):
    """Check moving links and the non-roller tool shaft against both planes."""
    model = load_kuka()
    q_kuka = q_dh * SIGNS + OFFSETS_RAD
    joints = model.chain_frames(q_kuka)[:, :3, 3]
    # The anchored base is excluded from floor clearance. Moving links start at A1.
    points = np.vstack((joints[1:], roller_axis))
    radii = np.array([*settings["link_radii_m"], settings["tool_radius_m"]])
    wall = float(np.min(settings["wall_y_m"] - np.maximum(points[:-1, 1], points[1:, 1]) - radii))
    floor = float(np.min(np.minimum(points[:-1, 2], points[1:, 2]) - settings["floor_z_m"] - radii))
    # The roller makes contact with the wall, but its lower rim still clears the floor.
    floor = min(floor, float(roller_axis[2] - settings["floor_z_m"] - settings["roller_radius_m"]))
    return wall, floor, points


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
    wall_gap_m: float
    floor_gap_m: float
    points: np.ndarray

    @property
    def clearance_m(self) -> float:
        return min(self.wall_gap_m, self.floor_gap_m)

    def report(self) -> dict:
        return {
            "joints_kuka_deg": np.rad2deg(self.joints * SIGNS + OFFSETS_RAD).tolist(),
            "tilt_deg": self.tilt_deg,
            "position_error_m": self.position_error_m,
            "orientation_error_rad": self.orientation_error_rad,
            "wall_gap_m": self.wall_gap_m,
            "floor_gap_m": self.floor_gap_m,
            "chain_m": self.points.tolist(),
            "branch": list(self.tag),
        }


def contact_candidates(contact: np.ndarray, settings: dict, rng: np.random.Generator):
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
    best_rejected = None
    valid = []
    for tilt in tilt_angles:
        wanted, axis = flange_target(contact, tilt, settings)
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
            wall_gap, floor_gap, points = plane_clearances(q, axis, settings)
            candidate = Candidate(q, tag, float(tilt), result.translation_error_m,
                                  result.orientation_error_rad, wall_gap, floor_gap, points)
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


def select_continuous_path(rungs: list[list[Candidate]], maximum_step_rad: float) -> dict[int, Candidate]:
    """Solve each stroke's connected runs. Infeasible or disconnected samples break a run."""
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
        changes = np.abs(wrapped_joint_delta(current_angles[None, :, :] - previous_angles[:, None, :]))
        edges = np.where(np.max(changes, axis=2) <= maximum_step_rad,
                         np.sum(changes**2, axis=2) + costs[:, None], np.inf)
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


def check_stroke(task) -> dict:
    settings, samples, seed = task
    rng = np.random.default_rng(seed)
    studied = [contact_candidates(sample, settings, rng) for sample in samples]
    step = np.deg2rad(settings["maximum_joint_step_deg"])
    selected = select_continuous_path([entry[0] for entry in studied], step)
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
    connected = [(selected[k], selected[k + 1]) for k in selected if k + 1 in selected]
    steps = [np.max(np.abs(wrapped_joint_delta(b.joints - a.joints))) for a, b in connected]
    return {
        "x_m": float(samples[0, 0]),
        "feasible_samples": len(selected),
        "branch_changes": sum(a.tag != b.tag for a, b in connected) if selected else None,
        "max_joint_step_deg": float(np.rad2deg(max(steps))) if steps else None,
        "minimum_abs_a5_deg": min(abs(float(np.rad2deg(c.joints[4]))) for c in selected.values()) if selected else None,
        "minimum_clearance_m": min(c.clearance_m for c in selected.values()) if selected else None,
        "rows": rows,
    }
