"""Deterministic *logical* wall-painting task simulator.

No physical actuator, robot trajectory, force or paint deposition is simulated.
Times below are synthetic scenario parameters, NOT measured controller latency.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any
import numpy as np

from .coverage import Wall, raster_path, idealized_coverage


@dataclass(frozen=True)
class TaskSettings:
    stroke_width_m: float = 0.2
    sample_step_m: float = 0.1
    refill_after_strokes: int = 2
    virtual_sample_interval_s: float = 0.15
    virtual_refill_duration_s: float = 6.0
    virtual_move_duration_s: float = 1.0
    virtual_recovery_duration_s: float = 2.0

    def __post_init__(self) -> None:
        fields = [self.stroke_width_m, self.sample_step_m, self.virtual_sample_interval_s,
                  self.virtual_refill_duration_s, self.virtual_move_duration_s,
                  self.virtual_recovery_duration_s]
        if not np.all(np.isfinite(fields)) or any(v <= 0 for v in fields):
            raise ValueError('All task distances and illustrative durations must be positive and finite')
        if not isinstance(self.refill_after_strokes, int) or self.refill_after_strokes < 1:
            raise ValueError('refill_after_strokes must be a positive integer')


@dataclass
class TaskResult:
    status: str
    events: list[dict[str, Any]]
    completed_waypoint_ids: list[int]
    total_waypoints: int
    expected_strokes: int
    completed_strokes: int
    coverage_fraction: float
    virtual_elapsed_s: float
    fault_injected: bool
    recovery_occurred: bool
    virtual_recovery_s: float | None

    def metrics(self) -> dict[str, Any]:
        return {
            'status': self.status,
            'waypoints_completed': len(self.completed_waypoint_ids),
            'waypoints_total': self.total_waypoints,
            'unique_waypoints_executed': len(set(self.completed_waypoint_ids)),
            'duplicate_waypoints': len(self.completed_waypoint_ids) - len(set(self.completed_waypoint_ids)),
            'strokes_completed': self.completed_strokes,
            'strokes_total': self.expected_strokes,
            'idealized_coverage_fraction': round(self.coverage_fraction, 6),
            'virtual_elapsed_s': round(self.virtual_elapsed_s, 3),
            'injected_fault': self.fault_injected,
            'recovery_occurred': self.recovery_occurred,
            'virtual_recovery_s': self.virtual_recovery_s,
            'virtual_clock_not_wall_time': True,
            'not_actual_robot_execution': True,
        }


def simulate_task(
    wall: Wall | None = None,
    settings: TaskSettings | None = None,
    fault_at_waypoint: int | None = None,
    recover: bool = True,
) -> TaskResult:
    """Simulate task states and commit a waypoint only once.

    Injected localization-loss occurs BEFORE processing the requested sample.
    With recovery disabled, the simulated controller stops safely at that sample.
    With recovery enabled, the same pending sample is retried after a virtual delay.
    Progress is committed only after a PAINT_SAMPLE event (logical ledger).
    """
    wall = wall or Wall()
    settings = settings or TaskSettings()
    path = raster_path(wall, settings.stroke_width_m, settings.sample_step_m)
    n_points = len(path)
    if fault_at_waypoint is not None and (
        isinstance(fault_at_waypoint, bool) or not isinstance(fault_at_waypoint, int)
        or not 0 <= fault_at_waypoint < n_points
    ):
        raise ValueError('fault_at_waypoint must be a valid 0-based waypoint index')

    stroke_starts = [0] + [i for i in range(1, n_points) if not np.isclose(path[i, 0], path[i - 1, 0])]
    stroke_ends = stroke_starts[1:] + [n_points]
    n_strokes = len(stroke_starts)

    log: list[dict[str, Any]] = []
    clock_s = 0.0
    ledger: set[int] = set()
    completed: list[int] = []
    stopped = False
    had_fault = False
    did_recover = False
    completed_strokes = 0
    recovery_elapsed: float | None = None

    def emit(kind: str, *, duration: float = 0.0, **details: Any) -> None:
        nonlocal clock_s
        if duration < 0:
            raise ValueError('Virtual duration cannot be negative')
        log.append({'at_virtual_s': round(clock_s, 3), 'state': kind, **details})
        clock_s += duration

    emit('INIT', notes='Synthetic state-machine run; not actuator execution')
    for stroke_id, (start, stop) in enumerate(zip(stroke_starts, stroke_ends)):
        if stroke_id % settings.refill_after_strokes == 0:
            emit('MOVE_TO_PAINT', duration=settings.virtual_move_duration_s,
                 stroke_id=stroke_id)
            emit('REFILL', duration=settings.virtual_refill_duration_s,
                 stroke_id=stroke_id, notes='Logical paint-refill event; no hardware')
        emit('APPROACH', duration=settings.virtual_move_duration_s, stroke_id=stroke_id)
        for waypoint_id in range(start, stop):
            if waypoint_id == fault_at_waypoint and not had_fault:
                had_fault = True
                emit('SAFE_STOP', waypoint_id=waypoint_id,
                     reason='Injected localization-loss scenario')
                if not recover:
                    stopped = True
                    break
                emit('RECOVERY', duration=settings.virtual_recovery_duration_s,
                     waypoint_id=waypoint_id, notes='Synthetic recovery, no physical motion')
                recovery_elapsed = round(settings.virtual_recovery_duration_s, 3)
                did_recover = True
                emit('RESUME', waypoint_id=waypoint_id)
            if waypoint_id in ledger:
                # This is an invariant of the completed-waypoint ledger.
                raise RuntimeError(f'Duplicate waypoint commit attempted: {waypoint_id}')
            ledger.add(waypoint_id)
            completed.append(waypoint_id)
            emit('PAINT_SAMPLE', duration=settings.virtual_sample_interval_s,
                 waypoint_id=waypoint_id, stroke_id=stroke_id,
                 wall_xyz_m=[round(float(v), 5) for v in path[waypoint_id]])
        if stopped:
            break
        completed_strokes += 1
        emit('RETRACT', duration=settings.virtual_move_duration_s, stroke_id=stroke_id)
    if not stopped:
        emit('COMPLETE', notes='Logical task complete, not a painted real wall')
    executed = path[completed] if completed else np.empty((0, 3))
    _, ratio = idealized_coverage(wall, executed, settings.stroke_width_m)
    return TaskResult('SAFE_STOP' if stopped else 'COMPLETE', log, completed,
                      n_points, n_strokes, completed_strokes, ratio,
                      round(clock_s, 3), had_fault, did_recover, recovery_elapsed)
