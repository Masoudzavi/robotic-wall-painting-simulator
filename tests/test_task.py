import pytest
from wall_painting.task import TaskSettings, simulate_task


def test_clean_simulation_no_repeated_waypoints():
    result = simulate_task()
    metrics = result.metrics()
    assert result.status == 'COMPLETE'
    assert metrics['waypoints_completed'] == 116
    assert metrics['duplicate_waypoints'] == 0
    assert metrics['strokes_completed'] == 4
    assert result.coverage_fraction == pytest.approx(1)
    assert sum(e['state']=='REFILL' for e in result.events) == 2


def test_fault_recovery_resumes_same_uncommitted_waypoint():
    baseline = simulate_task()
    result = simulate_task(fault_at_waypoint=48, recover=True)
    assert result.recovery_occurred
    assert result.completed_waypoint_ids == baseline.completed_waypoint_ids
    assert result.metrics()['duplicate_waypoints'] == 0
    assert result.virtual_recovery_s == pytest.approx(2)
    assert result.coverage_fraction == pytest.approx(1)
    stop_index = next(i for i,e in enumerate(result.events) if e['state']=='SAFE_STOP')
    assert result.events[stop_index]['waypoint_id'] == 48
    assert next(e for e in result.events[stop_index:] if e['state']=='PAINT_SAMPLE')['waypoint_id'] == 48


def test_fault_without_recovery_safe_stop():
    result = simulate_task(fault_at_waypoint=35, recover=False)
    assert result.status == 'SAFE_STOP'
    assert result.completed_waypoint_ids == list(range(35))
    assert result.coverage_fraction < 1
    assert result.metrics()['duplicate_waypoints'] == 0
    assert all(e['state']!='COMPLETE' for e in result.events)


def test_fault_at_first_waypoint_commits_none():
    r = simulate_task(fault_at_waypoint=0, recover=False)
    assert r.completed_waypoint_ids == []
    assert r.coverage_fraction == 0


def test_invalid_fault_index_rejected():
    with pytest.raises(ValueError): simulate_task(fault_at_waypoint=999)


def test_task_settings_rejected():
    with pytest.raises(ValueError): TaskSettings(refill_after_strokes=0)
    with pytest.raises(ValueError): TaskSettings(virtual_sample_interval_s=-2)
