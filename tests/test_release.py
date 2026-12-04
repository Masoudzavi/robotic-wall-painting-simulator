import json
from pathlib import Path
from wall_painting.release import build


def test_release_generates_publication_assets(tmp_path: Path):
    report = build(tmp_path, reachability_samples=2)
    assert report['raster_waypoint_count'] == 116
    assert report['position_only_joint_samples']['waypoints_within_position_tolerance'] == 116
    assert report['sparse_waypoint_ik']['checked_sample_waypoints'] == 2
    assert report['logic_task_scenarios']['fault_and_resume']['duplicate_waypoints'] == 0
    for name in ['media/simulation_overview.png', 'media/task_scenarios.png',
                 'media/coverage_animation.gif', 'media/position_ik_robot_animation.gif', 'data/metrics.json',
                 'data/waypoints.csv', 'data/position_ik_joint_samples.csv', 'data/task_event_log.json']:
        assert (tmp_path / name).is_file()
        assert (tmp_path / name).stat().st_size > 50
    on_disk = json.loads((tmp_path/'data/metrics.json').read_text())
    assert on_disk['logic_task_scenarios']['fault_and_halt']['status'] == 'SAFE_STOP'
