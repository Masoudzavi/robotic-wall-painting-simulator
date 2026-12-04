import numpy as np
import pytest
from wall_painting.coverage import Wall, raster_path
from wall_painting.tracking import position_only_joint_samples
from wall_painting.kinematics import forward_kinematics


def test_coursework_wall_position_only_track():
    path=raster_path(Wall())
    output=position_only_joint_samples(path)
    assert output.joint_samples_rad.shape==(116,6)
    assert output.position_errors_m.shape==(116,)
    assert output.achieved_sample_count==116
    assert output.all_positions_reached
    assert output.largest_absolute_joint_step_rad<.5  # sampled differences, not physical velocity
    np.testing.assert_allclose(forward_kinematics(output.joint_samples_rad[0])[:3,3],path[0],atol=.001)
    np.testing.assert_allclose(forward_kinematics(output.joint_samples_rad[-1])[:3,3],path[-1],atol=.001)


def test_tracking_rejects_bad_inputs():
    with pytest.raises(ValueError):position_only_joint_samples(np.zeros((0,3)))
    with pytest.raises(ValueError):position_only_joint_samples(np.ones((3,2)))
