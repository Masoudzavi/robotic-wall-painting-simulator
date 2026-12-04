import numpy as np
import pytest
from wall_painting.kinematics import forward_kinematics
from wall_painting.pose_ik import pose_ik


def test_full_pose_ik_on_fk_generated_pose():
    original = np.array([.25, -.4, .6, .2, .3, -.25])
    pose = forward_kinematics(original)
    sol = pose_ik(pose, q0=original + .03, n_restarts=0)
    assert sol.success
    assert sol.translation_error_m < 1e-4
    assert sol.orientation_error_rad < 1e-3


def test_pose_ik_rejects_invalid_transform():
    with pytest.raises(ValueError): pose_ik(np.ones((4,4)))
    with pytest.raises(ValueError): pose_ik(np.eye(3))
