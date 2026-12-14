import numpy as np
from scipy.spatial.transform import Rotation

from wall_painting.kinematics import forward_kinematics
from wall_painting.model.kuka import load_kuka
from wall_painting.model.legacy import (
    coursework_joint_bounds,
    kuka_to_legacy,
    legacy_dh,
    legacy_to_kuka,
    wrapped_joint_delta,
)


def test_kuka_zero_pose_and_vendor_limits():
    model = load_kuka()
    world_chain = np.eye(4)
    translations = np.zeros(3)
    for joint in model.joints:
        translations += world_chain[:3, :3] @ joint.origin[:3, 3]
        world_chain = world_chain @ joint.origin
    translations += world_chain[:3, :3] @ model.tool0[:3, 3]
    pose = model.forward(np.zeros(6))
    np.testing.assert_allclose(pose[:3, 3], translations, atol=1e-12)
    limits = model.position_limits_rad
    np.testing.assert_allclose(np.rad2deg(limits), [
        [-185, 185], [-175, 60], [-120, 170],
        [-350, 350], [-130, 130], [-350, 350],
    ], rtol=0, atol=1e-5)
    for joint in model.joints:
        reference = model.yaml_limits[joint.name]
        assert joint.velocity_rad_s == reference["max_velocity"]
        assert joint.effort_nm > 0
        assert reference["max_acceleration"] > 0
    assert len(model.link_masses_kg) == 7


def test_full_153_mm_pose_reconciles_200_configurations_and_wrist_flip():
    model = load_kuka()
    lower, upper = model.position_limits_rad.T
    samples = np.random.default_rng(42).uniform(lower, upper, size=(200, 6))
    recorded = legacy_dh()
    extended = legacy_dh(0.453)
    alternate = legacy_dh(alternate_twists=True)
    flipped_rotation = np.diag([-1., -1., 1.])
    extended_errors = []
    alternate_errors = []
    for q in samples:
        frames = model.chain_frames(q)
        for frame in frames:
            rotation = frame[:3, :3]
            np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-12)
            np.testing.assert_allclose(np.linalg.det(rotation), 1.0, atol=1e-12)
        expected = frames[-1]
        q_dh = kuka_to_legacy(q)
        np.testing.assert_allclose(wrapped_joint_delta(legacy_to_kuka(q_dh) - q), 0, atol=1e-12)
        actual = forward_kinematics(q_dh, recorded)
        assert np.linalg.norm(actual[:3, 3] - expected[:3, 3]) < 1e-9
        assert Rotation.from_matrix(actual[:3, :3].T @ expected[:3, :3]).magnitude() < 1e-9
        q_flip = q_dh.copy()
        q_flip[3] += np.pi
        q_flip[4] *= -1
        flipped = forward_kinematics(q_flip, recorded)
        np.testing.assert_allclose(flipped[:3, 3], expected[:3, 3], rtol=0, atol=1e-9)
        assert Rotation.from_matrix(
            (flipped[:3, :3] @ flipped_rotation).T @ expected[:3, :3]
        ).magnitude() < 1e-9
        errors = [
            np.linalg.norm(forward_kinematics(candidate, extended)[:3, 3] - expected[:3, 3])
            for candidate in (q_dh, q_flip)
        ]
        extended_errors.append(min(errors))
        alternate_errors.append(np.linalg.norm(
            forward_kinematics(q_dh, alternate)[:3, 3] - expected[:3, 3]
        ))
    assert np.sqrt(np.mean(np.square(extended_errors))) > 0.1
    assert np.sqrt(np.mean(np.square(alternate_errors))) > 0.1


def test_joint_limit_conversion_preserves_unwrapped_intervals():
    lower, upper = coursework_joint_bounds()
    np.testing.assert_allclose(np.rad2deg(np.stack((lower, upper), axis=1)), [
        [-185, 185], [-60, 175], [-80, 210],
        [-530, 170], [-130, 130], [-350, 350],
    ], rtol=0, atol=1e-5)
