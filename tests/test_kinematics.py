import numpy as np
import pytest
from wall_painting.kinematics import LEGACY_DH_SI, dh_transform, forward_kinematics, joint_positions, geometric_jacobian
from wall_painting.ik import position_ik
from wall_painting.trajectory import cubic_joint_trajectory


def test_unit_conversion_from_original_mm():
    assert LEGACY_DH_SI[0,0]==pytest.approx(0.175)
    assert LEGACY_DH_SI[3,2]==pytest.approx(1.635)
    assert LEGACY_DH_SI[5,2]==pytest.approx(0.453)

def test_dh_identity_when_zero():
    np.testing.assert_allclose(dh_transform(0,0,0,0),np.eye(4),atol=1e-12)

def test_fk_zero_independent_expected_position():
    # Hand-derived after standard DH convention, confirms no hidden mm -> m error.
    expected = np.array([1.515,0.,-1.513])
    np.testing.assert_allclose(forward_kinematics(np.zeros(6))[:3,3],expected,atol=1e-10)

def test_fk_rotation_is_orthogonal():
    q=np.array([.25,-.7,.8,-.2,.1,.5])
    r=forward_kinematics(q)[:3,:3]
    np.testing.assert_allclose(r.T@r,np.eye(3),atol=1e-11)
    assert np.linalg.det(r)==pytest.approx(1.,abs=1e-11)

def test_six_links_and_base():
    assert joint_positions(np.zeros(6)).shape==(7,3)

def test_jacobian_matches_finite_difference():
    q=np.array([.4,-.3,.8,.5,-.7,.2]);eps=1e-6
    j=geometric_jacobian(q)[:3]
    fd=np.empty((3,6))
    for i in range(6):
        p=q.copy();m=q.copy();p[i]+=eps;m[i]-=eps
        fd[:,i]=(forward_kinematics(p)[:3,3]-forward_kinematics(m)[:3,3])/(2*eps)
    np.testing.assert_allclose(j,fd,atol=1e-7)

def test_position_only_ik_reaches_known_fk_pose():
    q=np.array([.4,-.3,.8,.5,-.7,.2])
    target=forward_kinematics(q)[:3,3]
    out=position_ik(target,q0=q+.06,n_restarts=0)
    assert out.success
    assert out.residual_m < 1e-4

def test_bad_q_is_rejected():
    with pytest.raises(ValueError):forward_kinematics([1,2,3])

def test_cubic_endpoint_constraints():
    q0=np.array([0.,1.,2.]);q1=np.array([.6,-.5,1.2])
    t,q,vel=cubic_joint_trajectory(q0,q1,duration_s=3.,samples=75)
    np.testing.assert_allclose(q[0],q0,atol=1e-12)
    np.testing.assert_allclose(q[-1],q1,atol=1e-12)
    np.testing.assert_allclose(vel[0],0,atol=1e-12)
    np.testing.assert_allclose(vel[-1],0,atol=1e-12)
    assert t[-1] == pytest.approx(3.)
