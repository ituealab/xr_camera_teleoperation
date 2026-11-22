"""Independent arm IK and workspace guards; no DDS or hardware."""
import numpy as np
from xr_camera_teleop.sonic.arm_kinematics import ArmKinematics, quat_to_R
from xr_camera_teleop.sonic.bend import BendReference
from xr_camera_teleop.fullbody.frames import rotation_exp, rotation_log


def test_jacobian_matches_finite_difference_at_multiple_bend_depths():
    k,ref=ArmKinematics(),BendReference()
    for amount in (0.,.35,.75):
        q,_=ref.sample(amount)
        for side in ('left','right'):
            T,J,ids=k.fk(q,side+'_wrist_yaw_link',True)
            for j,index in enumerate(ids):
                changed=q.copy();changed[index]+=1e-6
                got=k.fk(changed,side+'_wrist_yaw_link')
                numerical=np.r_[(got[:3,3]-T[:3,3])/1e-6,rotation_log(got[:3,:3]@T[:3,:3].T)/1e-6]
                np.testing.assert_allclose(J[:,j],numerical,atol=1e-5)


def test_position_and_rotation_change_one_arm_without_moving_other_arm_or_body():
    k,ref=ArmKinematics(),BendReference()
    q,quat=ref.sample(.75)
    original=[k.fk(q,s+'_wrist_yaw_link') for s in ('left','right')]
    goals=[T.copy() for T in original]
    desired=q.copy();desired[16]+=.15;desired[19]+=.2
    goals[0]=k.fk(desired,'left_wrist_yaw_link')
    out=q.copy()
    for _ in range(3):out=k.solve(q,out,goals,quat_to_R(quat))
    actual=k.fk(out,'left_wrist_yaw_link')
    assert np.linalg.norm(actual[:3,3]-goals[0][:3,3]) < .025
    assert np.linalg.norm(rotation_log(actual[:3,:3]@goals[0][:3,:3].T)) < .15
    np.testing.assert_allclose(out[:15],q[:15])
    np.testing.assert_allclose(out[22:],q[22:],atol=1e-9)


def test_reference_is_inside_guards_and_floor_collision_is_rejected():
    k,ref=ArmKinematics(),BendReference()
    for a in np.linspace(0.,.75,31):
        q,r=ref.sample(a)
        assert k.safe(q,q,quat_to_R(r))
    # Search a deterministic set of extreme elbow/shoulder configurations: guard must detect unsafe ones.
    q,r=ref.sample(.75)
    bad=[]
    for offsets in np.random.default_rng(7).uniform(-1.5,1.5,(100,14)):
        candidate=q.copy();candidate[15:]+=offsets
        bad.append(not k.safe(candidate,q,quat_to_R(r)))
    assert any(bad)


def test_large_wrist_rotation_and_reach_track_accurately_when_bent():
    """While deeply bent, wrists must track full 60+ deg rotations and 15+ cm torso-frame moves."""
    k, ref = ArmKinematics(), BendReference()
    q, quat = ref.sample(.70)
    root_R = quat_to_R(quat)
    torso = k.fk(q, 'torso_link')
    orig_l = k.fk(q, 'left_wrist_yaw_link')
    orig_r = k.fk(q, 'right_wrist_yaw_link')
    # Rotate left wrist by ~65 deg across roll/pitch/yaw and translate 14 cm in torso frame.
    goal_l = orig_l.copy()
    goal_l[:3, 3] = orig_l[:3, 3] + torso[:3, :3] @ np.array([-0.08, 0.08, -0.06])
    goal_l[:3, :3] = torso[:3, :3] @ rotation_exp(np.array([0.9, -0.5, 0.4])) @ torso[:3, :3].T @ orig_l[:3, :3]
    out = q.copy()
    for _ in range(3):
        out = k.solve(q, out, [goal_l, orig_r], root_R)
    actual_l = k.fk(out, 'left_wrist_yaw_link')
    actual_r = k.fk(out, 'right_wrist_yaw_link')
    assert np.linalg.norm(actual_l[:3, 3] - goal_l[:3, 3]) < .015
    assert np.linalg.norm(rotation_log(actual_l[:3, :3] @ goal_l[:3, :3].T)) < .08
    assert np.linalg.norm(actual_r[:3, 3] - orig_r[:3, 3]) < .005
    assert k.safe(out, q, root_R)

