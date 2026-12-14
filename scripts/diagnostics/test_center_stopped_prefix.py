from copy import deepcopy
from pathlib import Path
import pytest
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from panda_manipulation.carry_time_law import ARM,set_time
from audit_center_stopped_prefix import chord_proof,stopped_prefix
from run_stopped_prefix_admission import command


def fixture():
    path=RobotTrajectory();path.joint_trajectory.joint_names=ARM
    for i in range(400):
        p=JointTrajectoryPoint(positions=[i*.001]*7,velocities=[.05 if 0<i<399 else 0.]*7,accelerations=[0.]*7)
        set_time(p,i*20_000_000);path.joint_trajectory.points.append(p)
    return path


def test_exact_prefix_and_bounded_stop():
    a=fixture();before=deepcopy(a);b,r=stopped_prefix(a,3_800_000_000)
    assert a==before and r['unchanged_ns']==4_000_000_000 and r['duration_ns']==8_000_000_000
    assert b.joint_trajectory.points[:201]==a.joint_trajectory.points[:201]
    assert not any(b.joint_trajectory.points[-1].velocities+b.joint_trajectory.points[-1].accelerations)
    assert chord_proof(a,b,200)['maximum_brake_curve_separation_rad']<1e-12
    b.joint_trajectory.points[201].velocities[0]=-1.
    with pytest.raises(ValueError):chord_proof(a,b,200)


def test_no_truncation_before_required_motion():
    with pytest.raises(ValueError):stopped_prefix(fixture(),7_100_000_000)


def test_admission_arms_share_geometry_and_command():
    a,b=[command(Path('test'),k,Path('fixture.json'),'0'*64) for k in ('stock','effort')]
    assert [i for i,(x,y) in enumerate(zip(a,b,strict=True)) if x!=y]==[a.index('--output-dir')+1,a.index('--gripper-execution-policy')+1]
    assert '--stopped-prefix-file' in a


def test_historical_guess_is_pose_scoped_and_not_a_motion_goal():
    from panda_manipulation.stopped_prefix_probe import seed_for
    from panda_manipulation.grasp_standoff import PAD_CASE_ID
    pose=dict(frame_id='panda_link0',position=dict(x=.55,y=.0,z=.15),orientation=dict(x=1.,y=0.,z=0.,w=0.))
    q=[0.,-.78,0.,-2.35,0.,1.57,.78]
    f=dict(candidate_id=PAD_CASE_ID,pick_seed=dict(arm=q,pose=pose))
    c=dict(candidate_id=PAD_CASE_ID,grasp_pose=deepcopy(pose))
    assert seed_for(f,c)==q and seed_for(f,c) is not q
    c['grasp_pose']['position']['x']+=.003
    with pytest.raises(ValueError):seed_for(f,c)
    with pytest.raises(ValueError):seed_for(f,dict(candidate_id='other',grasp_pose=pose))


def test_chord_proof_rejects_translated_knots():
    a=fixture();b,r=stopped_prefix(a,3_800_000_000)
    b.joint_trajectory.points[-1].positions[0]+=.01
    with pytest.raises(ValueError,match='endpoints differ'):chord_proof(a,b,r['cut_knot'])


def test_connection_window_must_be_subset_of_historical_and_live_windows():
    from panda_manipulation.stopped_prefix_probe import connection_for,PAD_CASE_ID
    pose=dict(frame_id='panda_link0',position=dict(x=.55,y=0.,z=.15),orientation=dict(x=1.,y=0.,z=0.,w=0.))
    q=[0.,-.78,0.,-2.35,0.,1.57,.78];goal=q.copy();goal[0]=.00198
    f=dict(candidate_id=PAD_CASE_ID,pick_seed=dict(arm=q,pose=pose),connection_endpoint=dict(arm=q,original_goal=goal))
    c=dict(candidate_id=PAD_CASE_ID,grasp_pose=pose)
    assert connection_for(f,c,goal)==(q,.00001)
    outside=goal.copy();outside[0]=.001995
    with pytest.raises(ValueError):connection_for(f,c,outside)
    f['connection_endpoint']['original_goal']=outside
    with pytest.raises(ValueError):connection_for(f,c,goal)


def test_full_task_hand_pair_without_frozen_prefix():
    from run_center_pad_pair import hand_command
    stock,effort=[hand_command(Path('root'),k,Path('clock.json')) for k in ('stock','effort')]
    assert [i for i,(x,y) in enumerate(zip(stock,effort,strict=True)) if x!=y]==[stock.index('--output-dir')+1,
        stock.index('--gripper-execution-policy')+1]
    assert stock[stock.index('--center-pad-case')+1]=='centered' and '--stopped-prefix-file' not in stock
