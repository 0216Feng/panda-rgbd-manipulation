from copy import deepcopy
import pytest
from panda_manipulation.ik_consistency import ARM,FINGERS
from panda_manipulation.outside_route import SERVICE,verify_nominal,readback_errors


def fixture():
    events=[];parts=[]
    for i in range(10):
        q=[float(i)]*7
        parts.append(dict(stage='part' if i<4 else 'descent_'+str(i-3),private_prediction_sequence=i+1,success=True))
        events.append(dict(sequence=i+1,executed=False,service=SERVICE,phase='ATTACHED_TRANSFER' if i<4 else 'ATTACHED_DESCENT',
            source_phase='APPROACH_WORLD',fraction=1.,errors=[],source_validation_errors=[],source_acquisition_report=dict(valid=True),
            source_scene_event_sequence=2,service_reason='outside reference spline verified; not executed',
            request=dict(start_state=dict(joint_state=dict(name=ARM+FINGERS,position=q+[.024,.024])),payload=dict(id='target_cube')),
            outside_reference=dict(fields_sha256='a'*64,returned_sha256='a'*64,first=q,last=[float(i+1)]*7)))
    return [dict(stage='transfer',outside_parts=parts[:4],private_prediction_sequence=4),*parts[4:]],events


@pytest.mark.parametrize('damage',['missing','owner','joints','digest','reject'])
def test_nominal_requires_ten_fresh_contiguous_scene_checked_segments(damage):
    checks,events=fixture();verify_nominal(checks,events)
    if damage=='missing':checks[0]['outside_parts'].pop()
    elif damage=='owner':events[8]['source_scene_event_sequence']=3
    elif damage=='joints':events[5]['outside_reference']['last']=[0.]*7
    elif damage=='digest':events[3]['outside_reference']['returned_sha256']='b'*64
    else:events[-1]['errors']=['collision']
    with pytest.raises(ValueError):verify_nominal(checks,events)


def test_missing_final_checks_do_not_qualify():
    task=dict(online_outside_connection=True,private_prediction_events=[],grasp_candidate_prevalidation_results=[],
              arm_timing_events=[],outside_live_events=[],final_state='SUCCESS')
    assert readback_errors(task)
    assert not readback_errors(dict(task,final_state='FAILED'))


def test_dilation_preserves_original_quintic_and_rejects_insufficient_time():
    import numpy as np
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from panda_manipulation.carry_time_law import set_time,time_ns
    from panda_manipulation.outside_time_law import dilate,controls,_eval
    traj=RobotTrajectory();j=traj.joint_trajectory;j.joint_names=list(ARM)
    for i in range(2):
        pt=JointTrajectoryPoint(positions=[i*.0001]*7,velocities=[0.]*7,accelerations=[0.]*7)
        set_time(pt,i*100_000_000);j.points.append(pt)
    caps=np.tile([.06,.02,300.],(7,1))
    new,record=dilate(traj,caps,2.)
    assert record['scale']>1. and record['control_position_bound_rad']<1e-9
    points=new.joint_trajectory.points;original=controls(*j.points,.1)[0]
    for p in points:
        assert p.positions==pytest.approx(_eval(original,time_ns(p)/record['final_ns']),abs=1e-9)
    assert len(points)>2 and list(j.points[0].positions)==[0.]*7
    with pytest.raises(ValueError,match='remaining'):dilate(traj,caps,.1)


def test_shape_comparison_covers_between_knots_and_refuses_different_branches():
    import numpy as np
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from panda_manipulation.carry_time_law import set_time
    from panda_manipulation.outside_time_law import shape_bound
    def make(n,t):
        traj=RobotTrajectory();path=traj.joint_trajectory;path.joint_names=list(ARM)
        for i in range(n+1):
            pt=JointTrajectoryPoint(positions=[i/n]*7,velocities=[0.]*7,accelerations=[0.]*7)
            set_time(pt,i*t);path.points.append(pt)
        return traj
    a=make(3,100000000);b=make(5,110000000)
    assert shape_bound(a,b)['joint_curve_bound_rad']<1e-12
    held=deepcopy(b);last=deepcopy(held.joint_trajectory.points[-1]);set_time(last,560000000)
    held.joint_trajectory.points.append(last)
    assert shape_bound(a,held)['reference_time_linear_pieces']>=1
    with pytest.raises(ValueError):shape_bound(a,held,policy='outside_quintic_chord_hulls_v1')
    p=b.joint_trajectory.points[2];v=np.zeros(7);v[0]=1.;p.velocities=v.tolist()
    with pytest.raises(ValueError):shape_bound(a,b)
    p.velocities=[0.]*7;p.positions=[-.1]*7
    with pytest.raises(ValueError):shape_bound(a,b)
