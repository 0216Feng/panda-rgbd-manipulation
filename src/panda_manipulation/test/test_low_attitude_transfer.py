from copy import deepcopy
from types import SimpleNamespace

import pytest
from moveit_msgs.msg import RobotTrajectory
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectoryPoint

from panda_manipulation import low_attitude_transfer as attitude
from panda_manipulation.neutral_pre_place import FIELD as IK


def fixture(duration=20):
    path=RobotTrajectory()
    path.joint_trajectory.joint_names=[f'panda_joint{i}' for i in range(1,8)]
    first,last=JointTrajectoryPoint(positions=[0.]*7),JointTrajectoryPoint(positions=[.1]*7)
    last.time_from_start.sec=duration
    path.joint_trajectory.points=[first,last]
    goal=dict(frame_id='panda_link0',position=dict(x=.5,y=-.3,z=.28),
              orientation=dict(x=1.,y=0.,z=0.,w=0.))
    proof=attitude.metrics(path)
    event=dict(sequence=1,service=attitude.SERVICE,source_phase='APPROACH_WORLD',
        phase='ATTACHED_TRANSFER',mode=2,fraction=1.,executed=False,source_acquisition_report=dict(valid=True),
        service_reason=attitude.PROOF,errors=[],source_validation_errors=[],
        request=dict(mode=2,phase='ATTACHED_TRANSFER',source_phase='APPROACH_WORLD',
            motion_plan_request=dict(path_constraints=message_to_ordereddict(attitude.constraint(goal)))),
        **{attitude.FIELD:deepcopy(proof)})
    row=dict(stage='transfer',executed=False,private_prediction_sequence=1,success=duration<=40,
             **{attitude.FIELD:proof,IK:dict(goal=goal)})
    if duration>40:
        row['reason']='; '.join(attitude.refusals(proof))
    return row,[event]


@pytest.mark.parametrize('damage',[None,'axis','proof','source','reason','digest'])
def test_timed_constraint_proof_cannot_be_relabelled(damage):
    row,events=fixture()
    if damage=='axis':
        events[0]['request']['motion_plan_request']['path_constraints']['orientation_constraints'][0]['absolute_z_axis_tolerance']=.2
    elif damage=='proof':
        row[attitude.FIELD]['duration_ns']+=1
    elif damage=='source':
        events[0]['source_validation_errors']=['foreign scene']
    elif damage=='reason':
        events[0]['service_reason']='ordinary plan'
    elif damage=='digest':
        row[attitude.FIELD]['trajectory_sha256']=events[0][attitude.FIELD]['trajectory_sha256']='not-a-digest'
    assert attitude.checked(row,events) is (damage is None)


def test_over_limit_result_is_only_an_unsent_candidate_rejection():
    row,events=fixture(41)
    assert attitude.checked(row,events,rejected=True)
    assert not attitude.checked(row,events)
    row['success']=True
    assert not attitude.checked(row,events,rejected=True)


def test_actual_retiming_uses_the_exact_preview_constraint():
    row,events=fixture()
    operation=SimpleNamespace(audit=dict(preview_passed=True,checks=[row]))
    node=SimpleNamespace(enable_low_attitude_transfer=True,private_loaded_execution=operation,
                         private_prediction_events=events)
    query=RetimeArmTrajectory.Request(phase='ATTACHED_TRANSFER')
    expected=attitude.retime_constraints(node,'ompl_to_pre_place',query)
    assert expected==message_to_ordereddict(query.path_constraints)
    with pytest.raises(ValueError,match='checked calibrated transfer'):
        attitude.retime_constraints(node,'unchecked_transfer',query)


def test_legacy_attitude_reader_does_not_relabel_the_scoped_service():
    from panda_manipulation.loaded_transfer_orientation import readback_errors
    row,events=fixture()
    task=dict(enable_low_attitude_transfer=True,private_prediction_events=events,
              grasp_candidate_prevalidation_results=[dict(loaded_path_checks=[row])])
    assert readback_errors(task)==[]
    assert attitude.readback_errors(task,True)==[]
    events[0]['service']='/evaluate_payload_prediction'
    assert readback_errors(task)
    assert attitude.readback_errors(task,True)
