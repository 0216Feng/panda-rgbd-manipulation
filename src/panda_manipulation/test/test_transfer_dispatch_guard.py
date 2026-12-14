"""Transfer screening cannot promote a refused path or invent controller waits."""

from copy import deepcopy

import pytest

from panda_manipulation import transfer_dispatch_guard as guard
from panda_manipulation.command_clearance import POLICY as CLEARANCE, SCOPE
from panda_manipulation.computation_budget import POLICY as BUDGET, result_readback_errors
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.shared_arm_timing import POLICY, python_readback_errors, response_timing_report
from test_computation_budget import complete
from test_payload_prediction import fixture as prediction_fixture
from test_shared_arm_timing import fixture as timing_fixture


def timing_event():
    phase = 'ATTACHED_TRANSFER'
    _, _, prediction = prediction_fixture(phase)
    _, timing = timing_fixture(phase)
    scene = scene_snapshot(prediction.predicted_scope)
    event = dict(sequence=1, step='cartesian_pre_place_transfer_stage_1_of_4', phase=phase,
                 executed=False, controller_commanded=False, validated_samples=30,
                 wall_time_s=.01, input_trajectory_sha256='a'*64, errors=[],
                 source_expected=scene, source_observed=deepcopy(scene),
                 timing=response_timing_report(timing),
                 clearance=dict(policy=CLEARANCE, scope=SCOPE, sampling_rule='python_joint_distance_0.02',
                                minimum_world_clearance_m=.01, sample_index=0, samples=30, wall_time_s=.01,
                                robot_body='panda_link5', world_object='obstacle_block'))
    return event, timing.trajectory


@pytest.mark.parametrize('seconds,distance,refused', [(40, 4.5, False), (41, 4., True), (39, 4.6, True)])
def test_uses_final_time_and_joint_path_without_changing_the_trajectory(seconds,distance,refused):
    event,path=timing_event()
    last=path.joint_trajectory.points[-1]
    last.time_from_start.sec=seconds
    last.positions=[distance,0.,0.,0.,0.,0.,0.]
    original=deepcopy(path)
    reasons=guard.record_path(event,path)
    assert bool(reasons) is refused
    assert event['transfer_dispatch_guard']['duration_ns']==seconds*10**9
    assert event['transfer_dispatch_guard']['joint_path_rad']==distance
    assert path==original


@pytest.mark.parametrize('damage',[None,'sent','wrong_phase','changed_scene','short','missing_hash','bad_distance'])
def test_only_audited_unsent_refusal_can_route_to_a_bounded_alternative(damage):
    event,path=timing_event()
    path.joint_trajectory.points[-1].time_from_start.sec=60
    event['errors']=guard.record_path(event,path)
    if damage=='sent':event['controller_commanded']=True
    elif damage=='wrong_phase':event['phase']='ATTACHED_DESCENT'
    elif damage=='changed_scene':event['source_observed']['allowed_collision_matrix']['entry_names']=[]
    elif damage=='short':event['transfer_dispatch_guard']['duration_ns']=2*10**9
    elif damage=='missing_hash':event.pop('retimed_trajectory_sha256')
    elif damage=='bad_distance':event['clearance']['minimum_world_clearance_m']=float('nan')
    assert guard.valid_refusal(event,True) is (damage is None)
    assert not guard.valid_refusal(event,False)


def test_refused_path_never_counts_as_a_wait_or_an_executed_command():
    refused,path=timing_event()
    path.joint_trajectory.points[-1].time_from_start.sec=50
    refused['errors']=guard.record_path(refused,path)
    sent,path=timing_event()
    assert not guard.record_path(sent,path)
    sent.update(sequence=2,step='ompl_to_pre_place',executed=True,controller_commanded=True,
                action_status=4,error_code=1,execution_trajectory_sha256=sent['retimed_trajectory_sha256'])
    task=dict(final_state='SUCCESS',enable_transfer_duration_guard=True,arm_timing_policy=POLICY,
        arm_timing_events=[refused,sent],execute_trajectory_action_name='/arm',gripper_action_name='/hand',
        gripper_command_history=[],computation_budget_policy=BUDGET,computation_budget=complete())
    assert not guard.readback_errors(task,True)
    assert not python_readback_errors(task)
    assert not result_readback_errors(task)
    sent['transfer_dispatch_guard']['duration_ns']=50*10**9
    assert guard.readback_errors(task,True)
