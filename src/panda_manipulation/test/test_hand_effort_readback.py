from copy import deepcopy
import pytest

from panda_manipulation import bounded_hand_effort as effort
from panda_manipulation.hand_effort_runtime import POLICY,SPEC,TaskEffortRuntime
from panda_manipulation.hand_effort_readback import python_readback_errors
from test_hand_effort_runtime import Node,message,measured,feed_hold


def task(*,defer_close_gc=False):
    node=Node();identity=dict(package_versions=dict(joint_trajectory_controller='4.39.0',control_toolbox='4.10.0'),model_limits_verified=True)
    runtime=TaskEffortRuntime(node,clock=lambda:node.clock[0],attach=False,inputs=lambda:identity,
                              defer_close_gc=defer_close_gc)
    runtime.on_state(message(node));commands=[];outcomes=[];phases=[];previous_ref=.04;previous_ff=0.
    for index,(stage,target,phase) in enumerate([('gripper_open',.035,'READY_WORLD'),('gripper_closed',.024,'APPROACH_WORLD'),
            ('gripper_open',.035,'ATTACHED_DESCENT')]):
        owner=node.payload_contact_session;owner.phase=phase;owner.expected=dict(owner=index)
        owner.events=[dict(sequence=index+1)]
        phases.append(dict(sequence=index+1,phase=phase,expected=deepcopy(owner.expected),apply_acknowledged=True,errors=[]))
        runtime.prepare(lambda:None,pytest.fail)
        node.clock[0]+=.02;runtime.on_state(message(node,previous_ref,previous_ff))
        start=measured([previous_ref+previous_ff/1200.]*2)
        specification,samples,admission=runtime.reference(start,target)
        runtime.before_dispatch(admission);accepted=node.clock[0]
        commands.append(dict(stage=stage,action='/panda_hand_controller/follow_joint_trajectory',policy='shared_hand_goals_v1',
            execution_policy=POLICY,path_audit=dict(measured_feedback=deepcopy(start),samples=deepcopy(samples),
                validated_samples=len(samples),success=True,collision_policy_modified=False),
            effort_admission_sequence=admission['sequence'],reference_audit_policy=effort.REFERENCE_AUDIT_POLICY,**specification))
        node.clock[0]+=2.;terminal=node.clock[0];terminal_ros=node.get_clock().now().nanoseconds
        done=[];errors=[];feed_hold(node,runtime,target,-3. if target==.024 else 0.,done,errors)
        assert done==['held'] and errors==[]
        hold=[event for event in runtime.events if event['kind']=='terminal_hold'][-1]
        endpoint=measured([target+(-3. if target==.024 else 0.)/1200.]*2)
        outcomes.append(dict(stage=stage,policy=POLICY,action_status=4,error_code=0,success=True,action_failure_promoted=False,
            measured_feedback=endpoint,goal_uuid=[index+1]*16,accepted_monotonic_s=accepted,terminal_monotonic_s=terminal,
            terminal_ros_ns=terminal_ros,completed_monotonic_s=node.clock[0],effort_hold_sequence=hold['sequence']))
        previous_ref=target;previous_ff=-3. if target==.024 else 0.
    runtime.finalize('SUCCESS','',lambda state,reason:None)
    assert runtime.finished
    return dict(final_state='SUCCESS',gripper_execution_policy=POLICY,shared_hand_execution_contract=deepcopy(SPEC),
        hand_effort_runtime=runtime.report(),payload_recovery_policy='none',payload_contact_events=phases,
        gripper_command_history=commands,gripper_execution_results=outcomes)


def test_full_effort_reader_replays_configuration_reference_envelopes_and_raw_holds():
    value=task();before=deepcopy(value)
    assert python_readback_errors(value)==[] and value==before


def test_closed_hold_gc_restoration_precedes_hand_continuation_in_readback():
    value=task(defer_close_gc=True)
    assert python_readback_errors(value)==[]
    hold=next(e for e in value['hand_effort_runtime']['events'] if 'automatic_gc_deferral' in e)
    outcome=next(e for e in value['gripper_execution_results'] if e['stage']=='gripper_closed')
    hold['automatic_gc_deferral']['ended_monotonic_s']=outcome['completed_monotonic_s']+.001
    assert 'restoration postdates hand continuation' in python_readback_errors(value)[0]


@pytest.mark.parametrize('damage',['legacy','spec','restore','configuration','rpc_timeout','rpc_parameter','raw','waveform',
    'audit','audit_phase','dispatch','owner','status','uuid','hold_sequence','hold_raw','hold_clock','truncated','final_force',
    'config_order','uuid_reuse','action_clock','continuation_clock','endpoint_stale','endpoint_moving','failed_task'])
def test_force_reader_does_not_self_certify_relaxed_or_unowned_results(damage):
    value=task();runtime=value['hand_effort_runtime'];admission=next(e for e in runtime['events'] if e['kind']=='command_admission')
    hold=next(e for e in runtime['events'] if e['kind']=='terminal_hold')
    command=value['gripper_command_history'][0];outcome=value['gripper_execution_results'][0]
    if damage=='legacy':value['gripper_execution_policy']='shared_hand_execution_v1'
    elif damage=='spec':value['shared_hand_execution_contract']['start_time_s']=.1
    elif damage=='restore':runtime['configuration']['restoration_applied']=False
    elif damage=='configuration':runtime['configuration']['events'].pop(1)
    elif damage=='rpc_timeout':runtime['configuration']['events'][0]['received_monotonic_s']+=2.
    elif damage=='rpc_parameter':runtime['configuration']['events'][2]['request']['parameters'][0]['name']='gains.panda_finger_joint1.p'
    elif damage=='raw':admission['controller']['raw_message']['output']['effort'][0]=21.
    elif damage=='waveform':command['points'][0]['time_from_start_s']=.1
    elif damage=='audit':command['path_audit']['validated_samples']-=1
    elif damage=='audit_phase':admission['owner']['phase']='OTHER'
    elif damage=='dispatch':admission['dispatched']=False
    elif damage=='owner':admission['owner']['expected']['owner']='foreign'
    elif damage=='status':outcome['action_status']=6
    elif damage=='uuid':outcome['goal_uuid']=[False]*16
    elif damage=='hold_sequence':outcome['effort_hold_sequence']=100
    elif damage=='hold_raw':hold['records'][0]['raw_message']['feedback']['positions'][0]+=.001
    elif damage=='hold_clock':hold['terminal_monotonic_s']+=2.
    elif damage=='truncated':value['gripper_execution_results'].pop()
    elif damage=='config_order':runtime['configuration']['events'][0]['kind']='read_original'
    elif damage=='uuid_reuse':value['gripper_execution_results'][1]['goal_uuid']=outcome['goal_uuid'][:]
    elif damage=='action_clock':outcome['accepted_monotonic_s']=outcome['terminal_monotonic_s']+1.
    elif damage=='continuation_clock':outcome['completed_monotonic_s']=hold['verified_monotonic_s']-.01
    elif damage=='endpoint_stale':outcome['measured_feedback']['receipt_age_s']=.6
    elif damage=='endpoint_moving':outcome['measured_feedback']['velocities'][0]=.03
    elif damage=='failed_task':value['final_state']='FAILED'
    else:runtime['holding_feedforward_n']=-3.
    assert python_readback_errors(value)


def test_new_effort_task_is_not_admitted_to_frozen_old_profile_readers():
    from panda_manipulation import execution_profiles as profiles
    value=task()
    assert 'separate explicit diagnostic' in profiles.readback_errors({},value,'python',profiles.FULL_RESET)[0]
