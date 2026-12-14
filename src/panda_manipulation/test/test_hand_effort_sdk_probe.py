from copy import deepcopy
from types import SimpleNamespace as NS
import json

import pytest
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from panda_manipulation import bounded_hand_effort as effort,hand_effort_observation as observe
from panda_manipulation import hand_effort_sdk_probe as child,hand_effort_exercise as exercise
from panda_manipulation.shared_hand_execution import JOINTS,ARM_JOINTS
from panda_manipulation.wrist_seed import HOME


ENV=dict(ROS_DOMAIN_ID='44',GZ_PARTITION='panda_benchmark_444_0',ROS_LOCALHOST_ONLY='1',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')


def active(sent,received):
    return dict(identity=dict(name='panda_hand_controller',state='active',type='joint_trajectory_controller/JointTrajectoryController',
        claimed_interfaces=[joint+'/effort' for joint in JOINTS]),requested_monotonic_s=sent,received_monotonic_s=received)


def goal_message(data):
    goal=FollowJointTrajectory.Goal()
    set_message_fields(goal,deepcopy(dict(trajectory=dict(joint_names=JOINTS,points=[dict(positions=p['positions'],velocities=[],
        accelerations=[],effort=p['effort'],time_from_start=dict(sec=0 if i==0 else 2,nanosec=0))
        for i,p in enumerate(data['points'])]),goal_time_tolerance=dict(sec=4,nanosec=0),
        path_tolerance=data['path_tolerance'],goal_tolerance=data['goal_tolerance'])))
    return message_to_ordereddict(goal)


def report():
    records=[]
    for tenth in range(58,125):
        t=tenth/10.
        if t<6.:ref=.04;ff=0.
        elif t<8.:
            ratio=(t-6.)/2.;ref=.04+(.024-.04)*ratio;ff=-3.*ratio
        elif t<9.3:ref=.024;ff=-3.
        elif t<11.3:
            ratio=(t-9.3)/2.;ref=.024+(.035-.024)*ratio;ff=-3.*(1.-ratio)
        else:ref=.035;ff=0.
        feedback=ref+ff/1200.;stamp=(100+tenth)*100000000
        message=JointTrajectoryControllerState();message.header.stamp.sec=stamp//1000000000
        message.header.stamp.nanosec=stamp%1000000000;message.joint_names=JOINTS
        message.reference.positions=[ref]*2;message.reference.velocities=[0.]*2
        message.feedback.positions=[feedback]*2;message.feedback.velocities=[0.]*2
        message.error.positions=[ref-feedback]*2;message.error.velocities=[0.]*2
        message.output.effort=[1200.*(ref-feedback)+ff]*2
        row=observe.sample(message,stamp+1000000,.001,t+.001)
        records.append(dict(raw_message=message_to_ordereddict(message),snapshot=row))
    before=effort.controller_requirements(reserved=False);after=effort.controller_requirements(reserved=True)
    def readback(at,reserved):return dict(kind='readback',reserved=reserved,requested_monotonic_s=at,
        received_monotonic_s=at+.01,values=deepcopy(after if reserved else before),errors=[])
    updates=effort.reservation_updates(before)
    events=[readback(5.2,False),dict(kind='reserve_effort_profile',requested_monotonic_s=5.22,received_monotonic_s=5.23,
        successful=True,reason='',values=updates),readback(5.24,True),readback(5.9,True),readback(9.21,True),
        dict(kind='restore_effort_profile',requested_monotonic_s=12.6,received_monotonic_s=12.61,successful=True,reason='',
            values={key:before[key] for key in updates}),readback(12.62,False)]
    phases=[]
    for index,(name,target,sent,terminal,verified,begin,end,prior) in enumerate([
        ('close_hold',.024,6.,8.05,9.2,81,91,59),('open_release',.035,9.3,11.35,12.5,114,124,92)]):
        measured=.04 if index==0 else .0215;reference=.04 if index==0 else .024
        data=effort.command([measured]*2,target,0. if index==0 else -3.,previous_reference=[reference]*2)
        sampled=5.94 if index==0 else 9.25
        start=dict(joint_names=ARM_JOINTS+JOINTS,positions=HOME+[measured]*2,velocities=[0.]*9,
            stamp_ns=int(round((sampled+10.)*1e9)),header_age_s=0.,receipt_age_s=.001)
        indices=list(range(begin-58,end-58+1))
        phases.append(dict(stage=name,target_m=target,goal=data,actual_goal=goal_message(data),start_feedback=start,
            start_feedback_observed_monotonic_s=sampled,active_controller=active(sampled-.02,sampled-.01),
            sent_monotonic_s=sent,sent_ros_ns=int((sent+10.)*1e9),accepted_monotonic_s=sent+.01,
            terminal_monotonic_s=terminal,terminal_ros_ns=int((terminal+10.)*1e9),verified_monotonic_s=verified,
            action_name='/panda_hand_controller/follow_joint_trajectory',configuration_readback_index=3+index,
            previous_effort_observation_index=prior-58,accepted=True,action_status=4,error_code=0,error_string='',
            goal_uuid=list(range(1+index,17+index)),holding_verified=True,hold_sample_indices=indices,
            hold_samples=[records[i]['snapshot'] for i in indices]))
    libraries=dict(controller='/opt/ros/jazzy/lib/libjoint_trajectory_controller.so',pid='/opt/ros/jazzy/lib/libcontrol_toolbox.so')
    return dict(policy=child.POLICY,effort_contract=deepcopy(effort.SPEC),observation_contract=deepcopy(observe.SPEC),
        final_state='SUCCESS',failure_reason=None,stage='restore_parameters',parameters_reserved=True,parameters_restored=True,
        linger_after_result=True,arm_actions_sent=0,object_grasp_claimed=False,contact_force_measured=False,qualification=False,
        pending_acceptance_at_failure=False,invalid_controller_observations=[],started_monotonic_s=4.5,completed_monotonic_s=12.7,
        failure_cancel=dict(requested=False,acknowledged=False),
        runtime_environment=deepcopy(ENV),input_identity=dict(package_versions=dict(joint_trajectory_controller='4.39.0',control_toolbox='4.10.0'),
            model_limits_verified=True,library_paths=libraries,files_sha256={libraries['controller']:'a'*64,libraries['pid']:'b'*64}),
        initial_controller=active(5.,5.01),parameter_events=events,controller_observations=records,
        initial_zero_observation_index=0,phases=phases)


def test_complete_empty_hand_replay_requires_actual_goal_raw_telemetry_and_post_terminal_hold():
    value=report();before=deepcopy(value);assert exercise.exercise_errors(value)==[]
    assert value==before
    assert value['object_grasp_claimed'] is False and value['contact_force_measured'] is False


@pytest.mark.parametrize('damage',['policy','contract','failed','arm','force','restoration','environment','version','library',
    'parameters','ack','extra_transaction','initial','raw','snapshot','capacity','gap','uuid','terminal','prior','reference',
    'actual_goal','timing','feedback','feedback_clock','configuration','subsequence','hold','hold_epoch','verified_epoch'])
def test_sdk_replay_refuses_missing_tampered_unbounded_or_unacknowledged_evidence(damage):
    value=report();phase=value['phases'][0]
    if damage=='policy':value['policy']='unknown'
    elif damage=='contract':value['effort_contract']['positions_changed']=False
    elif damage=='failed':value['final_state']='FAILED'
    elif damage=='arm':value['arm_actions_sent']=1
    elif damage=='force':value['contact_force_measured']=True
    elif damage=='restoration':value['parameters_restored']=False
    elif damage=='environment':value['runtime_environment']['ROS_LOCALHOST_ONLY']='0'
    elif damage=='version':value['input_identity']['package_versions']['control_toolbox']='other'
    elif damage=='library':value['input_identity']['files_sha256'].clear()
    elif damage=='parameters':value['parameter_events'][3]['values']['gains.panda_finger_joint1.u_clamp_min']=-20.
    elif damage=='ack':value['parameter_events'][1]['successful']=False
    elif damage=='extra_transaction':value['parameter_events'].append(deepcopy(value['parameter_events'][-1]))
    elif damage=='initial':value['initial_zero_observation_index']=30
    elif damage=='raw':value['controller_observations'][4]['raw_message']['output']['effort'][0]=21.
    elif damage=='snapshot':value['controller_observations'][4]['snapshot']['reconstructed_feedforward_n'][0]=0.
    elif damage=='capacity':value['controller_observations']=[]
    elif damage=='gap':value['controller_observations'].pop(5)
    elif damage=='uuid':value['phases'][1]['goal_uuid']=phase['goal_uuid'][:]
    elif damage=='terminal':phase['action_status']=6
    elif damage=='prior':phase['previous_effort_observation_index']=30
    elif damage=='reference':phase['goal']['points'][0]['positions']=[.039]*2
    elif damage=='actual_goal':phase['actual_goal']['trajectory']['points'][0]['effort']=[-20.]*2
    elif damage=='timing':phase['actual_goal']['trajectory']['points'][0]['time_from_start']['nanosec']=100000000
    elif damage=='feedback':phase['start_feedback']['positions'][0]+=.02
    elif damage=='feedback_clock':phase['start_feedback']['receipt_age_s']=.6
    elif damage=='configuration':phase['configuration_readback_index']=0
    elif damage=='subsequence':phase['hold_sample_indices'].pop()
    elif damage=='hold':phase['hold_samples'].pop()
    elif damage=='hold_epoch':phase['terminal_monotonic_s']=8.2
    else:phase['verified_monotonic_s']=8.3
    assert exercise.exercise_errors(value)


def test_interaction_requires_same_actual_sdk_mapped_libraries_and_does_not_replay_unchanged_report(monkeypatch):
    value=report();interaction=exercise.EffortInteraction(ENV)
    interaction.observe_services([(name,[kind]) for name,kind in exercise.SERVICES.items()])
    interaction.observe_hand(value)
    assert not interaction.ready(40.)
    interaction.observe_maps(dict(actual_process_maps=True,loaded_ros_libraries=value['input_identity']['files_sha256']))
    assert interaction.ready(40.) and not interaction.ready(29.)
    monkeypatch.setattr(exercise,'exercise_errors',lambda value:pytest.fail('unchanged report replayed'))
    interaction.observe_hand(deepcopy(value));assert interaction.ready(40.)


@pytest.mark.parametrize('damage',['missing','wrong','not_actual','changed_terminal','environment'])
def test_interaction_cannot_hide_library_terminal_or_isolation_failures(damage):
    value=report();interaction=exercise.EffortInteraction(ENV);interaction.observe_hand(value)
    maps=dict(actual_process_maps=True,loaded_ros_libraries=deepcopy(value['input_identity']['files_sha256']))
    if damage=='missing':maps={}
    elif damage=='wrong':maps['loaded_ros_libraries'][value['input_identity']['library_paths']['pid']]='c'*64
    elif damage=='not_actual':maps['actual_process_maps']=False
    elif damage=='changed_terminal':
        changed=deepcopy(value);changed['final_state']='FAILED';interaction.observe_hand(changed)
    else:
        changed=deepcopy(value);changed['runtime_environment']['ROS_DOMAIN_ID']='99'
        interaction=exercise.EffortInteraction(ENV);interaction.observe_hand(changed)
    interaction.observe_maps(maps)
    assert interaction.errors and not interaction.ready(50.)


def test_failure_json_preserves_nonfinite_values_as_invalid_evidence_not_zero():
    value,paths=child.json_evidence(dict(raw=[float('nan'),float('inf'),-float('inf')]))
    assert len(paths)==3 and all('invalid_nonfinite' in x for x in value['raw'])
    json.dumps(value,allow_nan=False)


def test_actual_ros_uuid_bytes_are_normalized_without_weakening_numeric_evidence():
    from unique_identifier_msgs.msg import UUID
    raw=UUID(uuid=list(range(16)))
    values=child.uuid_values(raw)
    assert values==list(range(16)) and all(type(value) is int for value in values)
    encoded,errors=child.json_evidence(dict(goal_uuid=values))
    assert errors==[] and encoded['goal_uuid']==values
    assert child.json_evidence(dict(raw_force=float('nan')))[1]


@pytest.mark.parametrize('damage',['missing','duplicate','moving','finger','nonfinite','extra'])
def test_empty_hand_arm_guard_rejects_unknown_or_nonstationary_model_state(damage):
    message=NS(name=ARM_JOINTS+JOINTS,position=HOME+[.035]*2,velocity=[0.]*9)
    assert child.arm_home_errors(message)==[]
    if damage=='missing':message.name[0]='unknown'
    elif damage=='duplicate':message.name[0]=message.name[1]
    elif damage=='moving':message.velocity[0]=.021
    elif damage=='finger':message.position[-1]=.05
    elif damage=='nonfinite':message.velocity[-1]=float('nan')
    else:message.name.append('extra');message.position.append(0.);message.velocity.append(0.)
    assert child.arm_home_errors(message)


@pytest.mark.parametrize('damage',['inactive','type','claims','duplicate'])
def test_active_controller_requires_exact_effort_interface_ownership(damage):
    entry=NS(name='panda_hand_controller',state='active',type='joint_trajectory_controller/JointTrajectoryController',
        claimed_interfaces=[joint+'/effort' for joint in JOINTS])
    response=NS(controller=[entry]);assert child.controller_identity(response)['state']=='active'
    if damage=='inactive':entry.state='inactive'
    elif damage=='type':entry.type='other'
    elif damage=='claims':entry.claimed_interfaces=[joint+'/position' for joint in JOINTS]
    else:response.controller.append(deepcopy(entry))
    with pytest.raises(ValueError):child.controller_identity(response)


def test_installed_model_and_libraries_are_read_without_starting_ros():
    from ament_index_python.packages import get_package_share_directory
    identity=child.installed_inputs(*[get_package_share_directory(name) for name in
        ('panda_manipulation','joint_trajectory_controller','control_toolbox')])
    assert identity['model_limits_verified'] and len(identity['files_sha256'])==7


def test_required_runtime_parameter_and_message_apis_are_available():
    from rclpy.parameter import parameter_value_to_python,Parameter
    assert parameter_value_to_python(Parameter('effort',value=-3.).get_parameter_value())==-3.


def test_new_component_does_not_extend_or_reinterpret_the_original_sdk_interaction_protocol():
    from panda_manipulation import sdk_interaction_probe as old
    assert old.SPEC['exercise_options']==['idle','hand'] and old.SPEC['expected_hand_targets_m']==[.015,.04]
    with pytest.raises(ValueError):old.Interaction('control_only','bounded_effort')


def test_incomplete_effort_sdk_cli_refuses_before_any_capture(monkeypatch,tmp_path,capsys):
    import sys
    import run_sdk_exit_probe as collector
    out=tmp_path/'not_created'
    monkeypatch.setattr(sys,'argv',['probe','--output-dir',str(out)])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**k:pytest.fail('incomplete SDK capture dispatched'))
    with pytest.raises(SystemExit) as error:collector.main(hand_effort_mode=True)
    assert error.value.code==2 and 'serialized sensor' in capsys.readouterr().err and not out.exists()
