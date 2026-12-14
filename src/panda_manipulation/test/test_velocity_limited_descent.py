from copy import deepcopy
import pytest

from panda_manipulation import velocity_limited_descent as descent


def feedback():
    return dict(names=descent.ARM + descent.JOINTS, positions=[.1] * 9, velocities=[0.] * 9,
                stamp_ns=1_000_000_001, header_age_s=.01, receipt_age_s=.02,
                positions_rewritten=False, timestamps_rewritten=False)


@pytest.mark.parametrize('key,value', [('receipt_age_s', .151), ('header_age_s', -.001),
                                       ('positions_rewritten', True), ('stamp_ns', 0)])
def test_rejects_unadmitted_feedback(key, value):
    with pytest.raises(ValueError, match='fresh stationary'):
        descent.check_feedback(dict(feedback(), **{key: value}))


def test_rejects_motion_and_start_drift():
    descent.verify_start(feedback(), [.104] * 7)
    with pytest.raises(ValueError, match='start drift'):
        descent.verify_start(feedback(), [.106] * 7)
    with pytest.raises(ValueError, match='fresh stationary'):
        descent.check_feedback(dict(feedback(), velocities=[0.] * 8 + [.0021]))


@pytest.mark.parametrize('outcome',['fresh','expired','drift','changed_scene'])
def test_wait_for_fresh_dispatch_feedback_never_rewrites_original_trajectory(monkeypatch,outcome):
    from types import SimpleNamespace as NS
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectoryPoint
    time=[5.]
    feedback_calls=[]
    timer_callbacks=[]
    destroyed=[]
    cancelled=[]
    sent=[]
    rejected=[]
    session=NS(phase='ATTACHED_DESCENT',busy=False,expected={'owner':'same'})
    timer=NS(cancel=lambda:cancelled.append(True))
    node=NS(active=True,payload_contact_session=session,computation_budget=NS(check=lambda:1.),
        create_timer=lambda delay,callback,clock:timer_callbacks.append(callback) or timer,
        destroy_timer=destroyed.append)
    trajectory=NS(joint_trajectory=NS(joint_names=list(descent.ARM),points=[
        JointTrajectoryPoint(positions=[.1]*7),
        JointTrajectoryPoint(positions=[.12]*7,time_from_start=Duration(sec=1))]))
    event=dict(source_expected={'owner':'same'})
    def observed(_):
        feedback_calls.append(True)
        if len(feedback_calls)==1 or outcome=='expired':
            raise ValueError('fixture waiting for new stationary feedback')
        return None,dict(feedback(),positions=[.106]*9) if outcome=='drift' else feedback()
    monkeypatch.setattr(descent,'measured_state',observed)
    descent.await_dispatch_feedback(node,event,trajectory,sent.append,rejected.append,now=lambda:time[0])
    assert len(timer_callbacks)==1 and not sent and not rejected
    time[0]+=.16 if outcome=='expired' else .08
    if outcome=='changed_scene':session.expected={'owner':'different'}
    timer_callbacks[0]()
    timer_callbacks[0]()
    assert destroyed==[timer] and cancelled==[True]
    assert list(trajectory.joint_trajectory.points[0].positions)==[.1]*7
    if outcome=='fresh':
        assert sent==[trajectory] and not rejected
        assert event['continuous_dispatch_wait_s']==pytest.approx(.08)
        assert event['retimed_duration_ns']==1_000_000_000
    else:
        assert not sent and len(rejected)==1 and 'retimed_duration_ns' not in event


def test_only_experimental_suffix_has_additional_clearance_floor():
    assert descent.suffix_clearance_error('return_home', .005) is None
    assert descent.suffix_clearance_error('cartesian_retreat', .0049)
    assert descent.suffix_clearance_error('ompl_retreat_fallback', None)
    assert descent.suffix_clearance_error('cartesian_lift', None) is None


def replay_fixture():
    events, calls, timing, checks = [], [], [], []
    for stage in range(1, 7):
        step = f'{descent.PREFIX}{stage}_of_6'
        live, nominal = stage * 2 - 1, stage * 2
        request = dict(phase='ATTACHED_DESCENT', source_phase='ATTACHED_DESCENT', mode=1, waypoints=[{}],
                       start_state=dict(joint_state=dict(name=feedback()['names'], position=feedback()['positions'],
                                                        header=dict(stamp=dict(sec=1, nanosec=1)))))
        common = dict(service=descent.SERVICE, executed=False, fraction=1., errors=[], service_reason=descent.RESPONSE)
        events += [dict(common, sequence=live, request=request),
                   dict(common, sequence=nominal, request=dict(request, source_phase='ATTACHED_TRANSFER'))]
        calls.append(dict(step=step, policy=descent.POLICY, success=True, private_prediction_sequence=live,
                          measured_feedback=feedback(), trajectory_sha256=str(stage)))
        timing.append(dict(step=step, controller_commanded=True, input_trajectory_sha256=str(stage),
                           velocity_limited_dispatch_feedback=feedback(), retimed_duration_ns=100))
        checks.append(dict(stage=f'descent_{stage}', success=True, private_prediction_sequence=nominal))
    checks.extend(dict(stage=stage, success=True) for stage in ('retreat', 'home'))
    timing.append(dict(step='return_home', controller_commanded=True, retimed_duration_ns=100,
                       clearance=dict(minimum_world_clearance_m=.04)))
    return dict(final_state='SUCCESS', enable_velocity_limited_descent=True, velocity_limited_descent_calls=calls,
                private_prediction_events=events, arm_timing_events=timing,
                loaded_reverse_execution_audits=[dict(branches=[dict(passed=True, checks=checks)])])


def test_readback_binds_live_and_nominal_trajectory_evidence():
    result = replay_fixture()
    assert descent.readback_errors(result, True) == []
    wrong_seed = deepcopy(result)
    wrong_seed['private_prediction_events'][0]['request']['start_state']['joint_state']['position'][0] = .2
    assert 'measured seed' in descent.readback_errors(wrong_seed, True)[0]
    wrong_command = deepcopy(result)
    wrong_command['arm_timing_events'][0]['input_trajectory_sha256'] = 'another'
    assert 'no measured service approval' in descent.readback_errors(wrong_command, True)[0]
    wrong_suffix = deepcopy(result)
    wrong_suffix['private_prediction_events'][1]['fraction'] = .98
    assert 'lacks its predicted' in descent.readback_errors(wrong_suffix, True)[0]


def test_default_rejects_unrequested_activity():
    assert descent.readback_errors({}, False) == []
    result = dict(private_prediction_events=[dict(sequence=1, service=descent.SERVICE)])
    assert 'unrequested' in descent.readback_errors(result, False)[0]


@pytest.mark.parametrize('damage',[None,'wrong_nominal_source','wrong_live_source','legacy_service',
                                   'unapproved_command','missing_nominal','missing_home','wrong_preview_size'])
@pytest.mark.parametrize('horizon',[1,2,3])
def test_continuous_descent_distinguishes_nominal_and_measured_replies(damage,horizon):
    task=replay_fixture()
    branch=task.pop('loaded_reverse_execution_audits')[0]['branches'][0]
    task.update(enable_velocity_limited_descent=False,enable_continuous_loaded_descent=True,
        continuous_descent_horizon=horizon,
        selected_grasp_candidate_id='chosen',grasp_candidate_prevalidation_results=[
            dict(candidate_id='chosen',feasible=True,loaded_path_checks=branch['checks'])])
    for row in task['private_prediction_events']:
        row.update(service=descent.CONTINUOUS_SERVICE,phase='ATTACHED_DESCENT')
        stage=(row['sequence']+1)//2
        row['request']['waypoints']=[{} for _ in range(min(horizon,7-stage))]
        if row['sequence']%2==0:row['request']['source_phase']='APPROACH_WORLD'
    if damage=='wrong_nominal_source':task['private_prediction_events'][1]['request']['source_phase']='ATTACHED_TRANSFER'
    elif damage=='wrong_live_source':task['private_prediction_events'][0]['request']['source_phase']='APPROACH_WORLD'
    elif damage=='legacy_service':task['private_prediction_events'][1]['service']=descent.SERVICE
    elif damage=='unapproved_command':task['arm_timing_events'][0]['input_trajectory_sha256']='changed'
    elif damage=='missing_nominal':branch['checks'].pop(0)
    elif damage=='missing_home':task['arm_timing_events'].pop()
    elif damage=='wrong_preview_size':
        task['private_prediction_events'][1]['request']['waypoints']=[{}] if horizon>1 else [{},{}]
    assert bool(descent.readback_errors(task,False,continuous=True)) is (damage is not None)
    assert descent.readback_errors(task,False)


def home_refusal():
    from test_payload_prediction import fixture as prediction_fixture
    from test_shared_arm_timing import fixture as timing_fixture
    from panda_manipulation.command_clearance import POLICY, SCOPE
    from panda_manipulation.payload_contact_session import scene_snapshot
    from panda_manipulation.shared_arm_timing import response_timing_report
    _, _, reply = prediction_fixture('FINISHED_WORLD')
    _, timing = timing_fixture('FINISHED_WORLD')
    scene = scene_snapshot(reply.predicted_scope)
    event = dict(sequence=1, step='return_home', phase='FINISHED_WORLD', executed=False, controller_commanded=False,
                 validated_samples=30, wall_time_s=.01, input_trajectory_sha256='a' * 64,
                 source_expected=scene, source_observed=deepcopy(scene), timing=response_timing_report(timing),
                 clearance=dict(policy=POLICY, scope=SCOPE, sampling_rule='python_joint_distance_0.02',
                                minimum_world_clearance_m=.00021, sample_index=0, samples=30, wall_time_s=.01,
                                robot_body='panda_hand', world_object='static_auxiliary_obstacle'))
    with pytest.raises(descent.HomeClearanceRefusal) as refusal:
        descent.retiming_evidence(None, event, timing.trajectory)
    event['errors'] = [str(refusal.value)]
    return event


@pytest.mark.parametrize('damage', [None, 'sent', 'outside_floor', 'wrong_phase', 'changed_scene', 'wrong_timing'])
def test_only_typed_unsent_home_clearance_refusal_can_be_retried(damage):
    event = home_refusal()
    if damage == 'sent':
        event['controller_commanded'] = True
    elif damage == 'outside_floor':
        event['clearance']['minimum_world_clearance_m'] = .005
    elif damage == 'wrong_phase':
        event['phase'] = 'RELEASED_CLEARANCE'
    elif damage == 'changed_scene':
        event['source_observed']['world']['collision_objects'][0]['pose']['position']['x'] += .001
    elif damage == 'wrong_timing':
        event['timing']['timing_velocity_scaling'] = .02
    assert not descent.valid_home_clearance_refusal(event, False)
    assert descent.valid_home_clearance_refusal(event, True) is (damage is None)


def test_home_retry_provenance_does_not_invent_controller_waits():
    from test_computation_budget import complete
    from panda_manipulation.computation_budget import POLICY as BUDGET, result_readback_errors
    from panda_manipulation.shared_arm_timing import POLICY, python_readback_errors
    refused = home_refusal()
    sent = deepcopy(refused)
    sent.pop('home_clearance_refusal')
    sent.update(sequence=2, errors=[], executed=True, controller_commanded=True, action_status=4, error_code=1,
                execution_trajectory_sha256=sent['retimed_trajectory_sha256'])
    task = dict(final_state='SUCCESS', enable_velocity_limited_descent=True, arm_timing_policy=POLICY,
                arm_timing_events=[refused, sent], execute_trajectory_action_name='/arm', gripper_action_name='/hand',
                gripper_command_history=[], computation_budget_policy=BUDGET, computation_budget=complete())
    assert python_readback_errors(task) == []
    assert result_readback_errors(task) == []
    refused['controller_commanded'] = True
    assert python_readback_errors(task) and result_readback_errors(task)


@pytest.mark.parametrize('damage',[None,'sent','wrong_phase','old_policy','wrong_followup','double_refusal'])
def test_continuous_retreat_refusal_requires_one_real_bounded_followup(damage):
    from types import SimpleNamespace
    from test_computation_budget import complete
    from test_payload_prediction import fixture as prediction_fixture
    from test_shared_arm_timing import fixture as timing_fixture
    from panda_manipulation.command_clearance import POLICY as CLEARANCE, SCOPE
    from panda_manipulation.computation_budget import POLICY as BUDGET, result_readback_errors
    from panda_manipulation.payload_contact_session import scene_snapshot
    from panda_manipulation.shared_arm_timing import POLICY, python_readback_errors, response_timing_report
    phase='RELEASED_CLEARANCE'
    _,_,reply=prediction_fixture(phase)
    _,timing=timing_fixture(phase)
    scene=scene_snapshot(reply.predicted_scope)
    refused=dict(sequence=1,step='cartesian_retreat',phase=phase,executed=False,controller_commanded=False,
        validated_samples=30,wall_time_s=.01,input_trajectory_sha256='a'*64,source_expected=scene,
        source_observed=deepcopy(scene),timing=response_timing_report(timing),
        clearance=dict(policy=CLEARANCE,scope=SCOPE,sampling_rule='python_joint_distance_0.02',
                       minimum_world_clearance_m=.00147,sample_index=0,samples=30,wall_time_s=.01,
                       robot_body='panda_hand',world_object='static_auxiliary_obstacle'))
    with pytest.raises(descent.RetreatClearanceRefusal) as refusal:
        descent.retiming_evidence(SimpleNamespace(enable_continuous_loaded_descent=True),refused,timing.trajectory)
    refused['errors']=[str(refusal.value)]
    sent=deepcopy(refused)
    sent.pop('retreat_clearance_refusal')
    sent['clearance']['minimum_world_clearance_m']=.006
    sent.update(sequence=2,step='ompl_retreat_fallback',errors=[],executed=True,controller_commanded=True,
        action_status=4,error_code=1,execution_trajectory_sha256=sent['retimed_trajectory_sha256'])
    task=dict(final_state='SUCCESS',enable_continuous_loaded_descent=True,arm_timing_policy=POLICY,
        arm_timing_events=[refused,sent],execute_trajectory_action_name='/arm',gripper_action_name='/hand',
        gripper_command_history=[],computation_budget_policy=BUDGET,computation_budget=complete())
    if damage=='sent':refused['controller_commanded']=True
    elif damage=='wrong_phase':refused['phase']='FINISHED_WORLD'
    elif damage=='old_policy':task.update(enable_continuous_loaded_descent=False,enable_velocity_limited_descent=True)
    elif damage=='wrong_followup':sent['step']='return_home'
    elif damage=='double_refusal':task['arm_timing_events'].insert(1,dict(refused,sequence=2))
    assert bool(python_readback_errors(task)) is (damage is not None)
    if damage is None:assert not result_readback_errors(task)
