from copy import deepcopy
from types import SimpleNamespace

import pytest
from moveit_msgs.msg import PlanningScene, CollisionObject, AttachedCollisionObject, RobotState
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
from shape_msgs.msg import SolidPrimitive
from rosidl_runtime_py.set_message import set_message_fields

from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.shared_payload_contact import PHASES, phase_acm
from panda_manipulation.payload_prediction import (
    prediction_request, prediction_response_errors, call_prediction,
)
from panda_manipulation.prediction_source_contract import POLICY, acquisition_errors, readback_errors


def fixture(phase='ATTACHED_LIFT'):
    source = PlanningScene()
    payload = CollisionObject(id='target_cube', operation=CollisionObject.ADD)
    payload.header.frame_id = 'world'
    payload.pose.orientation.w = 1.0
    payload.primitives = [SolidPrimitive(type=1, dimensions=[.05, .05, .08])]
    payload.primitive_poses = [deepcopy(payload.pose)]
    source.world.collision_objects = [payload]
    set_message_fields(source.allowed_collision_matrix, phase_acm({
        'entry_names': ['panda_hand'], 'entry_values': [{'enabled': [False]}],
        'default_entry_names': [], 'default_entry_values': [],
    }, 'APPROACH_WORLD'))
    state = RobotState()
    state.joint_state.name = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2']
    state.joint_state.position = [0.0] * 9
    predicted = deepcopy(source)
    set_message_fields(predicted.allowed_collision_matrix,
                       phase_acm(scene_snapshot(source)['allowed_collision_matrix'], phase))
    attached = PHASES[phase][0]
    payload = deepcopy(payload)
    if attached:
        payload.header.frame_id = 'panda_hand'
        predicted.world.collision_objects = []
        state.attached_collision_objects = [AttachedCollisionObject(link_name='panda_hand', object=payload)]
    predicted.robot_state = deepcopy(state)
    if not attached:
        predicted.world.collision_objects = [payload]
    node = SimpleNamespace(active=True, payload_contact_session=SimpleNamespace(
        phase='APPROACH_WORLD', expected=scene_snapshot(source), busy=False,
        events=[dict(sequence=1, phase='APPROACH_WORLD', expected=scene_snapshot(source),
                     apply_acknowledged=True, errors=[])]), private_prediction_events=[])
    request = prediction_request(node, state, payload, phase, EvaluatePayloadPrediction.Request.IK)
    response = EvaluatePayloadPrediction.Response(valid=True, fraction=1.0, wall_time_s=.01)
    response.source_acquisition = POLICY
    response.source_snapshot_received = True
    response.source_is_diff = False
    response.source_components = 1023
    response.source_acquisition_wall_s = .001
    response.ik_diagnostics_available = True
    response.error_code.val = 1
    response.source_scope = source
    response.predicted_scope = predicted
    response.solution = state
    return node, request, response


@pytest.mark.parametrize('phase', PHASES)
def test_private_prediction_checks_all_phases(phase):
    node, request, response = fixture(phase)
    assert prediction_response_errors(request, response, node.payload_contact_session.expected) == []


@pytest.mark.parametrize('damage', ['source', 'geometry', 'touch', 'acm', 'timeout', 'nonfinite',
                                   'fraction', 'valid', 'code', 'joints', 'endpoint_owner'])
def test_private_prediction_rejects_false_evidence(damage):
    node, request, response = fixture()
    if damage == 'source':
        response.source_scope.world.collision_objects[0].primitive_poses[0].position.x += .01
    elif damage == 'geometry':
        response.predicted_scope.robot_state.attached_collision_objects[0].object.primitives[0].dimensions[0] += .01
    elif damage == 'touch':
        response.predicted_scope.robot_state.attached_collision_objects[0].touch_links = ['panda_hand']
    elif damage == 'acm':
        set_message_fields(response.predicted_scope.allowed_collision_matrix,
            phase_acm(scene_snapshot(response.source_scope)['allowed_collision_matrix'], 'ATTACHED_TRANSFER'))
    elif damage == 'timeout':
        response.wall_time_s = 6.2
    elif damage == 'nonfinite':
        response.wall_time_s = float('nan')
    elif damage == 'fraction':
        response.fraction = .97
    elif damage == 'valid':
        response.valid = False
    elif damage == 'code':
        response.error_code.val = -10
    elif damage == 'joints':
        response.solution.joint_state.position[0] = float('nan')
    elif damage == 'endpoint_owner':
        response.solution.attached_collision_objects = []
    assert prediction_response_errors(request, response, node.payload_contact_session.expected)


@pytest.mark.parametrize('damage', ['phase', 'expected', 'busy'])
def test_request_requires_verified_source(damage):
    node, request, _ = fixture()
    setattr(node.payload_contact_session, damage, True if damage == 'busy' else None)
    with pytest.raises(ValueError):
        prediction_request(node, request.start_state, request.payload, request.phase, request.mode)


def test_plan_builder_is_bounded_and_does_not_mutate_inputs():
    from moveit_msgs.msg import MotionPlanRequest
    node, request, _ = fixture()
    plan = MotionPlanRequest(num_planning_attempts=10, allowed_planning_time=20.0,
                             max_velocity_scaling_factor=.05, max_acceleration_scaling_factor=.05)
    actual = prediction_request(node, request.start_state, request.payload, 'ATTACHED_TRANSFER',
                                EvaluatePayloadPrediction.Request.PLAN, plan=plan)
    assert actual.motion_plan_request.num_planning_attempts == 1
    assert actual.motion_plan_request.allowed_planning_time == 5.0
    assert plan.num_planning_attempts == 10 and plan.allowed_planning_time == 20.0


def test_rejection_never_invokes_next_stage_and_late_callback_is_ignored():
    node, request, response = fixture()
    callbacks, completed, failures = [], [], []
    node.payload_prediction_client = object()
    node.call_place_precheck_service = lambda client, query, success, failure, timeout_s: callbacks.append((success, failure))
    call_prediction(node, request, {}, completed.append, failures.append)
    response.valid = False
    response.failure_stage = 'ik'
    callbacks[0][0](response)
    assert failures and not completed
    assert node.private_prediction_events[0]['executed'] is False
    assert node.private_prediction_events[0]['request']['payload']['operation'] == 0
    assert node.private_prediction_events[0]['request']['start_state']['joint_state']['name'] == request.start_state.joint_state.name
    node.active = False
    response.valid = True
    callbacks[0][0](response)
    assert not completed


def test_request_count_is_bounded_before_service_call():
    node, request, _ = fixture()
    node.private_prediction_events = [{} for _ in range(256)]
    failures = []
    call_prediction(node, request, {}, lambda _: pytest.fail('executed'), failures.append)
    assert failures == ['private prediction request budget exceeded']


def test_released_box_is_normalized_to_world_without_changing_local_shape():
    from geometry_msgs.msg import TransformStamped
    node, request, _ = fixture('RELEASED_CLEARANCE')
    original = deepcopy(request.payload)
    original.header.frame_id = 'panda_link0'
    mount = TransformStamped()
    mount.transform.translation.z = .72
    mount.transform.rotation.w = 1.0
    node.tf_buffer = SimpleNamespace(lookup_transform=lambda target, source, stamp: mount)
    normalized = prediction_request(node, request.start_state, original,
                                    'RELEASED_CLEARANCE', EvaluatePayloadPrediction.Request.PLAN)
    assert normalized.payload.header.frame_id == 'world'
    assert normalized.payload.pose.position.z == .72
    assert normalized.payload.primitive_poses == original.primitive_poses
    assert normalized.payload.primitives == original.primitives
    assert original.header.frame_id == 'panda_link0' and original.pose.position.z == 0.0
    mount.transform.rotation.w = .5
    with pytest.raises(ValueError):
        prediction_request(node, request.start_state, original,
                           'RELEASED_CLEARANCE', EvaluatePayloadPrediction.Request.PLAN)


def recorded_source():
    node, query, response = fixture()
    completed, failures = [], []
    node.finish_failed = failures.append
    node.payload_prediction_client = object()
    node.call_place_precheck_service = lambda client, request, success, failure, timeout_s: success(response)
    call_prediction(node, query, {}, completed.append, failures.append)
    assert completed and not failures
    return dict(private_prediction_source_policy=POLICY, private_prediction_events=node.private_prediction_events,
                payload_contact_events=node.payload_contact_session.events)


def test_source_rpc_evidence_is_bound_to_acknowledged_scene_and_replays():
    assert readback_errors(recorded_source()) == []


@pytest.mark.parametrize('damage', [None, 'wrong_phase', 'no_witness', 'nonfinite', 'floor',
    'fingers', 'geometry', 'budget', 'trajectory', 'fraction', 'reason', 'unrequested', 'at_floor'])
def test_nominal_release_start_is_a_typed_unsent_refusal(damage):
    from trajectory_msgs.msg import JointTrajectoryPoint
    from panda_manipulation.nominal_release_clearance import STAGE, REASON
    from panda_manipulation.open_reverse_branch import geometric_rejection

    node, request, response = fixture('RELEASED_CLEARANCE')
    request.mode = EvaluatePayloadPrediction.Request.PLAN
    request.measure_release_start_clearance = True
    request.motion_plan_request.allowed_planning_time = 5.
    request.start_state.joint_state.position = [0.] * 7 + [.035, .035]
    response.solution = RobotState()
    response.ik_diagnostics_available = False
    response.valid = False
    response.fraction = 0.
    response.error_code.val = 99999
    response.failure_stage = STAGE
    response.reason = REASON
    response.release_start_clearance_available = True
    response.release_start_clearance_m = .0018
    response.release_start_clearance_robot_body = 'panda_hand'
    response.release_start_clearance_world_object = 'target_cube'
    if damage == 'wrong_phase':
        request.phase = 'FINISHED_WORLD'
    elif damage == 'no_witness':
        response.release_start_clearance_available = False
    elif damage == 'nonfinite':
        response.release_start_clearance_m = float('nan')
    elif damage == 'floor':
        response.release_start_clearance_m = .005
    elif damage == 'fingers':
        request.start_state.joint_state.position[-1] = .024
    elif damage == 'geometry':
        response.predicted_scope.world.collision_objects[0].pose.position.x += .01
    elif damage == 'budget':
        response.planning_budget_s = .5
    elif damage == 'trajectory':
        response.trajectory.joint_trajectory.points = [JointTrajectoryPoint()]
    elif damage == 'fraction':
        response.fraction = 1.
    elif damage == 'reason':
        response.reason = 'unrelated solver failure'
    elif damage == 'unrequested':
        request.measure_release_start_clearance = False
    elif damage == 'at_floor':
        response.valid = True
        response.fraction = 1.
        response.error_code.val = 1
        response.failure_stage = ''
        response.reason = ''
        response.solution = request.start_state
        response.trajectory.joint_trajectory.points = [JointTrajectoryPoint()]
        response.planning_budget_s = .5
        response.release_start_clearance_m = .005
    stopped, failed, completed = [], [], []
    report = dict(stage='retreat', executed=False, success=False, nominal_payload_attached=False)
    node.finish_failed = stopped.append
    node.payload_prediction_client = object()
    node.call_place_precheck_service = lambda client, query, success, failure, timeout_s: success(response)
    call_prediction(node, request, report, completed.append, failed.append)
    assert bool(completed) is (damage == 'at_floor')
    assert failed == ([REASON] if damage is None else [])
    assert bool(stopped) is (damage not in (None, 'at_floor'))
    event, = node.private_prediction_events
    assert geometric_rejection([event], report, 2, 'RELEASED_CLEARANCE') is (damage is None)
    result = dict(private_prediction_source_policy=POLICY, private_prediction_events=[event],
                  payload_contact_events=node.payload_contact_session.events, enable_continuous_loaded_descent=True)
    assert bool(readback_errors(result)) is (damage not in (None, 'at_floor'))


@pytest.mark.parametrize('damage',[None,'old_budget','wall','source','reason','fraction','mode','trajectory'])
def test_transfer_sample_cap_is_a_path_rejection_not_a_source_failure(damage):
    from trajectory_msgs.msg import JointTrajectoryPoint
    from panda_manipulation.open_reverse_branch import geometric_rejection
    from panda_manipulation.prediction_source_contract import TRANSFER_CAPACITY_STAGE,TRANSFER_CAPACITY_REASON
    node,request,response=fixture('ATTACHED_TRANSFER')
    request.mode=EvaluatePayloadPrediction.Request.PLAN
    request.motion_plan_request.allowed_planning_time=5.
    response.valid=False;response.fraction=1.;response.wall_time_s=.21;response.planning_budget_s=5.
    response.failure_stage=TRANSFER_CAPACITY_STAGE;response.reason=TRANSFER_CAPACITY_REASON
    response.error_code.val=99999;response.ik_diagnostics_available=False
    response.solution=RobotState()
    if damage=='old_budget':response.failure_stage='budget';response.reason='prediction work budget exceeded'
    elif damage=='wall':response.wall_time_s=6.01
    elif damage=='source':response.source_snapshot_received=False
    elif damage=='reason':response.reason='unrelated solver exception'
    elif damage=='fraction':response.fraction=.98
    elif damage=='mode':request.mode=EvaluatePayloadPrediction.Request.CARTESIAN
    elif damage=='trajectory':response.trajectory.joint_trajectory.points=[JointTrajectoryPoint()]
    stopped=[];failed=[];completed=[];report={}
    node.finish_failed=stopped.append;node.payload_prediction_client=object()
    node.call_place_precheck_service=lambda client,query,success,failure,timeout_s:success(response)
    call_prediction(node,request,report,completed.append,failed.append)
    assert not completed
    assert bool(stopped) is (damage is not None)
    assert failed==([TRANSFER_CAPACITY_REASON] if damage is None else [])
    event=node.private_prediction_events[0]
    assert geometric_rejection([event],report,2,'ATTACHED_TRANSFER') is (damage is None)
    result=dict(private_prediction_source_policy=POLICY,private_prediction_events=[event],
                payload_contact_events=node.payload_contact_session.events)
    assert bool(readback_errors(result)) is (damage is not None)


@pytest.mark.parametrize('damage', ['policy', 'received', 'diff', 'components', 'bool_components',
    'time', 'nan_time', 'bool_time', 'failure_stage', 'valid_label', 'planning_budget', 'nan_budget'])
def test_source_metadata_is_strict_and_fail_closed(damage):
    result = recorded_source()
    report = result['private_prediction_events'][0]['source_acquisition_report']
    field, value = {
        'policy': ('source_acquisition', 'cached'), 'received': ('source_snapshot_received', False),
        'diff': ('source_is_diff', True), 'components': ('source_components', 128),
        'bool_components': ('source_components', True), 'time': ('source_acquisition_wall_s', 2.01),
        'nan_time': ('source_acquisition_wall_s', float('nan')), 'bool_time': ('source_acquisition_wall_s', False),
        'failure_stage': ('failure_stage', 'source_phase'), 'valid_label': ('valid', 1),
        'planning_budget': ('planning_budget_s', 5.01), 'nan_budget': ('planning_budget_s', float('nan')),
    }[damage]
    report[field] = value
    assert acquisition_errors(report) and readback_errors(result)


@pytest.mark.parametrize('damage', ['sequence', 'phase_owner', 'expected', 'source', 'ack', 'labels', 'executed'])
def test_source_readback_rejects_unowned_or_changed_snapshots(damage):
    result = recorded_source()
    event = result['private_prediction_events'][0]
    if damage == 'sequence':
        event['sequence'] = 2
    elif damage == 'phase_owner':
        event['source_scene_event_sequence'] = 2
    elif damage == 'expected':
        event['source_expected'] = {}
    elif damage == 'source':
        event['source']['world']['collision_objects'].clear()
    elif damage == 'ack':
        result['payload_contact_events'][0]['apply_acknowledged'] = False
    elif damage == 'labels':
        event['source_validation_errors'] = ['invented']
    else:
        event['executed'] = True
    assert readback_errors(result)


@pytest.mark.parametrize('damage', ['missing_owner', 'source_timeout', 'server_source_failure', 'transport_timeout'])
def test_source_failures_stop_task_instead_of_retrying_geometric_seeds(damage):
    node, query, response = fixture()
    stopped, seed_retries = [], []
    node.finish_failed = stopped.append
    node.payload_prediction_client = object()
    if damage == 'missing_owner':
        response.source_scope.world.collision_objects.clear()
    elif damage == 'source_timeout':
        response.source_acquisition_wall_s = 2.01
    elif damage == 'server_source_failure':
        response.valid = False
        response.failure_stage = 'source_snapshot'
    def service(client, request, success, failure, timeout_s):
        if damage == 'transport_timeout':
            failure('RPC timed out')
        else:
            success(response)
    node.call_place_precheck_service = service
    call_prediction(node, query, {}, lambda _: pytest.fail('continued'), seed_retries.append)
    assert len(stopped) == 1 and not seed_retries


def test_real_geometry_failure_can_try_another_seed_without_claiming_source_failure():
    node, query, response = fixture()
    stopped, seed_retries = [], []
    node.finish_failed = stopped.append
    node.payload_prediction_client = object()
    response.valid, response.failure_stage = False, 'ik'
    response.error_code.val, response.reason = -31, 'private collision-aware IK failed'
    node.call_place_precheck_service = lambda client, request, success, failure, timeout_s: success(response)
    call_prediction(node, query, {}, lambda _: pytest.fail('continued'), seed_retries.append)
    assert not stopped and seed_retries
    result = dict(private_prediction_source_policy=POLICY, private_prediction_events=node.private_prediction_events,
                  payload_contact_events=node.payload_contact_session.events)
    assert readback_errors(result) == []


def test_callback_diagnostics_are_retained_and_cannot_override_a_geometry_failure():
    node,query,response=fixture();query.mode=1
    response.ik_diagnostics_available=False
    response.cartesian_diagnostics_available=True
    response.cartesian_validity_checks=5;response.cartesian_bound_rejections=1
    response.valid=False;response.failure_stage='cartesian';response.reason='private Cartesian path incomplete'
    response.fraction=.25
    stopped,geometric=[],[]
    node.finish_failed=stopped.append;node.payload_prediction_client=object()
    node.call_place_precheck_service=lambda client,request,success,failure,timeout_s:success(response)
    call_prediction(node,query,{},lambda _:pytest.fail('failure was promoted'),geometric.append)
    assert not stopped and geometric
    event=node.private_prediction_events[0]
    assert event['cartesian_diagnostics']['validity_checks']==5 and event['diagnostic_validation_errors']==[]


def test_malformed_diagnostics_stop_instead_of_retrying_another_geometric_candidate():
    node,query,response=fixture();query.mode=1
    response.ik_diagnostics_available=False
    response.cartesian_diagnostics_available=True
    response.cartesian_validity_checks=1;response.cartesian_bound_rejections=2
    stopped,geometric=[],[]
    node.finish_failed=stopped.append;node.payload_prediction_client=object()
    node.call_place_precheck_service=lambda client,request,success,failure,timeout_s:success(response)
    call_prediction(node,query,{},lambda _:pytest.fail('corrupt diagnostics continued'),geometric.append)
    assert len(stopped)==1 and 'diagnostic evidence' in stopped[0] and not geometric


def test_independent_readback_rechecks_diagnostic_counts_instead_of_trusting_labels():
    result=recorded_source()
    event=result['private_prediction_events'][0]
    assert readback_errors(result)==[]
    event['cartesian_diagnostics']['validity_checks']=1
    assert readback_errors(result)


def test_ik_callback_collision_is_retained_without_overriding_failure():
    node, query, response = fixture()
    response.ik_diagnostics_available = True
    response.ik_validity_checks = 3
    response.ik_collision_rejections = 2
    response.ik_first_collision_body_a = 'panda_link5'
    response.ik_first_collision_body_b = 'table'
    response.ik_first_collision_joint_names = [f'panda_joint{i}' for i in range(1, 8)]
    response.ik_first_collision_joint_positions = [.1] * 7
    response.valid, response.failure_stage = False, 'ik'
    response.error_code.val, response.reason = -31, 'private collision-aware IK failed'
    stopped, geometric = [], []
    node.finish_failed = stopped.append; node.payload_prediction_client = object()
    node.call_place_precheck_service = lambda client, request, success, failure, timeout_s: success(response)
    call_prediction(node, query, {}, lambda _: pytest.fail('IK rejection promoted'), geometric.append)
    event = node.private_prediction_events[0]
    assert not stopped and geometric and event['ik_diagnostic_validation_errors'] == []
    assert event['ik_diagnostics']['collision_rejections'] == 2
    assert event['cartesian_diagnostics']['available'] is False
    result = dict(private_prediction_source_policy=POLICY, private_prediction_events=node.private_prediction_events,
                  payload_contact_events=node.payload_contact_session.events)
    assert readback_errors(result) == []
    event['ik_diagnostics']['validity_checks'] = 1
    assert readback_errors(result)


def test_malformed_ik_callback_stops_instead_of_trying_another_seed():
    node, query, response = fixture()
    response.ik_diagnostics_available = True
    response.ik_validity_checks = 1; response.ik_bound_rejections = 2
    stopped, geometric = [], []
    node.finish_failed = stopped.append; node.payload_prediction_client = object()
    node.call_place_precheck_service = lambda client, request, success, failure, timeout_s: success(response)
    call_prediction(node, query, {}, lambda _: pytest.fail('corrupt IK diagnostics accepted'), geometric.append)
    assert len(stopped) == 1 and 'IK diagnostic evidence' in stopped[0] and not geometric


def test_legacy_source_event_stays_readable_without_fabricating_ik_observations():
    result = recorded_source()
    event = result['private_prediction_events'][0]
    del event['ik_diagnostics']; del event['ik_diagnostic_validation_errors']
    before = deepcopy(result)
    assert readback_errors(result) == [] and result == before


@pytest.mark.parametrize('damage', ['labels', 'availability', 'mode', 'stage'])
def test_independent_ik_readback_rejects_changed_solver_stage_and_labels(damage):
    result = recorded_source(); event = result['private_prediction_events'][0]
    assert readback_errors(result) == []
    if damage == 'labels': event['ik_diagnostic_validation_errors'] = ['invented']
    elif damage == 'availability': event['ik_diagnostics']['available'] = False
    elif damage == 'mode': event['mode'] = event['request']['mode'] = 1
    else:
        event['source_acquisition_report'].update(valid=False, failure_stage='start_state')
    assert readback_errors(result)
