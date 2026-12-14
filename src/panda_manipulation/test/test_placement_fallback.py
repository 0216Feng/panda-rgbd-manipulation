from copy import deepcopy
from math import isfinite
from types import SimpleNamespace as NS
from typing import List, Optional

import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from moveit_msgs.msg import RobotState, RobotTrajectory
from moveit_msgs.srv import GetCartesianPath
from trajectory_msgs.msg import JointTrajectoryPoint

from panda_manipulation import pick_plan_pipeline as pipeline
from panda_manipulation.placement_fallback import descent_request_for
from panda_manipulation.payload_contact_session import scene_snapshot
from test_payload_prediction import fixture as prediction_fixture
from test_placement_precheck import method


def fixture():
    node, _, response = prediction_fixture('ATTACHED_TRANSFER')
    source = deepcopy(response.predicted_scope)
    body = source.robot_state.attached_collision_objects[0]
    body.object.pose.position.x = .003
    body.object.primitive_poses[0].position.z = .08
    node.payload_contact_session.phase = 'ATTACHED_TRANSFER'
    node.payload_contact_session.expected = scene_snapshot(source)
    node.payload_contact_session.events = [dict(sequence=1, phase='ATTACHED_TRANSFER',
        expected=deepcopy(node.payload_contact_session.expected), apply_acknowledged=True, errors=[])]
    base = RobotState(is_diff=True)
    base.joint_state.name = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2']
    base.joint_state.position = [0.] * 7 + [.025, .026]
    node.measured_robot_state = lambda: deepcopy(base)
    node.current_start_state = deepcopy(base)
    node.execute_trajectories = True
    node.visualize_only_execution = False
    path = RobotTrajectory()
    path.joint_trajectory.joint_names = list(base.joint_state.name[:7])
    path.joint_trajectory.points = [JointTrajectoryPoint(positions=[0.] * 7),
                                    JointTrajectoryPoint(positions=[.1] * 7)]
    request = GetCartesianPath.Request()
    request.header.frame_id = 'panda_link0'
    request.max_step = .005
    request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = .15
    request.waypoints = [Pose(), Pose()]
    for pose in request.waypoints:
        pose.orientation.w = 1.
    return node, source, base, path, request


@pytest.mark.parametrize('virtual', [False, True])
def test_descent_uses_verified_calibrated_payload_and_predicted_endpoint_without_global_changes(virtual):
    node, _, base, path, request = fixture()
    node.execute_trajectories = not virtual
    if virtual:
        node.measured_robot_state = lambda: pytest.fail('virtual route must use its virtual state')
    before = deepcopy((node.payload_contact_session.expected, base, path, request))
    query = descent_request_for(node, path, request)
    assert query.source_phase == 'ATTACHED_TRANSFER' and query.phase == 'ATTACHED_DESCENT'
    assert list(query.start_state.joint_state.position) == [.1] * 7 + [.025, .026]
    assert query.payload.pose.position.x == .003 and query.payload.primitive_poses[0].position.z == .08
    assert query.start_state.attached_collision_objects[0].object == query.payload
    assert not query.start_state.attached_collision_objects[0].touch_links
    assert query.waypoints == request.waypoints and query.max_step == .005
    assert query.velocity_scaling == query.acceleration_scaling == .15
    assert (node.payload_contact_session.expected, base, path, request) == before
    assert node.payload_contact_session.phase == 'ATTACHED_TRANSFER'


@pytest.mark.parametrize('damage', ['phase', 'busy', 'missing_owner', 'foreign_world', 'permission',
    'duplicate_joint', 'missing_finger', 'nan_joint', 'extra_joint', 'unknown_path_joint',
    'duplicate_path_joint', 'empty_path', 'nan_endpoint', 'waypoint_count', 'missing_seed'])
def test_bad_owner_or_joint_inputs_cannot_become_a_fallback_request(damage):
    node, _, base, path, request = fixture()
    session = node.payload_contact_session
    if damage == 'phase': session.phase = 'ATTACHED_LIFT'
    elif damage == 'busy': session.busy = True
    elif damage == 'missing_owner': session.expected['robot_state']['attached_collision_objects'] = []
    elif damage == 'foreign_world': session.expected['world']['collision_objects'] = [{}]
    elif damage == 'permission':
        acm = session.expected['allowed_collision_matrix']
        i = acm['entry_names'].index('target_cube'); j = acm['entry_names'].index('table')
        acm['entry_values'][i]['enabled'][j] = acm['entry_values'][j]['enabled'][i] = True
    elif damage == 'duplicate_joint': base.joint_state.name[-1] = base.joint_state.name[-2]
    elif damage == 'missing_finger': base.joint_state.name.pop(); base.joint_state.position.pop()
    elif damage == 'nan_joint': base.joint_state.position[-1] = float('nan')
    elif damage == 'extra_joint': base.joint_state.name.append('extra'); base.joint_state.position.append(0.)
    elif damage == 'unknown_path_joint': path.joint_trajectory.joint_names[-1] = 'unknown'
    elif damage == 'duplicate_path_joint': path.joint_trajectory.joint_names[-1] = 'panda_joint1'
    elif damage == 'empty_path': path.joint_trajectory.points = []
    elif damage == 'nan_endpoint': path.joint_trajectory.points[-1].positions[-1] = float('nan')
    elif damage == 'waypoint_count': request.waypoints.pop()
    else: node.measured_robot_state = lambda: None
    with pytest.raises((ValueError, KeyError, TypeError, AttributeError, IndexError)):
        descent_request_for(node, path, request)
    assert not node.private_prediction_events


def direct_fixture(monkeypatch):
    from geometry_msgs.msg import PoseStamped
    from moveit_msgs.srv import GetPositionFK
    from rosidl_runtime_py.set_message import set_message_fields
    from panda_manipulation import payload_prediction
    from panda_manipulation.placement_fallback import prevalidate_direct_retreat
    node, _, base, path, request = fixture()
    request.waypoints = [request.waypoints[0]]
    node.gripper_open_position = .035
    node.precheck_fk_client = object()
    node.tf_buffer = NS(lookup_transform=lambda *args: NS(transform=NS(
        translation=NS(x=0., y=0., z=.7), rotation=NS(x=0., y=0., z=0., w=1.))))
    def pose(data):
        value = Pose()
        set_message_fields(value, {k:data[k] for k in ('position','orientation')})
        return value
    node.to_pose = pose
    fk, queries, failures = [], [], []
    node.call_place_precheck_service = lambda *args: fk.append(args)
    node.finish_failed = failures.append
    monkeypatch.setattr(payload_prediction, 'call_prediction', lambda *args: queries.append(args))
    value = GetPositionFK.Response()
    value.error_code.val = 1
    stamped = PoseStamped()
    stamped.header.frame_id = 'panda_link0'
    stamped.pose.orientation.w = 1.
    stamped.pose.position.x = .45; stamped.pose.position.y = -.08; stamped.pose.position.z = .15
    value.pose_stamped = [stamped]; value.fk_link_names = ['panda_hand']
    report = dict(target_hand_pose=dict(frame_id='panda_link0',
        position=dict(x=.45,y=-.08,z=.15),orientation=dict(x=0.,y=0.,z=0.,w=1.)))
    prevalidate_direct_retreat(node, path, request, report, lambda _: None, lambda _: None)
    return node, base, path, request, report, fk, queries, failures, value


def test_direct_release_prediction_preserves_calibrated_shapes_and_keeps_global_owner(monkeypatch):
    node, base, path, request, report, fk, queries, failures, value = direct_fixture(monkeypatch)
    before = deepcopy((node.payload_contact_session.expected, base, path, request))
    assert len(fk) == 1 and not queries
    fk_request = fk[0][1]
    assert list(fk_request.robot_state.joint_state.position) == [.1] * 7 + [.025, .026]
    fk[0][2](value)
    assert len(queries) == 1 and not failures
    query = queries[0][1]
    assert query.source_phase == 'ATTACHED_TRANSFER' and query.phase == 'RELEASED_CLEARANCE'
    assert not query.start_state.attached_collision_objects
    assert list(query.start_state.joint_state.position) == [.1] * 7 + [.035, .035]
    assert query.payload.header.frame_id == 'world'
    assert query.payload.pose.position.x == pytest.approx(.453)
    assert query.payload.pose.position.y == pytest.approx(-.08)
    assert query.payload.pose.position.z == pytest.approx(.85)
    # Object-pose calibration and primitive-local offsets are separate transforms.
    assert query.payload.primitive_poses[0].position.z == .08
    assert list(query.payload.primitives[0].dimensions) == [.05, .05, .08]
    assert report['release_finger_position_m'] == .035
    assert report['goal_endpoint_residual']['translation_m'] == 0.
    assert report['goal_endpoint_residual']['rotation_rad'] == 0.
    assert node.payload_contact_session.phase == 'ATTACHED_TRANSFER'
    assert (node.payload_contact_session.expected, base, path, request) == before


@pytest.mark.parametrize('damage', ['code','count','frame','link','nan','quaternion'])
def test_bad_direct_fk_cannot_become_a_private_retreat(monkeypatch, damage):
    node, _, _, _, _, fk, queries, failures, value = direct_fixture(monkeypatch)
    if damage == 'code': value.error_code.val = -1
    elif damage == 'count': value.pose_stamped = []
    elif damage == 'frame': value.pose_stamped[0].header.frame_id = 'world'
    elif damage == 'link': value.fk_link_names = ['panda_link8']
    elif damage == 'nan': value.pose_stamped[0].pose.position.x = float('nan')
    else: value.pose_stamped[0].pose.orientation.w = 0.
    fk[0][2](value)
    assert not queries and len(failures) == 1
    assert 'direct-place retreat source:' in failures[0]


def test_inactive_direct_fk_callback_cannot_start_prediction(monkeypatch):
    node, _, _, _, _, fk, queries, failures, value = direct_fixture(monkeypatch)
    node.active = False
    fk[0][2](value)
    assert not queries and not failures


@pytest.mark.parametrize('opening', [True, -.001, .041, float('nan'), float('inf')])
def test_direct_retreat_refuses_invalid_opening_before_fk(monkeypatch, opening):
    from panda_manipulation.placement_fallback import prevalidate_direct_retreat
    node, _, path, request, _, fk, queries, failures, _ = direct_fixture(monkeypatch)
    fk.clear(); node.gripper_open_position = opening
    with pytest.raises(ValueError):
        prevalidate_direct_retreat(node, path, request, {}, lambda _: None, lambda _: None)
    assert not fk and not queries and not failures


def test_direct_transfer_changes_contact_phase_only_after_execution_and_before_release():
    transitions, calls = [], []
    node = NS(with_payload_contacts=lambda phase, callback:transitions.append((phase,callback)),
        after_direct_place_transfer_contact=lambda:calls.append('verified release sequence'))
    method('after_direct_place_transfer')(node)
    assert len(transitions) == 1 and transitions[0][0] == 'ATTACHED_DESCENT'
    assert not calls
    transitions[0][1]()
    assert calls == ['verified release sequence']


def callback_fixture(monkeypatch):
    from panda_manipulation import payload_prediction
    node, source, base, path, request = fixture()
    node.payload_contact_policy = 'shared_payload_contacts_v1'
    node.pre_place_joint_replay_positions = []
    node.place_transfer_max_joint_path_length = 6.
    node.cartesian_retry_max_step = .005
    node.candidate = dict(place_pose={}, pre_place_pose={})
    node.to_pose = lambda _: Pose()
    node.end_state_from_trajectory = lambda _: deepcopy(base)
    node.make_cartesian_request = lambda *args, **kwargs: deepcopy(request)
    node.required_cartesian_fraction = lambda _: 1.
    node.placement_fallback_checks = []
    node.direct_place_candidate_attempt_count = 1
    node.cartesian_client = NS(call_async=lambda _: pytest.fail('shared descent must not query the global scene'))
    outcomes, retries, failures, queries = [], [], [], []
    node.on_pre_place_descent_validation = lambda *args: outcomes.append(args)
    node.retry_or_fail_pre_place_candidate = retries.append
    node.finish_failed = failures.append
    def predict(n, query, report, complete, failed):
        queries.append((query, report, complete, failed))
    monkeypatch.setattr(payload_prediction, 'call_prediction', predict)
    result = NS(status=GoalStatus.STATUS_SUCCEEDED, result=NS(error_code=NS(val=1),
        planned_trajectory=path, trajectory_start=base, planning_time=.1))
    callback = method('on_pre_place_candidate_result', GoalStatus=GoalStatus,
        ordered_joint_positions=pipeline.ordered_joint_positions, joint_path_length=pipeline.joint_path_length,
        max_joint_position_delta=pipeline.max_joint_position_delta, deepcopy=deepcopy)
    return node, callback, NS(result=lambda: result), queries, outcomes, retries, failures, path


@pytest.mark.parametrize('fraction,success', [(1., True), (.99, False)])
def test_actual_candidate_callback_routes_through_owned_private_descent(monkeypatch, fraction, success):
    node, callback, future, queries, outcomes, retries, failures, path = callback_fixture(monkeypatch)
    callback(node, future)
    assert len(queries) == 1 and not outcomes and not retries and not failures
    query, report, completed, _ = queries[0]
    assert query.source_phase == 'ATTACHED_TRANSFER' and query.phase == 'ATTACHED_DESCENT'
    assert len(query.waypoints) == 2 and report['required_fraction'] == 1.
    completed(NS(fraction=fraction, error_code=NS(val=1), trajectory=path))
    assert len(outcomes) == 1 and report['success'] is success
    response = outcomes[0][0].result()
    assert response.solution == path and response.start_state == query.start_state
    assert response.fraction == fraction
    assert not retries and not failures  # The existing strict validation callback decides continuation.


def test_actual_private_geometry_rejection_consumes_the_existing_candidate_attempt(monkeypatch):
    node, callback, future, queries, outcomes, retries, failures, _ = callback_fixture(monkeypatch)
    callback(node, future)
    queries[0][3]('collision-checked path incomplete')
    assert retries == ['collision-checked path incomplete'] and not outcomes and not failures


def test_actual_bad_source_stops_without_retrying_geometric_candidates(monkeypatch):
    node, callback, future, queries, outcomes, retries, failures, _ = callback_fixture(monkeypatch)
    node.payload_contact_session.busy = True
    callback(node, future)
    assert not queries and not outcomes and not retries
    assert len(failures) == 1 and 'pre-place descent source:' in failures[0]


@pytest.mark.parametrize('fraction', [1., .5, float('nan')])
def test_actual_direct_callback_uses_released_prediction_not_global_cartesian(monkeypatch, fraction):
    from panda_manipulation import placement_fallback
    node, _, future, _, _, retries, failures, path = callback_fixture(monkeypatch)
    queries, outcomes = [], []
    def predict(*args): queries.append(args)
    monkeypatch.setattr(placement_fallback, 'prevalidate_direct_retreat', predict)
    node.on_direct_place_retreat_validation = lambda *args: outcomes.append(args)
    callback = method('on_direct_place_candidate_result', GoalStatus=GoalStatus,
        joint_path_length=pipeline.joint_path_length, isfinite=isfinite, deepcopy=deepcopy)
    callback(node, future)
    assert len(queries) == 1 and not outcomes and not retries and not failures
    _, planned, request, report, completed, rejected = queries[0]
    assert planned == path and report['stage'] == 'direct_place_retreat'
    assert report['executed'] is False
    completed(NS(fraction=fraction, error_code=NS(val=1), trajectory=path))
    assert len(outcomes) == 1 and report['success'] is (fraction == 1.)
    assert outcomes[0][0].result().solution == path


def test_actual_direct_bad_source_fails_without_candidate_retry(monkeypatch):
    from panda_manipulation import placement_fallback
    node, _, future, _, _, retries, failures, _ = callback_fixture(monkeypatch)
    def invalid(*args): raise ValueError('owner unavailable')
    monkeypatch.setattr(placement_fallback, 'prevalidate_direct_retreat', invalid)
    callback = method('on_direct_place_candidate_result', GoalStatus=GoalStatus,
        joint_path_length=pipeline.joint_path_length, isfinite=isfinite, deepcopy=deepcopy)
    callback(node, future)
    assert not retries and failures == ['direct-place retreat source: owner unavailable']


@pytest.mark.parametrize('fraction', [.98, .99, float('nan'), float('inf'), -float('inf'), 1.001])
def test_existing_descent_validation_never_executes_partial_private_paths(fraction):
    failures = []
    node = NS(required_cartesian_fraction=lambda _: 1., pre_place_candidate_attempt_count=2,
              retry_or_fail_pre_place_candidate=failures.append,
              get_parameter=lambda _: NS(value=False))
    callback = method('on_pre_place_descent_validation', RobotState=RobotState, Optional=Optional, List=List, isfinite=isfinite)
    callback(node, NS(result=lambda: NS(fraction=fraction, error_code=NS(val=1))), None, None, .1, [])
    assert len(failures) == 1 and 'required=1.000' in failures[0]


@pytest.mark.parametrize('fraction', [.98, .99, float('nan'), float('inf'), -float('inf'), 1.001])
def test_direct_retreat_validation_also_refuses_nonfinite_or_partial_paths(fraction):
    failures = []
    node = NS(required_cartesian_fraction=lambda _: 1., retry_or_fail_direct_place_candidate=failures.append)
    callback = method('on_direct_place_retreat_validation', RobotState=RobotState,
                      Optional=Optional, isfinite=isfinite)
    callback(node, NS(result=lambda: NS(fraction=fraction, error_code=NS(val=1))), None, None, .1, 0.)
    assert len(failures) == 1 and 'required=1.000' in failures[0]


@pytest.mark.parametrize('contacts,tolerance,expected', [
    ('shared_payload_contacts_v1', .35, .04), ('shared_payload_contacts_v1', .02, .02),
    ('legacy', .35, .35), ('legacy', .02, .02)])
@pytest.mark.parametrize('route', ['pre_place','direct'])
def test_real_pre_place_goal_records_exact_constraints_and_never_relaxes_tighter_settings(contacts,tolerance,expected,route):
    from types import MethodType
    from geometry_msgs.msg import PoseStamped
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, MotionPlanRequest, OrientationConstraint, PositionConstraint, PlanningOptions
    from shape_msgs.msg import SolidPrimitive
    sent, failures = [], []
    target = PoseStamped()
    target.header.frame_id = 'panda_link0';target.pose.orientation.w = 1.
    target.pose.position.x = .45;target.pose.position.z = .27
    node = NS(payload_contact_policy=contacts, pre_grasp_orientation_tolerance=tolerance,
        position_tolerance=.01, end_effector_link='panda_hand',
        numeric_limits_policy='shared_planning_numeric_limits_v1', ompl_velocity_scaling_factor=.15,
        group_name='panda_arm', planning_pipeline_id='ompl', planning_attempts=1, allowed_planning_time=5.,
        planner_ids=['RRTConnectkConfigDefault'], pre_place_joint_replay_positions=[],
        pre_place_candidate_attempt_count=1, pre_place_candidate_attempts=4, pre_place_goal_requests=[],
        direct_place_candidate_attempt_count=0,direct_place_candidate_attempts=4,direct_place_goal_requests=[],
        candidate=dict(place_pose=dict(frame_id='panda_link0',position=dict(x=.45,y=0.,z=.27),
            orientation=dict(x=0.,y=0.,z=0.,w=1.))),
        measured_robot_state=lambda:RobotState(), current_start_state=None,
        to_pose_stamped=lambda _:target, make_planning_options=lambda:PlanningOptions(),
        get_logger=lambda:NS(info=lambda _:None,warn=lambda _:None), on_pre_place_candidate_goal=lambda _:None,
        on_direct_place_candidate_goal=lambda _:None,
        finish_failed=failures.append,
        move_client=NS(send_goal_async=lambda goal:sent.append(goal) or NS(add_done_callback=lambda _:None)))
    symbols=dict(Constraints=Constraints, SolidPrimitive=SolidPrimitive, PositionConstraint=PositionConstraint,
        OrientationConstraint=OrientationConstraint, PoseStamped=PoseStamped, Optional=Optional,
        RobotState=RobotState, MotionPlanRequest=MotionPlanRequest)
    for name in ('make_pose_constraint','make_motion_plan_request'):
        setattr(node,name,MethodType(method(name,**symbols),node))
    if route=='direct':
        expected=tolerance
        submit=lambda node,_:method('plan_direct_place_candidate',MoveGroup=MoveGroup,deepcopy=deepcopy)(node)
    else:
        submit=method('submit_pre_place_candidate',MoveGroup=MoveGroup)
    submit(node,{})
    assert len(sent)==1 and not failures and sent[0].planning_options.plan_only
    constraint=sent[0].request.goal_constraints[0]
    orientation=constraint.orientation_constraints[0]
    assert orientation.absolute_x_axis_tolerance==orientation.absolute_y_axis_tolerance==orientation.absolute_z_axis_tolerance==expected
    assert list(constraint.position_constraints[0].constraint_region.primitives[0].dimensions)==[.01]
    assert constraint.position_constraints[0].constraint_region.primitive_poses[0]==target.pose
    history=node.direct_place_goal_requests if route=='direct' else node.pre_place_goal_requests
    recorded=history[0]['request']['goal_constraints'][0]
    assert recorded['orientation_constraints'][0]['absolute_x_axis_tolerance']==expected
    assert node.pre_grasp_orientation_tolerance==tolerance
    history*=4
    submit(node,{})
    prefix='direct-place' if route=='direct' else 'pre-place'
    assert len(sent)==1 and failures==[prefix+' goal request count exceeds candidate bound']


def test_new_task_clears_placement_records_without_mutating_previous_records_or_lifetime_history():
    import ast
    from pathlib import Path
    tree = ast.parse(Path(pipeline.__file__).read_text())
    start = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'start_pipeline')
    fields = {'pre_place_goal_requests', 'direct_place_goal_requests', 'placement_fallback_checks'}
    resets = [n for n in start.body if isinstance(n, ast.Assign) and len(n.targets) == 1
              and isinstance(n.targets[0], ast.Attribute) and n.targets[0].attr in fields]
    assert {n.targets[0].attr for n in resets} == fields
    previous_goals = [dict(attempt=4)]
    previous_checks = [dict(success=False)]
    history = [dict(sequence=107)]
    node = NS(pre_place_goal_requests=previous_goals, placement_fallback_checks=previous_checks,
              direct_place_goal_requests=previous_goals,
              private_prediction_events=history)
    exec(compile(ast.Module(body=resets, type_ignores=[]), 'actual_start_pipeline_resets', 'exec'), {'self': node})
    assert node.pre_place_goal_requests == node.direct_place_goal_requests == node.placement_fallback_checks == []
    assert previous_goals == [dict(attempt=4)] and previous_checks == [dict(success=False)]
    assert node.private_prediction_events is history and history == [dict(sequence=107)]
