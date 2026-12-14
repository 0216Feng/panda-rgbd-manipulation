"""Exercise the actual startup callbacks without a ROS graph or motion server."""

import __future__
import ast

import json
from pathlib import Path
from types import MethodType, SimpleNamespace

import pytest

from panda_manipulation import pick_plan_pipeline as pipeline
from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3
from panda_manipulation.shared_grasp_candidates import POLICY, shared_payload
from panda_manipulation.shared_nominal_geometry import POLICY as GEOMETRY
from panda_manipulation.controlled_target_snapshot import target_pose

from test_controlled_target_snapshot import live, snapshot


METHODS = ('on_controlled_live_pose', 'on_local_controlled_candidate_tick',
           'on_grasp_candidates', 'accept_grasp_candidate_payload')
PLACE = PoseSpec('panda_link0', Vector3(.45, -.08, .041), Quaternion(0., 0., 0., 1.))
ROOT = Path(__file__).resolve().parents[3]


def method_tree():
    module_path = Path(pipeline.__file__)
    tree = ast.parse(module_path.read_bytes(), filename=str(module_path))
    cls, = (node for node in ast.walk(tree) if isinstance(node, ast.ClassDef) and node.name == 'PickPlanPipeline')
    return cls


@pytest.fixture
def startup():
    methods = [node for node in method_tree().body if isinstance(node, ast.FunctionDef) and node.name in METHODS]
    assert len(methods) == len(METHODS)
    ros_now, mono = [20.01], [100.]
    ns = dict(vars(pipeline), time=SimpleNamespace(monotonic=lambda: mono[0]))
    exec(compile(ast.Module(body=methods, type_ignores=[]), pipeline.__file__, 'exec',
                 flags=__future__.annotations.compiler_flag), ns)
    started, status, controller_calls, warnings = [], [], [], []

    def ready(name, *, service=False):
        def wait(timeout_sec):
            controller_calls.append((name, timeout_sec))
            return True
        return SimpleNamespace(**{('wait_for_service' if service else 'wait_for_server'): wait})

    base = snapshot()
    receiver = SimpleNamespace(
        plan_once=True, has_started=False, active=False, waiting_for_joint_state=False,
        controlled_snapshot=base, controlled_live_message=None, controlled_live_received=None,
        local_candidate_place=PLACE, local_candidate_wait_since=87., local_candidate_wait_reported=False,
        task_geometry_policy=GEOMETRY, grasp_candidate_policy=POLICY,
        move_client=ready('arm-plan'), cartesian_client=ready('cartesian', service=True),
        trajectory_clearance_client=ready('clearance', service=True),
        execute_client=ready('execute'), arm_trajectory_client=ready('arm-controller'),
        gripper_trajectory_client=ready('gripper'), gripper_execution_backend='follow_joint_trajectory',
        enable_grasp_candidate_prevalidation=True, enable_grasp_candidate_clearance_scoring=True,
        execute_trajectories=True, execute_gripper=True, visualize_only_execution=False,
        requires_joint_state_before_start=lambda: True, latest_joint_state=object(),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(ros_now[0]*1e9))),
        get_logger=lambda: SimpleNamespace(warning=warnings.append),
        publish_result=lambda state, reason: status.append((state, reason)),
    )

    def start(candidate):
        started.append(candidate)
        receiver.has_started = True

    receiver.start_pipeline = start
    for name in METHODS:
        setattr(receiver, name, MethodType(ns[name], receiver))
    return SimpleNamespace(node=receiver, started=started, status=status, controller_calls=controller_calls,
                           warnings=warnings, mono=mono, ros_now=ros_now, snapshot=base)


def test_fresh_pose_can_start_without_any_candidate_topic_message(startup):
    node = startup.node
    node.on_controlled_live_pose(live())
    startup.mono[0] += .02
    node.on_local_controlled_candidate_tick()
    expected = shared_payload(target_pose(startup.snapshot), PLACE, GEOMETRY)
    assert node.shared_grasp_candidates == expected['candidates']
    assert node.controlled_live_guard['live_stamp_ns'] == 20000000000
    assert node.controlled_live_guard['input_is_fresh_detection'] is False
    assert 0 < node.controlled_live_guard['receipt_age_s'] < .05
    assert startup.started == [expected['candidates'][0]]
    assert [name for name, _ in startup.controller_calls] == [
        'arm-plan', 'cartesian', 'clearance', 'execute', 'arm-controller', 'gripper']
    assert all(timeout == 0. for _, timeout in startup.controller_calls)
    node.on_local_controlled_candidate_tick()
    assert len(startup.started) == 1


@pytest.mark.parametrize('problem', ['missing', 'stale-stamp', 'stale-receipt', 'future', 'drift', 'wrong-frame'])
def test_local_route_never_plans_on_invalid_live_pose(startup, problem):
    node = startup.node
    if problem != 'missing':
        message = live()
        if problem == 'stale-stamp':
            message.header.stamp.sec -= 1
        elif problem == 'future':
            message.header.stamp.sec += 1
        elif problem == 'drift':
            message.pose.position.x += .006
        elif problem == 'wrong-frame':
            message.header.frame_id = 'world'
        node.on_controlled_live_pose(message)
    if problem == 'stale-receipt':
        startup.mono[0] += .6
    node.on_local_controlled_candidate_tick()
    node.on_local_controlled_candidate_tick()
    assert not startup.started and not startup.controller_calls and not startup.status
    assert len(startup.warnings) == 1
    assert startup.warnings[0].startswith('Controlled candidate startup still waiting:')


def test_new_route_waits_for_the_original_controller(startup):
    node = startup.node
    node.arm_controller_action_name = '/panda_arm_controller/follow_joint_trajectory'
    node.arm_trajectory_client = SimpleNamespace(wait_for_server=lambda timeout_sec: False)
    node.on_controlled_live_pose(live())
    node.on_local_controlled_candidate_tick()
    assert len(startup.status) == 1 and startup.status[0][0] == 'WAITING'
    assert 'arm controller action' in startup.status[0][1]
    assert not startup.started


def test_topic_route_still_supports_an_uncontrolled_shared_input(startup):
    node = startup.node
    node.controlled_snapshot = None
    original = shared_payload(target_pose(startup.snapshot), PLACE, GEOMETRY)
    node.on_grasp_candidates(SimpleNamespace(data=json.dumps(original, allow_nan=False)))
    assert startup.started == [original['candidates'][0]]
    assert all(timeout == 1. for _, timeout in startup.controller_calls)


def test_local_route_does_not_activate_without_explicit_admission():
    node, = (n for n in ast.walk(method_tree()) if isinstance(n, ast.Assign)
             and any(isinstance(t, ast.Attribute) and t.attr == 'use_local_controlled_candidates' for t in n.targets))
    code = compile(ast.Expression(node.value), '<guarded-route>', 'eval')
    for flagged in (False, True):
        for controlled in (False, True):
            for has_admission in (False, True):
                instance = SimpleNamespace(
                    get_parameter=lambda _: SimpleNamespace(value=flagged),
                    controlled_snapshot=snapshot() if controlled else None)
                assert eval(code, {'self': instance, 'has_admission': has_admission}) is (
                    flagged and controlled and has_admission)


def test_launch_uses_identical_placement_inputs_for_both_candidate_paths():
    from launch import LaunchContext
    from launch.substitutions import LaunchConfiguration
    from launch_ros.parameter_descriptions import ParameterValue

    tree = ast.parse((ROOT/'src/panda_manipulation/launch/gazebo_pick.launch.py').read_bytes())
    params = {}
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Name) or node.func.id != 'Node':
            continue
        fields = {kw.arg: kw.value for kw in node.keywords}
        executable = fields.get('executable')
        if isinstance(executable, ast.Constant) and executable.value in ('pick_plan_pipeline', 'grasp_pose_generator'):
            block = fields['parameters'].elts[0]
            params[executable.value] = {key.value: value for key, value in zip(block.keys, block.values, strict=True)}
    context = LaunchContext()
    context.launch_configurations.update(place_x='0.43', place_y='-0.20', shared_place_center_z='0.041')
    space = dict(LaunchConfiguration=LaunchConfiguration, ParameterValue=ParameterValue,
                 place_x=LaunchConfiguration('place_x'), place_y=LaunchConfiguration('place_y'))

    def evaluate(expr):
        field = eval(compile(ast.Expression(expr), '<placement-input>', 'eval'), space)
        if isinstance(field, ParameterValue):
            return field.evaluate(context)
        if isinstance(field, LaunchConfiguration):
            return float(field.perform(context))
        return field

    receiver, generator = params['pick_plan_pipeline'], params['grasp_pose_generator']
    assert evaluate(receiver['prefer_local_controlled_candidates']) is True
    for actual, expected in (('local_candidate_place_x', 'place_x'), ('local_candidate_place_y', 'place_y'),
                             ('local_candidate_place_z', 'shared_place_center_z')):
        assert evaluate(receiver[actual]) == evaluate(generator[expected])
