"""Guarded startup must prove the initial scene before exposing readiness."""

from concurrent.futures import Future
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

from moveit_msgs.msg import AllowedCollisionEntry, PlanningScene
import pytest

from panda_manipulation.scene_manager import StaticSceneBootstrap


class Client:
    def __init__(self):
        self.requests = []
        self.futures = []
        self.removed = []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.requests.append(request)
        self.futures.append(Future())
        return self.futures[-1]

    def remove_pending_request(self, future):
        self.removed.append(future)


@pytest.fixture
def workcell():
    pedestal = dict(id='robot_pedestal',type='box',size=[.2,.2,.6],pose_xyz=[0.,0.,-.3])
    setup = dict(frame_id='panda_link0',objects=[pedestal],scene_geometry=dict(
        boxes=[pedestal],planes=[],base_translation_world=[0.,0.,.72],
        mounting_contacts=[dict(object='robot_pedestal',link='panda_link0')]))
    scene = PlanningScene(robot_model_name='panda')
    scene.allowed_collision_matrix.entry_names = ['panda_link0']
    scene.allowed_collision_matrix.entry_values = [AllowedCollisionEntry(enabled=[False])]
    return setup,scene


def advance_to_apply(workcell, **kwargs):
    geometry,baseline = workcell
    read,apply = Client(),Client()
    bootstrap = StaticSceneBootstrap(geometry,read,apply,deadline=12.,**kwargs)
    assert bootstrap.poll(0.) is False
    assert not apply.requests
    read.futures[0].set_result(SimpleNamespace(scene=baseline))
    assert bootstrap.poll(.1) is False
    assert bootstrap.poll(.2) is False
    return bootstrap,read,apply


def authoritative_readback(apply):
    readback = deepcopy(apply.requests[0].scene)
    readback.robot_model_name = 'panda'
    readback.is_diff = readback.robot_state.is_diff = False
    return readback


def test_lost_initial_read_recovers_before_one_acknowledged_write(workcell):
    geometry,baseline = workcell
    read,apply = Client(),Client()
    b = StaticSceneBootstrap(geometry,read,apply,deadline=8.)
    assert b.poll(0.) is False
    assert b.poll(1.) is False
    assert len(read.requests) == 1 and not apply.requests
    assert b.poll(2.) is False
    assert read.removed == [read.futures[0]]
    read.futures[1].set_result(SimpleNamespace(scene=baseline))
    assert b.poll(2.1) is False
    assert b.poll(2.2) is False
    assert len(apply.requests) == 1 and read.requests[1].components.components == 1023
    apply.futures[0].set_result(SimpleNamespace(success=True))
    assert b.poll(2.3) is False
    assert b.poll(2.4) is False
    read.futures[2].set_result(SimpleNamespace(scene=authoritative_readback(apply)))
    assert b.poll(2.5) is True
    assert b.poll(3.) is True and len(apply.requests) == 1


def test_explicitly_rejected_write_is_not_read_back_or_repeated(workcell):
    b,read,apply = advance_to_apply(workcell)
    apply.futures[0].set_result(SimpleNamespace(success=False))
    with pytest.raises(ValueError,match='rejected'):
        b.poll(.3)
    assert len(apply.requests) == 1 and len(read.requests) == 1 and b.phase != 'ready'


def reach_reconciliation(b, read, apply):
    assert b.poll(2.3) is False and not apply.removed
    assert b.poll(2.4) is False
    assert len(apply.requests) == 1 and len(read.requests) == 2
    assert read.requests[1].components.components == 1023


def test_missing_apply_reply_with_exact_state_transition_can_be_reconciled(workcell):
    b,read,apply = advance_to_apply(workcell,unique_authority=lambda: True)
    reach_reconciliation(b,read,apply)
    read.futures[1].set_result(SimpleNamespace(scene=workcell[1]))
    assert b.poll(2.5) is False
    assert b.poll(2.6) is False
    read.futures[2].set_result(SimpleNamespace(scene=authoritative_readback(apply)))
    assert b.poll(2.7) is True
    assert b.apply_disposition == 'readback_after_ack_timeout'
    assert len(apply.requests) == 1 and apply.removed == apply.futures


@pytest.mark.parametrize('before,after', [(False,True), (True,False)])
def test_missing_apply_reply_cannot_use_nonunique_authority(workcell,before,after):
    observations = iter((before,after))
    b,read,apply = advance_to_apply(workcell,unique_authority=lambda: next(observations))
    reach_reconciliation(b,read,apply)
    read.futures[1].set_result(SimpleNamespace(scene=authoritative_readback(apply)))
    with pytest.raises(ValueError,match='authority is ambiguous'):
        b.poll(2.5)
    assert b.phase != 'ready' and len(apply.requests) == 1


@pytest.mark.parametrize('baseline_matches', [False,True])
def test_unchanged_baseline_does_not_prove_application(workcell,baseline_matches):
    setup,baseline = workcell
    if baseline_matches:
        from panda_manipulation.scene_manager import merge_mounting_contacts, scene_message

        ready = scene_message(setup)
        baseline.world = ready.world
        baseline.allowed_collision_matrix = merge_mounting_contacts(
            baseline.allowed_collision_matrix,setup['scene_geometry']['mounting_contacts'])
    b,read,apply = advance_to_apply((setup,baseline),unique_authority=lambda: True)
    reach_reconciliation(b,read,apply)
    read.futures[1].set_result(SimpleNamespace(scene=baseline))
    assert b.poll(2.5) is False
    assert b.poll(2.6) is False
    with pytest.raises(TimeoutError,match='readiness timed out during reconcile'):
        b.poll(12.)
    assert b.phase != 'ready' and apply.removed == apply.futures
    assert read.removed == [read.futures[2]] and len(apply.requests) == 1


@pytest.mark.parametrize('success', [False,True])
def test_late_apply_ack_is_consumed_and_success_requires_new_read(workcell,success):
    b,read,apply = advance_to_apply(workcell,unique_authority=lambda: True)
    reach_reconciliation(b,read,apply)
    apply.futures[0].set_result(SimpleNamespace(success=success))
    if success:
        assert b.poll(2.5) is False
        assert b.poll(2.6) is False
        read.futures[2].set_result(SimpleNamespace(scene=authoritative_readback(apply)))
        assert b.poll(2.7) is True and b.apply_disposition == 'acknowledged'
    else:
        with pytest.raises(ValueError,match='rejected'):
            b.poll(2.5)
        assert b.phase != 'ready'
    assert read.removed == [read.futures[1]] and len(apply.requests) == 1


@pytest.mark.parametrize('changed', ['wrong_box','missing_mount','different_model','attached','partial'])
def test_missing_apply_reply_does_not_admit_inconsistent_readback(workcell,changed):
    from moveit_msgs.msg import AttachedCollisionObject

    b,read,apply = advance_to_apply(workcell,unique_authority=lambda: True)
    reach_reconciliation(b,read,apply)
    scene = authoritative_readback(apply)
    if changed == 'wrong_box':
        scene.world.collision_objects[0].primitives[0].dimensions[0] = .35
    elif changed == 'missing_mount':
        scene.allowed_collision_matrix = deepcopy(workcell[1].allowed_collision_matrix)
    elif changed == 'different_model':
        scene.robot_model_name = 'another_arm'
    elif changed == 'attached':
        scene.robot_state.attached_collision_objects = [AttachedCollisionObject()]
    else:
        scene.is_diff = True
    read.futures[1].set_result(SimpleNamespace(scene=scene))
    with pytest.raises(ValueError,match='dimensions|permissions|model|full scene'):
        b.poll(2.5)
    assert b.phase != 'ready' and len(apply.requests) == 1


@pytest.mark.parametrize('providers,service_count,expected',[(1,1,True),(2,1,False),(1,2,False),(1,0,False)])
def test_graph_requires_one_move_group_to_own_each_service(providers,service_count,expected):
    from panda_manipulation.scene_manager import unique_static_scene_authority

    node = SimpleNamespace(
        get_node_names_and_namespaces=lambda: [('move_group','/')]*providers,
        get_service_names_and_types_by_node=lambda name,ns: [
            ('/apply_planning_scene',['moveit_msgs/srv/ApplyPlanningScene']),
            ('/get_planning_scene',['moveit_msgs/srv/GetPlanningScene']),
        ] if (name,ns) == ('move_group','/') else [],
        count_services=lambda service: service_count,
    )
    assert unique_static_scene_authority(node) is expected


@pytest.mark.parametrize('changed',['empty','mounting_missing','wrong_box'])
def test_applied_response_is_not_readback_readiness(workcell,changed):
    b,read,apply = advance_to_apply(workcell)
    apply.futures[0].set_result(SimpleNamespace(success=True))
    assert b.poll(.3) is False
    assert b.poll(.4) is False
    scene = authoritative_readback(apply)
    if changed == 'empty':
        scene.world.collision_objects = []
    elif changed == 'wrong_box':
        scene.world.collision_objects[0].primitives[0].dimensions[0] = .35
    else:
        scene.allowed_collision_matrix.entry_values[0].enabled[1] = False
        scene.allowed_collision_matrix.entry_values[1].enabled[0] = False
    read.futures[1].set_result(SimpleNamespace(scene=scene))
    with pytest.raises(ValueError,match='inventory|permissions|dimensions'):
        b.poll(.5)
    assert b.phase != 'ready' and len(apply.requests) == 1


def test_deadline_is_not_extended_on_unanswered_read(workcell):
    geometry,_ = workcell
    read,apply = Client(),Client()
    b = StaticSceneBootstrap(geometry,read,apply,deadline=1.)
    assert b.poll(0.) is False
    with pytest.raises(TimeoutError,match='readiness timed out'):
        b.poll(1.)
    assert read.removed == read.futures and not apply.requests


def test_launch_keeps_the_guard_opt_in_and_gates_admission_on_readback():
    package = Path(__file__).resolve().parents[1]
    launch = (package/'launch/moveit_gazebo.launch.py').read_text()
    manager = (package/'panda_manipulation/scene_manager.py').read_text()
    admission = (package/'panda_manipulation/start_scene_admission.py').read_text()
    assert 'DeclareLaunchArgument("gate_start_scene_admission_discovery", default_value="false"' in launch
    assert '"guard_static_scene_bootstrap": ParameterValue(\n' in launch
    assert manager.index('if self.bootstrap.poll(time.monotonic()):') < manager.index('self.create_service(Trigger, STATIC_SCENE_READY')
    assert 'self.admission_dependencies = (self.model_client, self.scene_client, self.static_scene_ready)' in admission
