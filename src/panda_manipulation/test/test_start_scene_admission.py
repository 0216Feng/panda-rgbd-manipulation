"""Initial admission fixtures are not physical or reliability trials."""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace
import time

import pytest
from sensor_msgs.msg import JointState
from moveit_msgs.msg import PlanningScene, CollisionObject, AllowedCollisionEntry
from geometry_msgs.msg import Pose, TransformStamped
from shape_msgs.msg import SolidPrimitive
from tf2_msgs.msg import TFMessage
import panda_manipulation.start_scene_admission as admission

from panda_manipulation.start_scene_admission import (
    NAMES, HOME, joint_record, scene_record, canonical_acm, identity,
    validate_readback, paired_admission_errors,
    replay_readback,
    read_initial_scene,
    fixed_mount_pose_matches, fixed_mount_sample, STATIC_FK_REPLAY,
)


def joints():
    message = JointState()
    message.header.stamp.sec = 20
    message.name = NAMES[:]
    message.position = HOME[:]
    message.velocity = [0.]*9
    return message


def fixture():
    geometry = dict(base_translation_world=[0.,0.,.72],
                    boxes=[dict(id='table',size=[1.,1.,.1],pose_xyz=[.5,0.,-.05])],
                    planes=[],mounting_contacts=[])
    scene = PlanningScene()
    scene.robot_model_name = 'panda'
    scene.robot_state.joint_state = joints()
    obj = CollisionObject()
    obj.id = 'table'
    obj.header.frame_id = 'world'
    obj.pose.orientation.w = 1.
    obj.pose.position.z = .72
    obj.primitives = [SolidPrimitive(type=1, dimensions=[1.,1.,.1])]
    pose = Pose()
    pose.orientation.w = 1.
    pose.position.x = .5
    pose.position.z = -.05
    obj.primitive_poses = [pose]
    scene.world.collision_objects = [obj]
    return geometry, scene


def placeholder_scene():
    geometry, scene = fixture()
    state = scene.robot_state.joint_state
    state.header.stamp.sec = 0
    state.position = [0.]*9
    state.velocity = []
    return geometry, scene


def test_startup_placeholder_only_reacquires_with_later_untouched_feedback():
    geometry, cold = placeholder_scene()
    _, warm = fixture()
    first, later = joints(), joints()
    later.header.stamp.sec = 21
    observations=iter(((cold,first,joint_record(first,20.02,.01),'publisher'),
                       (warm,later,joint_record(later,21.02,.01),'publisher')))
    queried,pending=[],[]

    def observe(after):
        queried.append(after)
        return next(observations)

    message, measured, publisher, projection = read_initial_scene(
        observe, geometry, 'panda', (), time.monotonic()+2., lambda:pending.append(True))
    assert queried==[None,20_000_000_000] and pending==[True]
    assert message is later and publisher=='publisher'
    assert measured['stamp_ns']==21_000_000_000 and not measured['positions_rewritten']
    assert projection==scene_record(warm,geometry,measured,'panda')
    assert list(cold.robot_state.joint_state.position)==[0.]*9


@pytest.mark.parametrize('damage',['nonzero','stamped','moving','geometry','model','attachment'])
def test_initial_scene_wait_does_not_reacquire_an_ordinary_invalid_scene(damage):
    geometry, scene = placeholder_scene()
    state=scene.robot_state.joint_state
    if damage=='nonzero':state.position[0]=.01
    elif damage=='stamped':state.header.stamp.sec=20
    elif damage=='moving':state.velocity=[.01]*9
    elif damage=='geometry':scene.world.collision_objects[0].primitives[0].dimensions[0]=2.
    elif damage=='model':scene.robot_model_name='different'
    elif damage=='attachment':
        from moveit_msgs.msg import AttachedCollisionObject
        scene.robot_state.attached_collision_objects=[AttachedCollisionObject()]
    feedback=joints()
    measurements=iter(((scene,feedback,joint_record(feedback,20.02,.01),'publisher'),))
    with pytest.raises(ValueError):
        read_initial_scene(lambda _:next(measurements),geometry,'panda',(),time.monotonic()+2.,
                           lambda:pytest.fail('must not reacquire ordinary mismatch'))


def test_persistent_placeholder_keeps_the_original_deadline(monkeypatch):
    geometry, scene = placeholder_scene()
    feedback=joints()
    measured=joint_record(feedback,20.02,.01)
    now=iter((100.,102.))
    queried=[]
    monkeypatch.setattr(admission,'time',SimpleNamespace(monotonic=lambda:next(now)))

    def observe(after):
        queried.append(after)
        return scene,feedback,measured,'publisher'

    with pytest.raises(ValueError,match='unchanged 2 s'):
        read_initial_scene(observe,geometry,'panda',(),102.,lambda:None)
    assert queried==[None]


def test_placeholder_does_not_accept_previous_feedback_reused_on_later_scene():
    geometry, cold = placeholder_scene()
    _, warm = fixture()
    feedback=joints()
    measured=joint_record(feedback,20.02,.01)
    replies=iter((cold,warm))
    with pytest.raises(ValueError,match='later measured'):
        read_initial_scene(lambda _:(next(replies),feedback,measured,'publisher'),
                           geometry,'panda',(),time.monotonic()+2.,lambda:None)


def record():
    geometry, scene = fixture()
    measured = joint_record(joints(),20.02,.01)
    return dict(policy='shared_start_scene_admission_v1',verified=True,motion_commanded=False,
        joint_state=measured, active_scene=scene_record(scene,geometry,measured,'panda'),
        wall_elapsed_s=.01, requested_scene_components=1023,
        robot_description_sha256='a'*64,robot_description_semantic_sha256='b'*64,world_sha256='c'*64)


def mount_sample():
    sample = TransformStamped(child_frame_id='panda_link0')
    sample.header.frame_id = 'world'
    sample.header.stamp.sec = 19
    sample.transform.translation.z = .72
    sample.transform.rotation.w = 1.
    return sample


@pytest.mark.parametrize('damage', ['parent', 'child', 'duplicate', 'position', 'quaternion', 'nonfinite'])
def test_incompatible_static_mount_cannot_trigger_fk_recovery(damage):
    sample = mount_sample()
    if damage == 'parent':
        sample.header.frame_id = 'camera'
    elif damage == 'child':
        sample.child_frame_id = 'panda_hand'
    elif damage == 'position':
        sample.transform.translation.z += .005
    elif damage == 'quaternion':
        sample.transform.rotation.z = .1
    elif damage == 'nonfinite':
        sample.transform.translation.x = float('nan')
    bundle = [sample, deepcopy(sample)] if damage == 'duplicate' else [sample]
    assert fixed_mount_sample(TFMessage(transforms=bundle), [0.,0.,.72]) is None


def test_static_mount_sample_keeps_measured_stamp_and_accepts_equivalent_quaternion_sign():
    transform = mount_sample()
    transform.transform.rotation.w = -1.
    sample = fixed_mount_sample(TFMessage(transforms=[transform]), [0.,0.,.72])
    assert sample == dict(stamp_ns=19_000_000_000, pose=[0.,0.,.72,0.,0.,0.,1.])


def test_frozen_static_mount_match_preserves_the_world_comparison_tolerance():
    from panda_manipulation.planning_world import scene_geometry_matches

    base = [0., 0., .72]
    expected = [*base, 0., 0., 0., 1.]
    cases = [expected, tuple(expected), expected[:-1], expected + [0.]]
    for i in range(7):
        for delta in (0., -.9e-8, .9e-8, -1.1e-8, 1.1e-8):
            actual = expected[:]
            actual[i] += delta
            cases.append(actual)
        for malformed in (False, '0', float('nan'), float('inf')):
            actual = expected[:]
            actual[i] = malformed
            cases.append(actual)
    assert all(fixed_mount_pose_matches(pose, base) == scene_geometry_matches(pose, expected) for pose in cases)


@pytest.mark.parametrize('damage', [None, 'ack', 'wrong_fk', 'old_tf', 'old_joint', 'changed_scene', 'changed_pose'])
def test_static_recovery_readback_requires_original_rejection_and_complete_new_inputs(damage):
    value = record()
    value['expected_geometry'] = fixture()[0]
    replay = dict(policy=STATIC_FK_REPLAY, refresh_acknowledged=True,
        original_fk=dict(code=-21, links=['panda_hand'], frames=['world']),
        robot_state_publisher_urdf_sha256='d'*64, discovered_static_publisher_gid='5'*32,
        original_joint_stamp_ns=19_600_000_000, request_ros_ns=19_800_000_000,
        mount_before_stamp_ns=19_000_000_000,
        mount_after=dict(stamp_ns=19_900_000_000, pose=[0.,0.,.72,0.,0.,0.,1.]),
        original_scene_sha256=value['active_scene']['signature_sha256'])
    value['fixed_mount_replay'] = replay
    if damage == 'ack':
        replay['refresh_acknowledged'] = False
    elif damage == 'wrong_fk':
        replay['original_fk']['code'] = 99999
    elif damage == 'old_tf':
        replay['mount_after']['stamp_ns'] = 19_700_000_000
    elif damage == 'old_joint':
        replay['original_joint_stamp_ns'] = value['joint_state']['stamp_ns']
    elif damage == 'changed_scene':
        replay['original_scene_sha256'] = 'e'*64
    elif damage == 'changed_pose':
        replay['mount_after']['pose'][2] = .71
    if damage is None:
        assert validate_readback(value) == value
    else:
        with pytest.raises(ValueError, match='static-frame FK recovery'):
            validate_readback(value)


@pytest.mark.parametrize('damage',['zero','future','stale','receipt','missing','duplicate','moving','nan','home','finger'])
def test_bad_measured_initial_feedback_is_rejected(damage):
    message = joints()
    now, receipt = 20.02,.01
    if damage == 'zero': message.header.stamp.sec=0
    elif damage == 'future': now=19.99
    elif damage == 'stale': now=20.6
    elif damage == 'receipt': receipt=.6
    elif damage == 'missing': message.name=message.name[:-1]
    elif damage == 'duplicate': message.name[1]=message.name[0]
    elif damage == 'moving': message.velocity[0]=.021
    elif damage == 'nan': message.position[0]=float('nan')
    elif damage == 'home': message.position[0]=.0006
    elif damage == 'finger': message.position[7]=.0399
    with pytest.raises(ValueError): joint_record(message,now,receipt)


def test_raw_initial_message_not_replaced_by_nominal_values():
    message=joints()
    message.position[0]=.0001
    before=deepcopy(message)
    measured=joint_record(message,20.02,.01)
    assert message==before and measured['positions'][0]==.0001
    assert measured['positions_rewritten'] is False and measured['timestamps_rewritten'] is False
    geometry,scene=fixture()
    observed=scene_record(scene,geometry,joint_record(joints(),20.02,.01),'panda')
    assert observed['raw_geometry_rounded'] is False
    assert observed['signature']['objects'][0]['position'][2] == pytest.approx(-.05,abs=1e-16)


@pytest.mark.parametrize('damage',['diff','model','joints','inventory','dimensions','pose','frame','quaternion','octomap','attachment','permission','default'])
def test_active_scene_scope_fails_closed(damage):
    geometry,scene=fixture()
    obj=scene.world.collision_objects[0]
    if damage=='diff': scene.is_diff=True
    elif damage=='model': scene.robot_model_name='other'
    elif damage=='joints': scene.robot_state.joint_state.position[0]=.01
    elif damage=='inventory': obj.id='unknown'
    elif damage=='dimensions': obj.primitives[0].dimensions[0]=2.
    elif damage=='pose': obj.primitive_poses[0].position.x+=.01
    elif damage=='frame': obj.header.frame_id='camera'
    elif damage=='quaternion': obj.pose.orientation.w=0.
    elif damage=='octomap': scene.world.octomap.octomap.data=[1]
    elif damage=='attachment':
        from moveit_msgs.msg import AttachedCollisionObject
        scene.robot_state.attached_collision_objects=[AttachedCollisionObject()]
    elif damage=='permission':
        scene.allowed_collision_matrix.entry_names=['a','b']
        scene.allowed_collision_matrix.entry_values=[AllowedCollisionEntry(enabled=[False,True]),AllowedCollisionEntry(enabled=[True,False])]
    elif damage=='default':
        scene.allowed_collision_matrix.default_entry_names=['a']
        scene.allowed_collision_matrix.default_entry_values=[True]
    with pytest.raises(ValueError): scene_record(scene,geometry,joint_record(joints(),20.02,.01),'panda')


def test_acm_ordering_is_canonical_but_permissions_not_erased():
    _,scene=fixture()
    matrix=scene.allowed_collision_matrix
    matrix.entry_names=['b','a']
    matrix.entry_values=[AllowedCollisionEntry(enabled=[False,True]),AllowedCollisionEntry(enabled=[True,False])]
    result=canonical_acm(matrix)
    assert result['names']==['a','b'] and result['rows']==[[False,True],[True,False]]
    matrix.entry_values[0].enabled[1]=False
    with pytest.raises(ValueError): canonical_acm(matrix)


@pytest.mark.parametrize('damage',['policy','freshness','budget','rewritten','signature','model','drift'])
def test_readback_and_pairing_do_not_promote_bad_evidence(damage):
    first=record(); second=deepcopy(first)
    if damage=='policy': second['policy']='legacy'
    elif damage=='freshness': second['joint_state']['receipt_age_s']=.6
    elif damage=='budget': second['wall_elapsed_s']=2.01
    elif damage=='rewritten': second['joint_state']['positions_rewritten']=True
    elif damage=='signature': second['active_scene']['signature']['objects'][0]['position'][0]+=.01
    elif damage=='model': second['robot_description_sha256']='d'*64
    elif damage=='drift': second['joint_state']['positions'][0]=.0011
    assert paired_admission_errors(first,second)


def test_pairing_requires_exact_unrounded_static_scene_and_preserves_start():
    first=record(); second=deepcopy(first)
    second['joint_state']['positions'][0]=.0001
    validate_readback(second)
    assert not paired_admission_errors(first,second)
    second['active_scene']['signature']['objects'][0]['position'][0]+=1e-14
    second['active_scene']['signature_sha256']=identity(second['active_scene']['signature'])
    assert paired_admission_errors(first,second)


def test_runtime_guard_precedes_target_insertion_and_task_planning():
    root=Path(__file__).resolve().parents[3]
    py=(root/'src/panda_manipulation/panda_manipulation/pick_plan_pipeline.py').read_text()
    method=py.split('def after_planning_scene_ready(self)',1)[1].split('def with_payload_contacts',1)[0]
    assert method.index('validate_readback(')<method.index("with_payload_contacts('READY_WORLD'")
    cpp=(root/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    assert cpp.index('validate_start_scene_admission(')<cpp.index('task.plan(')
    service=(root/'src/panda_manipulation/panda_manipulation/start_scene_admission.py').read_text()
    assert 'ApplyPlanningScene' not in service and 'ActionClient' not in service


@pytest.mark.parametrize('clock', ['ros_stale','ros_future','steady_stale','steady_future'])
def test_transport_guard_rechecks_real_current_clocks(clock):
    value=record()
    measured=deepcopy(value['joint_state'])
    if clock=='ros_stale': measured['ros_now_s']=20.6
    elif clock=='ros_future': measured['ros_now_s']=19.9
    elif clock=='steady_stale': measured['observed_monotonic_s']=value['joint_state']['received_monotonic_s']+.6
    elif clock=='steady_future': measured['observed_monotonic_s']=value['joint_state']['received_monotonic_s']-.01
    with pytest.raises(ValueError): validate_readback(value,measured)


@pytest.mark.parametrize('damage',[None,'raw_joint','raw_scene'])
def test_read_only_replay_binds_original_full_ros_messages(damage):
    from rosidl_runtime_py.convert import message_to_yaml
    value=record()
    geometry,scene=fixture()
    value.update(raw_joint_yaml=message_to_yaml(joints()), raw_scene_yaml=message_to_yaml(scene),
                 expected_geometry=geometry,declared_srdf_pairs=[])
    if damage=='raw_joint': value['raw_joint_yaml']=value['raw_joint_yaml'].replace('- -0.785','- -0.784')
    elif damage=='raw_scene': value['raw_scene_yaml']=value['raw_scene_yaml'].replace('x: 0.5','x: 0.6')
    if damage:
        with pytest.raises(ValueError): replay_readback(value)
    else:
        before=deepcopy(value)
        assert replay_readback(value)==before and value==before


def test_real_json_transport_keeps_nonempty_padding_scale_and_acm_sequences_closed():
    from rosidl_runtime_py.convert import message_to_yaml
    from moveit_msgs.msg import LinkPadding, LinkScale
    geometry,scene=fixture()
    scene.link_padding=[LinkPadding(link_name='panda_link0',padding=0.)]
    scene.link_scale=[LinkScale(link_name='panda_link0',scale=1.)]
    scene.allowed_collision_matrix.default_entry_names=['table']
    scene.allowed_collision_matrix.default_entry_values=[False]
    value=record()
    value['active_scene']=scene_record(scene,geometry,value['joint_state'],'panda')
    value.update(raw_joint_yaml=message_to_yaml(joints()),raw_scene_yaml=message_to_yaml(scene),
                 expected_geometry=geometry,declared_srdf_pairs=[])
    received=json.loads(json.dumps(value,allow_nan=False))
    assert replay_readback(received)==received


def test_startup_readiness_does_not_block_the_node_clock_callback_group():
    root=Path(__file__).resolve().parents[3]
    service=(root/'src/panda_manipulation/panda_manipulation/start_scene_admission.py').read_text()
    assert 'callback_group=self.service_group' in service
    assert 'self.service_group = MutuallyExclusiveCallbackGroup()' in service
    observe=service.split('def observe(after_stamp_ns):',1)[1].split('def on_placeholder():',1)[0]
    read=observe.index('scene = self.call(self.scene_client')
    first=observe.index('self.measured(deadline, after_stamp_ns=after_stamp_ns)')
    second=observe.index('message, measured = self.measured(deadline, after_stamp_ns=after_stamp_ns)')
    assert first<read<second
    cpp=(root/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    scope=cpp.split('if (admission_policy != "none") {',1)[1].split('auto & initial',1)[0]
    assert scope.index('wait_for_measured_start(nullptr, allow_reenrollment);')<scope.index('async_send_request(')


def test_one_preregistered_initial_client_keeps_original_phase_order_and_cutoff():
    root=Path(__file__).resolve().parents[3]
    cpp=(root/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    policy=(root/'src/panda_manipulation_cpp/include/panda_manipulation_cpp/guarded_start_discovery.hpp').read_text()
    assert 'native_start_readiness_service = "/shared_start_scene_admission/discovery_ready"' in policy
    assert 'native_start_authority_service = "/shared_start_scene_admission/guarded"' in policy
    assert 'native_start_discovery_budget = std::chrono::milliseconds(2000)' in policy
    discovery='initial_scene_readiness_client_ = create_client<std_srvs::srv::Trigger>('
    registration='initial_scene_admission_client_ = create_client<std_srvs::srv::Trigger>(initial_scene_readiness_client_ ?'
    assert cpp.count(discovery)==cpp.count(registration)==1
    assert cpp.index(discovery)<cpp.index(registration)<cpp.index('wait_for_active_controllers(panda_manipulation_cpp::ControllerGate::preplan)')
    selected=cpp.split(registration,1)[1].split(';',1)[0]
    assert 'native_start_authority_service : "/shared_start_scene_admission"' in selected
    scope=cpp.split('wait_for_measured_start(nullptr, allow_reenrollment);',1)[1].split('auto & initial',1)[0]
    assert scope.count('client->async_send_request(')==1
    send=scope.index('client->async_send_request(')
    assert scope.index('wait_for_guarded_initial_discovery(discovery_deadline)')<send
    assert scope.index('client->wait_for_service(panda_manipulation_cpp::native_start_discovery_budget)')<send
    assert scope.index('std::chrono::steady_clock::now() >= discovery_deadline')<send
    assert 'sent_return + std::chrono::milliseconds(2100)' in scope
    assert scope.index('future.wait_until(response_deadline)')<scope.index('client->remove_pending_request')
    assert scope.index('client->remove_pending_request')<scope.index('future.get()')
    assert 'initial_admission_request_attempts_ == 0' in scope


def test_buffered_provider_timing_does_not_publish_inside_the_callback_or_change_deadline():
    root=Path(__file__).resolve().parents[3]
    provider=(root/'src/panda_manipulation/panda_manipulation/start_scene_admission.py').read_text()
    callback=provider.split('def admit(self, request, response):',1)[1].split('    rclpy.init(args=args)',1)[0]
    assert 'deadline = started+2.' in callback and 'validate_readback(record)' in callback
    assert 'print(' not in callback and 'get_logger()' not in callback
    assert provider.index('executor.shutdown()')<provider.index("print('ADMISSION_TIMING_TRACE '")
