"""Typed ROS message producer tests; historical malformed YAML remains rejected."""
from copy import deepcopy
import json
from pathlib import Path

import pytest
from archived_inputs import original as private_fixture
import yaml

from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene, CollisionObject, AttachedCollisionObject, AllowedCollisionEntry
from shape_msgs.msg import SolidPrimitive

from panda_manipulation.source_authority import authority_representation, authority_representation_errors
from panda_manipulation.execution_scene_readback import snapshot_errors
from panda_manipulation.native_lift_probe import clock_alignment_errors

ROOT = Path(__file__).resolve().parents[3]


def scene(attached=True):
    message = PlanningScene()
    message.robot_model_name = 'fixture'
    obj = CollisionObject()
    obj.id = 'target_cube'
    obj.header.frame_id = 'panda_hand' if attached else 'world'
    obj.pose.orientation.w = 1.
    obj.primitives = [SolidPrimitive(type=1, dimensions=[.05, .05, .08])]
    local = Pose()
    local.orientation.w = 1.
    obj.primitive_poses = [local]
    if attached:
        message.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name='panda_hand', object=obj)]
    else:
        message.world.collision_objects = [obj]
    message.allowed_collision_matrix.entry_names = ['target_cube', 'panda_hand']
    message.allowed_collision_matrix.entry_values = [AllowedCollisionEntry(enabled=[False, False]),
                                                    AllowedCollisionEntry(enabled=[False, False])]
    return message


@pytest.mark.parametrize('attached', [True, False])
def test_actual_octet_message_preserves_raw_yaml_and_exact_typed_value(attached):
    message = scene(attached)
    before = deepcopy(message)
    data = authority_representation(message)
    assert message == before
    assert not authority_representation_errors(data)
    raw, projected = yaml.safe_load(data['raw_yaml']), yaml.safe_load(data['observed_yaml'])
    raw_object = (raw['robot_state']['attached_collision_objects'][0]['object'] if attached
                  else raw['world']['collision_objects'][0])
    obj = (projected['robot_state']['attached_collision_objects'][0]['object'] if attached
           else projected['world']['collision_objects'][0])
    assert type(raw_object['operation']) is str and raw_object['operation'] == '\0'
    assert type(obj['operation']) is int and obj['operation'] == 0
    assert data['operation_bindings'][0]['raw_hex'] == '00'
    assert snapshot_errors(projected, raw)
    assert not snapshot_errors(projected, projected)


@pytest.mark.parametrize('damage', ['missing','schema','owner','id','hex','bool','changed_pose','raw','extra_binding'])
def test_projection_proof_rejects_mutation_or_untyped_fallback(damage):
    data = authority_representation(scene())
    binding = data['operation_bindings'][0]
    if damage == 'missing': data.pop('serialization_policy')
    elif damage == 'schema': data['operation_schema'] = 'char'
    elif damage == 'owner': binding['owner'] = 'world'
    elif damage == 'id': binding['id'] = 'other'
    elif damage == 'hex': binding['raw_hex'] = '01'
    elif damage == 'bool': binding['value'] = False
    elif damage == 'raw': data['raw_yaml'] = '{}'
    elif damage == 'extra_binding': data['operation_bindings'].append(deepcopy(binding))
    elif damage == 'changed_pose':
        value = yaml.safe_load(data['observed_yaml'])
        value['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['z'] = .1
        data['observed_yaml'] = yaml.safe_dump(value)
    assert authority_representation_errors(data)


def test_wrong_add_operation_is_not_repaired_into_valid_scene():
    message = scene()
    message.robot_state.attached_collision_objects[0].object.operation = b'\x01'
    data = authority_representation(message)
    assert not authority_representation_errors(data)
    value = yaml.safe_load(data['observed_yaml'])
    assert snapshot_errors(value, value)


def test_historical_authority_record_does_not_gain_a_typed_proof():
    path = private_fixture('native_source_fault_20261006/captures/source_absent_v1/source_fault_authority.json')
    old = json.loads(path.read_text())
    assert authority_representation_errors(old)
    with pytest.raises(ValueError, match='actual PlanningScene'):
        authority_representation(yaml.safe_load(old['observed_yaml']))


@pytest.mark.parametrize('damage', [None, 'future', 'stale', 'modified', 'wait', 'bool', 'missing'])
def test_raw_clock_diagnostics_cannot_claim_rewritten_or_future_feedback(damage):
    item = dict(native_recovery_clock_alignment_policy='immutable_clock_catchup_v1',
                native_recovery_clock_waits=[dict(stamp_s=10.005, initial_ros_s=10., accepted_ros_s=10.006,
                  received_wall_s=100., accepted_wall_s=100.006, wait_wall_s=.006, message_modified=False)])
    entry = item['native_recovery_clock_waits'][0]
    if damage == 'future': entry['accepted_ros_s']=10.
    elif damage == 'stale': entry['accepted_wall_s']=100.2
    elif damage == 'modified': entry['message_modified']=True
    elif damage == 'wait': entry['wait_wall_s']=.16
    elif damage == 'bool': entry['stamp_s']=True
    elif damage == 'missing': item.pop('native_recovery_clock_alignment_policy')
    assert bool(clock_alignment_errors(item)) is (damage is not None)
