"""Typed ROSIDL octet projection for new read-only authority captures."""
from collections.abc import Mapping
from copy import deepcopy

import yaml

POLICY = 'rosidl_octet_authority_v1'


def plain(value):
    if isinstance(value, Mapping):
        return {key: plain(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [plain(item) for item in value]
    return value


def authority_representation(scene):
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from rosidl_runtime_py.convert import message_to_ordereddict, message_to_yaml
    if not isinstance(scene, PlanningScene):
        raise ValueError('authority projection requires an actual PlanningScene message')
    if CollisionObject.get_fields_and_field_types()['operation'] != 'octet':
        raise ValueError('authority operation ROSIDL schema differs')
    bindings = []

    def object_record(obj, owner):
        if not isinstance(obj, CollisionObject) or type(obj.operation) is not bytes or len(obj.operation) != 1:
            raise ValueError('authority operation is not the typed one-byte ROSIDL octet')
        value = plain(message_to_ordereddict(obj))
        value['operation'] = obj.operation[0]
        bindings.append(dict(id=obj.id, owner=owner, slot_type='octet', raw_type='bytes',
                             raw_hex=obj.operation.hex(), value=obj.operation[0]))
        return value

    attachments = []
    for body in scene.robot_state.attached_collision_objects:
        entry = plain(message_to_ordereddict(body))
        entry['object'] = object_record(body.object, 'attached')
        attachments.append(entry)
    scope = dict(is_diff=scene.is_diff, robot_model_name=scene.robot_model_name,
                 robot_state=dict(is_diff=scene.robot_state.is_diff, attached_collision_objects=attachments),
                 world=dict(collision_objects=[object_record(obj, 'world') for obj in scene.world.collision_objects
                                               if obj.id == 'target_cube']),
                 allowed_collision_matrix=plain(message_to_ordereddict(scene.allowed_collision_matrix)))
    return dict(serialization_policy=POLICY, operation_schema='octet', operation_bindings=bindings,
                raw_yaml=message_to_yaml(scene), observed_yaml=yaml.safe_dump(scope, sort_keys=False))


def authority_representation_errors(record):
    """Require raw/typed proof; this is not a legacy string-coercion fallback."""
    try:
        if record['serialization_policy'] != POLICY or record['operation_schema'] != 'octet':
            raise ValueError('authority typed serialization policy missing')
        raw = yaml.safe_load(record['raw_yaml'])
        projected = yaml.safe_load(record['observed_yaml'])
        expected = dict(is_diff=raw['is_diff'], robot_model_name=raw['robot_model_name'],
                        robot_state=dict(is_diff=raw['robot_state']['is_diff'],
                          attached_collision_objects=deepcopy(raw['robot_state']['attached_collision_objects'])),
                        world=dict(collision_objects=[deepcopy(obj) for obj in raw['world']['collision_objects']
                                                      if obj['id']=='target_cube']),
                        allowed_collision_matrix=deepcopy(raw['allowed_collision_matrix']))
        objects = [(body['object'], 'attached') for body in expected['robot_state']['attached_collision_objects']]
        objects += [(obj, 'world') for obj in expected['world']['collision_objects']]
        if len(record['operation_bindings']) != len(objects) or not objects:
            raise ValueError('authority operation binding count differs')
        for (obj, owner), binding in zip(objects, record['operation_bindings']):
            value = obj['operation']
            if (type(value) is not str or len(value) != 1 or ord(value) > 255
                    or binding['id'] != obj['id'] or binding['owner'] != owner or binding['slot_type'] != 'octet'
                    or binding['raw_type'] != 'bytes' or type(binding['value']) is not int
                    or binding['value'] != ord(value) or binding['raw_hex'] != bytes([ord(value)]).hex()):
                raise ValueError('authority typed octet does not exactly bind raw ROSIDL YAML')
            obj['operation'] = binding['value']
        if projected != expected:
            raise ValueError('authority projection changed fields beyond typed octet/scope')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError, yaml.YAMLError) as error:
        return ['authority representation: '+str(error)]
