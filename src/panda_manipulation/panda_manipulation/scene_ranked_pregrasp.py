"""Rank the complete shared queue by a sampled palm-to-obstacle proxy."""
from copy import deepcopy
from math import hypot, isfinite

from .execution_scene_readback import _pose
from .geometry import PoseSpec, Vector3, compose_pose, relative_pose
from .grasp_standoff import adjust
from .shared_grasp_candidates import object_frame_candidates, shared_payload

POLICY = 'observed_box_palm_approach_order_v1'
OBSERVATION = 'pregrasp_ranking_scene'
FRAME = 'panda_link0'
PAD_ORDER = 'paired_unshifted_scores_v1'


def _point(pose):
    if pose['frame_id'] != FRAME:
        raise ValueError('expected a base-frame grasp candidate')
    return _pose(pose).position


def _box(observation):
    obj = observation['obstacle']
    if (obj['id'] != 'obstacle_block' or obj['header']['frame_id'] not in (FRAME, 'world')
            or obj['operation'] != 0 or len(obj['primitives']) != 1 or len(obj['primitive_poses']) != 1
            or any(obj[key] for key in ('meshes', 'planes', 'subframe_names'))):
        raise ValueError('ranking requires one observed obstacle box')
    shape = obj['primitives'][0]
    size = shape['dimensions']
    if (shape['type'] != 1 or len(size) != 3
            or any(type(x) not in (int, float) or not isfinite(x) or not 0. < x <= 3. for x in size)):
        raise ValueError('ranking obstacle dimensions are invalid')
    pose = compose_pose(_pose(obj['pose']), _pose(obj['primitive_poses'][0]), obj['header']['frame_id'])
    transform = observation['base_from_world']
    if pose.frame_id == 'world':
        pose = compose_pose(_pose(transform), pose, FRAME)
    elif transform is not None:
        raise ValueError('unexpected transform for a base-frame obstacle')
    return pose, tuple(x / 2. for x in size)


def _scores(candidate, box, half_sizes):
    a, b = (_point(candidate[name]) for name in ('pre_grasp_pose', 'grasp_pose'))
    distances = []
    for i in range(5):
        t = i / 4.
        position = Vector3(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z))
        local = relative_pose(box, PoseSpec(FRAME, position, box.orientation), 'obstacle').position
        distances.append(hypot(*(max(0., abs(v) - s) for v, s in zip((local.x, local.y, local.z), half_sizes))))
    return round(min(distances) * 1e6), round(sum(distances) / len(distances) * 1e6)


def rank(queue, scene_event):
    order = [candidate['candidate_id'] for _, candidate in queue]
    if order != [row[0] for row in object_frame_candidates()]:
        raise ValueError('scene ranking requires the full unmodified candidate inventory')
    box, half_sizes = _box(scene_event[OBSERVATION])
    indexed = {candidate['candidate_id']: (yaw, candidate) for yaw, candidate in queue}
    rows = []
    for identifier in order:
        minimum, mean = _scores(indexed[identifier][1], box, half_sizes)
        rows.append(dict(candidate_id=identifier, minimum_um=minimum, mean_um=mean))
    rows.sort(key=lambda row: (-row['minimum_um'], -row['mean_um']))
    receipt = dict(policy=POLICY, ready_scene_sequence=scene_event['sequence'], scores=rows)
    return [indexed[row['candidate_id']] for row in rows], receipt


def observe(node, scene):
    from rclpy.time import Time
    from rosidl_runtime_py.convert import message_to_ordereddict
    from tf2_ros import TransformException

    objects = [obj for obj in scene.world.collision_objects if obj.id == 'obstacle_block']
    if len(objects) != 1:
        raise ValueError('ranking obstacle missing or ambiguous in MoveIt')
    obj = deepcopy(message_to_ordereddict(objects[0]))
    obj['operation'] = ord(obj['operation'])
    transform = None
    if obj['header']['frame_id'] == 'world':
        try:
            tf = node.tf_buffer.lookup_transform(FRAME, 'world', Time()).transform
        except TransformException as error:
            raise ValueError('ranking obstacle frame unavailable') from error
        transform = dict(position={k: getattr(tf.translation, k) for k in 'xyz'},
                         orientation={k: getattr(tf.rotation, k) for k in 'xyzw'})
    result = dict(obstacle=obj, base_from_world=transform)
    _box(result)
    return result


def from_contract(contract,pad_case):
    candidates = shared_payload(
        PoseSpec(FRAME, _point(contract['target_center']), _pose(contract['target_center']).orientation),
        PoseSpec(FRAME, _point(contract['place_center']), _pose(contract['place_center']).orientation),
        contract['task_geometry_policy'])
    if contract != candidates['shared_grasp_contract']:
        raise ValueError('scene-ranked candidate geometry differs')
    return [(c['orientation_yaw_offset_deg'],c) for c in adjust(candidates['candidates'],pad_case=pad_case)]


def paired_rank(queue,event,contract,case):
    if case not in ('original','centered') or [c['candidate_id'] for _,c in queue]!=[r[0] for r in object_frame_candidates()]:
        raise ValueError('invalid paired ranking inventory')
    ordered,receipt=rank(from_contract(contract,'original'),event)
    by_id={c['candidate_id']:(yaw,c) for yaw,c in queue}
    receipt['geometry_basis']=PAD_ORDER
    return [by_id[c['candidate_id']] for _,c in ordered],receipt


def replay(task, receipt):
    from .ordered_lazy_pregrasp import _ready
    sequence=receipt['ready_scene_sequence']
    if type(sequence) is not int or sequence!=1:raise ValueError('ranking scene is not the initial acknowledged READY_WORLD event')
    event=task['payload_contact_events'][sequence-1];_ready(event,sequence)
    if task.get('enable_tilted_grasp_standoff') is not True:raise ValueError('scene-ranked candidate geometry differs')
    contract=task['shared_grasp_contract'];case=task.get('center_pad_case','none')
    queue=from_contract(contract,case)
    if task.get('center_pad_rank_basis')==PAD_ORDER:
        ordered,expected=paired_rank(queue,event,contract,case)
    else:
        ordered,expected=rank(queue,event)
    if receipt != expected:
        raise ValueError('scene ranking receipt differs from the live obstacle and shared geometry')
    return [candidate['candidate_id'] for _, candidate in ordered]
