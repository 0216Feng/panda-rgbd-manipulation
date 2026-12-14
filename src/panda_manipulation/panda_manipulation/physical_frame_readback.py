"""Offline Gazebo parent-frame composition, independent of joint-state FK."""
from math import isfinite, sqrt

from .geometry import PoseSpec, Vector3, Quaternion, compose_pose, relative_pose, quaternion_from_euler

POLICY = 'gazebo_parent_frame_readback_v1'


def identity(frame):
    return PoseSpec(frame, Vector3(0., 0., 0.), Quaternion(0., 0., 0., 1.))


def checked_pose(value):
    p, q = value.position, value.orientation
    numbers = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
    if (any(type(v) not in (int, float) or not isfinite(v) for v in numbers)
            or abs(sqrt(sum(v*v for v in numbers[3:]))-1.) > 1e-6):
        raise ValueError('invalid physical pose')
    return PoseSpec('world', Vector3(*numbers[:3]), Quaternion(*numbers[3:]))


class PoseGraph:
    """Resolve unscoped names using a frozen Scene hierarchy and entity IDs."""

    def __init__(self, scene):
        self.entities = {}
        self.paths = {}
        self._models(scene.model)

    def _insert(self, item, parent, path):
        if (type(item.id) is not int or item.id <= 0 or item.id in self.entities
                or not item.name or '::' in item.name or path in self.paths):
            raise ValueError('ambiguous scene identity')
        self.entities[item.id] = dict(name=item.name, parent=parent, path=path)
        self.paths[path] = item.id

    def _models(self, items, parent=None, prefix=''):
        for model in items:
            path = prefix + model.name
            self._insert(model, parent, path)
            for link in model.link:
                self._insert(link, model.id, path+'::'+link.name)
            self._models(model.model, model.id, path+'::')

    def anchor(self, urdf, link, model='panda'):
        parents = {}
        for joint in urdf.findall('joint'):
            child = joint.find('child')
            if child is None or not child.get('link') or child.get('link') in parents:
                raise ValueError('ambiguous URDF joint child')
            parents[child.get('link')] = joint
        chain, seen, current = [], set(), link
        while model+'::'+current not in self.paths:
            if current in seen:
                raise ValueError('cyclic fixed frame chain')
            seen.add(current)
            if current not in parents:
                raise ValueError('requested frame has no physical or fixed ancestor')
            joint = parents[current]
            if joint.get('type') != 'fixed':
                raise ValueError('physical link missing across a non-fixed joint')
            parent, origin = joint.find('parent'), joint.find('origin')
            if parent is None or not parent.get('link'):
                raise ValueError('fixed joint parent is missing')
            xyz = [0., 0., 0.] if origin is None else [float(v) for v in origin.get('xyz', '0 0 0').split()]
            rpy = [0., 0., 0.] if origin is None else [float(v) for v in origin.get('rpy', '0 0 0').split()]
            if len(xyz) != 3 or len(rpy) != 3 or any(not isfinite(v) for v in xyz+rpy):
                raise ValueError('invalid fixed origin')
            chain.append(PoseSpec(current, Vector3(*xyz), quaternion_from_euler(*rpy)))
            current = parent.get('link')
        local = identity(current)
        for offset in reversed(chain):
            local = compose_pose(local, offset, current)
        return self.paths[model+'::'+current], local, dict(requested_link=link, physical_link=current,
            fixed_joints=len(chain), fixed_transform=local.as_dict(), derived_rigid_frame=bool(chain))

    def world_poses(self, message, required):
        values = {}
        for pose in message.pose:
            if pose.id in values:
                raise ValueError('duplicate pose entity')
            values[pose.id] = pose

        def world(entity, seen=()):
            if entity in seen:
                raise ValueError('cyclic scene transform')
            if entity not in self.entities or entity not in values:
                raise ValueError('required physical entity/ancestor missing')
            meta, value = self.entities[entity], values[entity]
            if meta['name'] != value.name:
                raise ValueError('scene/pose identity changed')
            local = checked_pose(value)
            if meta['parent'] is None:
                return local
            return compose_pose(world(meta['parent'], seen+(entity,)), local, 'world')

        return {entity: world(entity) for entity in required}


def project(scene, messages, urdf, *, model='panda', base='panda_link0', hand='panda_hand', target='target_cube'):
    graph = PoseGraph(scene)
    base_id, base_local, base_info = graph.anchor(urdf, base, model)
    hand_id, hand_local, hand_info = graph.anchor(urdf, hand, model)
    if target not in graph.paths or graph.entities[graph.paths[target]]['parent'] is not None:
        raise ValueError('target must be a declared top-level model')
    target_id = graph.paths[target]
    rows, previous = [], 0
    for message in messages:
        sec, nsec = message.header.stamp.sec, message.header.stamp.nsec
        if type(sec) is not int or type(nsec) is not int or sec < 0 or not 0 <= nsec < 1000000000:
            raise ValueError('invalid physical simulation stamp')
        stamp = sec*1000000000+nsec
        if stamp <= previous:
            raise ValueError('physical simulation clock did not increase')
        previous = stamp
        poses = graph.world_poses(message, [base_id, hand_id, target_id])
        base_pose = compose_pose(poses[base_id], base_local, 'world')
        hand_pose = compose_pose(poses[hand_id], hand_local, 'world')
        rows.append(dict(stamp_ns=stamp, physical_base=base_pose.as_dict(), physical_hand=hand_pose.as_dict(),
            physical_target=poses[target_id].as_dict(), physical_base_to_hand=relative_pose(base_pose, hand_pose, base).as_dict(),
            physical_hand_to_target=relative_pose(hand_pose, poses[target_id], hand).as_dict()))
    if not rows:
        raise ValueError('no physical pose frames')
    return dict(policy=POLICY, frames=rows, base_anchor=base_info, hand_anchor=hand_info,
        same_pose_vector_timestamp=True, physical_hand_frame_may_be_rigidly_derived=True,
        joint_fk_used_for_hand_pose=False, acquisition_exactly_synchronized_with_joints=False,
        held_transfer_verified=False, grasp_success_verified=False, qualification=False)
