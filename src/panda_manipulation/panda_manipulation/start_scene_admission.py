"""Verify the initial state, active scene and hand FK before any task motion."""
from collections import deque
from copy import deepcopy
import hashlib
import json
from math import isclose, isfinite, sqrt
from pathlib import Path
import re
import threading
import time
import xml.etree.ElementTree as ET

from .geometry import PoseSpec, Vector3, Quaternion, compose_pose, relative_pose

POLICY = 'shared_start_scene_admission_v1'
STATIC_FK_REPLAY = 'fixed_panda_mount_same_urdf_replay_v1'
STATE_PUBLISHER = 'robot_state_publisher'
RSP_PARAMETER_PATH = '/robot_state_publisher'
START_SCENE_READY_ENDPOINT = '/shared_start_scene_admission/discovery_ready'
START_SCENE_GUARDED_ENDPOINT = '/shared_start_scene_admission/guarded'
DISCOVERY_READINESS_POLICY = 'shared_start_scene_discovery_readiness_v1'
DISCOVERY_ENDPOINTS = ('/move_group/get_parameters', '/get_planning_scene',
                       '/panda_static_scene_ready', '/compute_fk')


def discovery_reply_ready(response):
    try:
        payload = json.loads(response.message)
        return (response.success is True and isinstance(payload, dict)
                and payload.get('policy') == DISCOVERY_READINESS_POLICY
                and payload.get('missing') == []
                and payload.get('authority_reads_started') is False
                and payload.get('motion_commanded') is False)
    except (TypeError, ValueError, AttributeError):
        return False

NAMES = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2']
HOME = [0., -.785, 0., -2.356, 0., 1.571, .785, .04, .04]
POSITION_LIMITS = [.0005]*7 + [.00005]*2
MAX_AGE_S = .5


def sha(data):
    return hashlib.sha256(data).hexdigest()


def identity(value):
    return sha(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode())


def fk_shape(answer):
    return dict(code=answer.error_code.val, links=list(answer.fk_link_names),
                frames=[pose.header.frame_id for pose in answer.pose_stamped])


def fixed_mount_pose_matches(pose, xyz):
    """Check the fixed mount without depending on the live world parser."""
    expected = [*xyz, 0., 0., 0., 1.]
    return type(pose) is list and len(pose) == len(expected) == 7 and all(
        type(actual) in (int, float) and isfinite(actual)
        and isclose(actual, reference, abs_tol=1e-8, rel_tol=0.)
        for actual, reference in zip(pose, expected, strict=True)
    )


def fixed_mount_sample(message, xyz):
    mounts = [tf for tf in message.transforms if tf.child_frame_id == 'panda_link0']
    if len(mounts) != 1 or mounts[0].header.frame_id != 'world':
        return None
    tf = mounts[0]
    p, q, stamp = tf.transform.translation, tf.transform.rotation, tf.header.stamp
    pose = [p.x, p.y, p.z, q.x, q.y, q.z, abs(q.w)]
    if not fixed_mount_pose_matches(pose, xyz):
        return None
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return None
    return dict(stamp_ns=stamp.sec*1_000_000_000+stamp.nanosec, pose=pose)


def validate_static_fk_replay(record):
    value = record['fixed_mount_replay']
    observed = value['mount_after']
    if (value['policy'] != STATIC_FK_REPLAY or value['refresh_acknowledged'] is not True
            or value['original_fk'] != dict(code=-21, links=['panda_hand'], frames=['world'])
            or re.fullmatch('[0-9a-f]{64}', value['robot_state_publisher_urdf_sha256']) is None
            or re.fullmatch('[0-9a-f]{32}', value['discovered_static_publisher_gid']) is None
            or not 0 < value['request_ros_ns'] <= observed['stamp_ns']
            or not value['mount_before_stamp_ns'] < observed['stamp_ns']
            or not 0 < value['original_joint_stamp_ns'] < record['joint_state']['stamp_ns']
            or not fixed_mount_pose_matches(observed['pose'],record['expected_geometry']['base_translation_world'])
            or value['original_scene_sha256'] != record['active_scene']['signature_sha256']):
        raise ValueError('bounded static-frame FK recovery evidence differs')


class JointReadbackError(ValueError):
    def __init__(self, reason, message, joint=None, *, witness=None):
        super().__init__(message)
        self.reason = reason
        self.joint = joint
        self.witness = witness


class InitialScenePlaceholder(ValueError):
    """The authority has returned its uninitialized startup joint state."""


def joint_record(message, now_s, receipt_age_s, check_home=True, steady_now_s=None, *, now_ns=None):
    observed_monotonic_s = time.monotonic() if steady_now_s is None else steady_now_s
    stamp_ns = message.header.stamp.sec*1000000000 + message.header.stamp.nanosec
    if now_ns is not None and (type(now_ns) is not int or now_ns<=0 or now_s!=now_ns/1e9):
        raise JointReadbackError('invalid_ros_clock','initial joint observation clock is invalid')
    age_ns = now_ns-stamp_ns if now_ns is not None else None
    age = (age_ns/1e9) if age_ns is not None else now_s-stamp_ns*1e-9
    if (message.header.stamp.sec < 0 or not 0 <= message.header.stamp.nanosec < 1000000000
            or stamp_ns <= 0 or not isfinite(age)):
        raise JointReadbackError('invalid_joint_stamp','initial joint stamp is missing or invalid')
    if age<0.:
        witness=None if now_ns is None else dict(reason='future_joint_stamp',now_ns=now_ns,
            stamp_ns=stamp_ns,age_ns=age_ns)
        raise JointReadbackError('future_joint_stamp','initial joints are future-dated',witness=witness)
    if age>MAX_AGE_S:
        raise JointReadbackError('stale_joint_stamp','initial joint stamp is stale')
    if not 0.<=receipt_age_s<=MAX_AGE_S:
        raise JointReadbackError('invalid_receipt_age','initial joint receipt is future-dated or stale')
    if (len(message.name) != len(message.position) or len(message.name) != len(message.velocity)
            or len(set(message.name)) != len(message.name) or any(not name for name in message.name)):
        raise JointReadbackError('invalid_joint_arrays','initial joint arrays are incomplete or duplicated')
    indices = {name: i for i, name in enumerate(message.name)}
    if any(name not in indices for name in NAMES):
        raise JointReadbackError('missing_joint','initial Panda joints are incomplete')
    positions = [message.position[indices[name]] for name in NAMES]
    velocities = [message.velocity[indices[name]] for name in NAMES]
    for i, (position, velocity) in enumerate(zip(positions, velocities)):
        if not isfinite(position) or not isfinite(velocity):
            raise JointReadbackError('nonfinite_joint','initial joints are nonfinite',NAMES[i])
        limit=.02 if i < 7 else .002
        if abs(velocity) > limit:
            witness=None if now_ns is None else dict(reason='moving_joint',now_ns=now_ns,stamp_ns=stamp_ns,
                age_ns=age_ns,joint=NAMES[i],velocity=velocity,limit=limit,unit='rad/s' if i<7 else 'm/s')
            raise JointReadbackError('moving_joint','initial joints are moving',NAMES[i],witness=witness)
        if check_home and abs(position-HOME[i]) > POSITION_LIMITS[i]:
            raise JointReadbackError('outside_home','initial joints differ from predeclared admission envelope',NAMES[i])
    return dict(names=NAMES, positions=positions, velocities=velocities, stamp_ns=stamp_ns,
                ros_now_s=now_s, header_age_s=age, receipt_age_s=receipt_age_s,
                observed_monotonic_s=observed_monotonic_s,
                received_monotonic_s=observed_monotonic_s-receipt_age_s,
                positions_rewritten=False, timestamps_rewritten=False)


def pose_record(message, frame):
    p, q = message.position, message.orientation
    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
    if any(not isfinite(v) for v in values) or abs(sqrt(sum(v*v for v in values[3:]))-1.) > 1e-8:
        raise ValueError('active scene pose is malformed')
    return PoseSpec(frame, Vector3(p.x,p.y,p.z), Quaternion(q.x,q.y,q.z,q.w))


def canonical_acm(matrix):
    names = list(matrix.entry_names)
    defaults = list(matrix.default_entry_names)
    rows = matrix.entry_values
    if (len(set(names)) != len(names) or any(not name for name in names) or len(rows) != len(names)
            or any(len(row.enabled) != len(names) for row in rows)
            or len(set(defaults)) != len(defaults) or len(defaults) != len(matrix.default_entry_values)
            or any(not name for name in defaults)):
        raise ValueError('active ACM is incomplete or duplicated')
    if any(rows[i].enabled[j] != rows[j].enabled[i] for i in range(len(names)) for j in range(len(names))):
        raise ValueError('active ACM is asymmetric')
    ordered = sorted(names)
    indices = {name: i for i, name in enumerate(names)}
    return dict(names=ordered, rows=[[bool(rows[indices[a]].enabled[indices[b]]) for b in ordered] for a in ordered],
                defaults=[list(pair) for pair in sorted(zip(defaults, map(bool, matrix.default_entry_values)))])


def static_objects(scene,geometry):
    expected = {box['id']: dict(box, shape='box') for box in geometry['boxes'] if box['id'] != 'target_cube'}
    expected.update({plane['id']: dict(plane, shape='plane') for plane in geometry['planes']})
    objects = scene.world.collision_objects
    if len(objects) != len(expected) or {obj.id for obj in objects} != set(expected):
        raise ValueError('active static object inventory differs before target insertion')
    mounting = PoseSpec('world', Vector3(*geometry['base_translation_world']), Quaternion(0.,0.,0.,1.))
    observed = []
    for obj in sorted(objects, key=lambda item: item.id):
        if obj.operation != b'\x00' or obj.meshes or obj.mesh_poses or obj.subframe_names or obj.subframe_poses:
            raise ValueError('active object operation or shape scope differs')
        frame = obj.header.frame_id
        if frame not in ('world', 'panda_link0'):
            raise ValueError('active static object has an unsupported frame')
        spec = expected[obj.id]
        if spec['shape'] == 'box':
            if len(obj.primitives) != 1 or len(obj.primitive_poses) != 1 or obj.planes or obj.plane_poses:
                raise ValueError('active box shape count differs')
            primitive = obj.primitives[0]
            shape = list(primitive.dimensions)
            if primitive.type != 1 or shape != spec['size']:
                raise ValueError('active box dimensions differ')
            local = obj.primitive_poses[0]
        else:
            if len(obj.planes) != 1 or len(obj.plane_poses) != 1 or obj.primitives or obj.primitive_poses:
                raise ValueError('active plane shape count differs')
            shape = list(obj.planes[0].coef)
            if shape != spec['coefficients']:
                raise ValueError('active plane coefficients differ')
            local = obj.plane_poses[0]
        pose = compose_pose(pose_record(obj.pose, frame), pose_record(local, frame), frame)
        if frame == 'world':
            pose = relative_pose(mounting, pose, 'panda_link0')
        xyz = [pose.position.x, pose.position.y, pose.position.z]
        q = pose.orientation
        if (any(abs(a-b) > 1e-8 for a,b in zip(xyz, spec['pose_xyz']))
                or max(abs(q.x),abs(q.y),abs(q.z),abs(abs(q.w)-1.)) > 1e-8):
            raise ValueError('active static shape transform differs')
        # Preserve measured floats; matching signatures are not rounded into equality.
        observed.append(dict(id=obj.id, shape=spec['shape'], dimensions=shape, position=xyz,
                             orientation=[q.x,q.y,q.z,abs(q.w)]))
    return observed


def scene_record(scene, geometry, measured, robot_name, allowed_pairs=()):
    if scene.is_diff or scene.robot_state.is_diff or scene.robot_model_name != robot_name:
        raise ValueError('authoritative scene is a diff or uses another model')
    if scene.robot_state.attached_collision_objects or scene.world.octomap.octomap.data:
        raise ValueError('initial scene contains attachments or an unaccounted octomap')
    if scene.robot_state.multi_dof_joint_state.joint_names:
        raise ValueError('initial scene has unsupported floating joints')
    names, positions = list(scene.robot_state.joint_state.name), list(scene.robot_state.joint_state.position)
    if len(names) != len(positions) or len(set(names)) != len(names) or any(name not in names for name in NAMES):
        raise ValueError('authoritative scene joints are incomplete')
    values = [positions[names.index(name)] for name in NAMES]
    if any(not isfinite(v) or abs(v-measured['positions'][i]) > POSITION_LIMITS[i] for i,v in enumerate(values)):
        joints = scene.robot_state.joint_state
        if (len(names) == len(NAMES) and all(v == 0. for v in values)
                and joints.header.stamp.sec == joints.header.stamp.nanosec == 0
                and not len(joints.velocity) and not len(joints.effort)):
            # An otherwise invalid collision scene must not be retried.
            _scene_signature(scene, geometry, allowed_pairs)
            raise InitialScenePlaceholder('authoritative scene joints disagree with fresh feedback')
        raise ValueError('authoritative scene joints disagree with fresh feedback')
    signature = _scene_signature(scene, geometry, allowed_pairs)
    return dict(signature=signature, signature_sha256=identity(signature), measured_scene_positions=values,
                numeric_geometry_tolerance_m=1e-8, raw_geometry_rounded=False,
                target_scope='absent_before_task_insertion', model_name=robot_name)


def _scene_signature(scene, geometry, allowed_pairs):
    observed=static_objects(scene,geometry)
    acm = canonical_acm(scene.allowed_collision_matrix)
    if 'target_cube' in acm['names'] or any(name == 'target_cube' for name,_ in acm['defaults']):
        raise ValueError('initial ACM contains task target permissions')
    declared = {tuple(sorted(pair)) for pair in allowed_pairs}
    declared.update(tuple(sorted((pair['object'],pair['link']))) for pair in geometry['mounting_contacts'])
    if any(enabled for _,enabled in acm['defaults']):
        raise ValueError('initial ACM has a blanket default permission')
    for i,a in enumerate(acm['names']):
        for j,b in enumerate(acm['names']):
            if a != b and acm['rows'][i][j] != (tuple(sorted((a,b))) in declared):
                raise ValueError('initial ACM differs from SRDF/mounting permissions')
    if any(a not in acm['names'] or b not in acm['names'] for a,b in declared):
        raise ValueError('initial ACM lacks declared model/mounting pairs')
    padding = sorted([item.link_name,item.padding] for item in scene.link_padding)
    scales = sorted([item.link_name,item.scale] for item in scene.link_scale)
    if (len({name for name,_ in padding}) != len(padding) or len({name for name,_ in scales}) != len(scales)
            or any(not name or not isfinite(v) or v != 0. for name,v in padding)
            or any(not name or not isfinite(v) or v != 1. for name,v in scales)):
        raise ValueError('initial collision padding/scale differs from unmodified model')
    return dict(frame='panda_link0', objects=observed, acm=acm, link_padding=padding, link_scale=scales)


def read_initial_scene(observe, geometry, robot_name, allowed_pairs, deadline, on_placeholder):
    """Reacquire a cold scene only after a later independent joint sample."""
    after_stamp_ns = None
    while time.monotonic() < deadline:
        scene, message, measured, publisher = observe(after_stamp_ns)
        if after_stamp_ns is not None and measured['stamp_ns'] <= after_stamp_ns:
            raise ValueError('startup scene reacquisition lacks a later measured joint sample')
        try:
            record = scene_record(scene, geometry, measured, robot_name, allowed_pairs)
        except InitialScenePlaceholder:
            after_stamp_ns = measured['stamp_ns']
            on_placeholder()
        else:
            return message, measured, publisher, record
    raise ValueError('initial scene did not initialize within unchanged 2 s admission budget')


def validate_readback(value, measured=None):
    joint = value['joint_state']
    if (joint['names'] != NAMES or len(joint['positions']) != 9 or len(joint['velocities']) != 9
            or type(joint['stamp_ns']) is not int or joint['stamp_ns'] <= 0
            or joint['header_age_s'] != joint['ros_now_s']-joint['stamp_ns']*1e-9
            or not 0 <= joint['header_age_s'] <= MAX_AGE_S or not 0 <= joint['receipt_age_s'] <= MAX_AGE_S
            or not 0 <= value['wall_elapsed_s'] <= 2. or value['requested_scene_components'] != 1023):
        raise ValueError('initial admission freshness, shape or budget differs')
    for i,(p,v) in enumerate(zip(joint['positions'],joint['velocities'])):
        if not isfinite(p) or not isfinite(v) or abs(p-HOME[i]) > POSITION_LIMITS[i] or abs(v) > (.02 if i < 7 else .002):
            raise ValueError('initial admission contains moving or mismatched joints')
    for key in ('robot_description_sha256','robot_description_semantic_sha256','world_sha256'):
        if re.fullmatch('[0-9a-f]{64}',value[key]) is None:
            raise ValueError('initial admission model/world binding missing')
    if (value['policy'] != POLICY or value['verified'] is not True or value['motion_commanded'] is not False
            or value['joint_state']['positions_rewritten'] is not False
            or value['joint_state']['timestamps_rewritten'] is not False
            or value['active_scene']['signature_sha256'] != identity(value['active_scene']['signature'])):
        raise ValueError('initial admission provenance differs')
    if 'fixed_mount_replay' in value:
        validate_static_fk_replay(value)
    if measured is not None:
        current_age = measured['ros_now_s']-joint['stamp_ns']*1e-9
        receipt_age = measured['observed_monotonic_s']-joint['received_monotonic_s']
        if not 0 <= current_age <= MAX_AGE_S or not 0 <= receipt_age <= MAX_AGE_S:
            raise ValueError('initial admission became stale during transport')
        if any(abs(a-b) > limit for a,b,limit in zip(measured['positions'],value['joint_state']['positions'],POSITION_LIMITS)):
            raise ValueError('task start moved since shared admission')
    return deepcopy(value)


def paired_admission_errors(first, second):
    try:
        first = validate_readback(first)
        second = validate_readback(second)
        for key in ('world_sha256','robot_description_sha256','robot_description_semantic_sha256'):
            if first[key] != second[key]:
                raise ValueError('paired model/world fingerprints differ')
        if first['active_scene']['signature'] != second['active_scene']['signature']:
            raise ValueError('paired full static geometry/ACM/padding signatures differ')
        differences = [abs(a-b) for a,b in zip(first['joint_state']['positions'],second['joint_state']['positions'])]
        if any(delta > 2*limit for delta,limit in zip(differences,POSITION_LIMITS)):
            raise ValueError('paired initial joint envelope differs')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return ['shared initial admission: '+str(error)]


def replay_readback(value):
    """Bind the canonical projection to original typed ROS YAML, without task execution."""
    import yaml
    from rosidl_runtime_py.set_message import set_message_fields
    from sensor_msgs.msg import JointState
    from moveit_msgs.msg import PlanningScene, CollisionObject
    validate_readback(value)
    raw_scene = yaml.safe_load(value['raw_scene_yaml'])
    if CollisionObject.get_fields_and_field_types()['operation'] != 'octet':
        raise ValueError('admission collision operation schema differs')
    for obj in raw_scene['world']['collision_objects']:
        operation = obj['operation']
        if type(operation) is not str or len(operation) != 1 or ord(operation) > 255:
            raise ValueError('admission original YAML octet representation differs')
        obj['operation'] = bytes([ord(operation)])
    scene = PlanningScene()
    set_message_fields(scene, raw_scene)
    joints = JointState()
    set_message_fields(joints, yaml.safe_load(value['raw_joint_yaml']))
    original = value['joint_state']
    replayed = joint_record(joints,original['ros_now_s'],original['receipt_age_s'],
                            steady_now_s=original['observed_monotonic_s'])
    if replayed != original:
        raise ValueError('initial admission joint projection differs from original YAML')
    observed = scene_record(scene,value['expected_geometry'],original,value['active_scene']['model_name'],
                            value['declared_srdf_pairs'])
    if observed != value['active_scene']:
        raise ValueError('initial admission scene projection differs from original YAML')
    return deepcopy(value)


def main(args=None):
    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    from moveit_msgs.msg import MoveItErrorCodes
    from moveit_msgs.srv import GetPlanningScene, GetPositionFK
    from rcl_interfaces.msg import Parameter, ParameterType
    from rcl_interfaces.srv import GetParameters, SetParameters
    from tf2_msgs.msg import TFMessage
    from rosidl_runtime_py.convert import message_to_yaml
    from .planning_world import collision_world_scene

    class Admission(Node):
        def __init__(self):
            super().__init__('start_scene_admission')
            self.declare_parameter('world_path', '')
            self.declare_parameter('mounting_xacro', '')
            self.declare_parameter('robot_description', '')
            self.declare_parameter('robot_description_semantic', '')
            self.descriptions = [self.get_parameter(key).value for key in ('robot_description','robot_description_semantic')]
            self.check_fk=self.declare_parameter('verify_workcell_fk',False).value
            self.finger_contact_profile = self.declare_parameter('finger_contact_profile', 'stock').value
            gate_discovery = self.declare_parameter('gate_start_scene_admission_discovery', False).value
            self.trace_timing=self.declare_parameter('trace_admission_timing', False).value
            self.timing_trace = deque(maxlen=16)
            self.robot_name = ET.fromstring(self.descriptions[0]).attrib['name']
            self.allowed_pairs = [(pair.attrib['link1'],pair.attrib['link2'])
                                  for pair in ET.fromstring(self.descriptions[1]).findall('disable_collisions')]
            self.world = Path(self.get_parameter('world_path').value)
            self.geometry = collision_world_scene(self.get_parameter('world_path').value,
                                                  self.get_parameter('mounting_xacro').value)
            self.group = ReentrantCallbackGroup()
            self.service_group = MutuallyExclusiveCallbackGroup()
            self.latest = None
            self.lock = threading.Lock()
            self.create_subscription(JointState, '/joint_states', self.on_joints, 10, callback_group=self.group)
            self.scene_client = self.create_client(GetPlanningScene, '/get_planning_scene', callback_group=self.group)
            self.model_client = self.create_client(GetParameters, '/move_group/get_parameters', callback_group=self.group)
            if self.check_fk:
                from panda_manipulation_cpp.endpoint_fk import EndpointFk
                self.kdl=EndpointFk(self.descriptions[0])
                self.fk_client=self.create_client(GetPositionFK,'/compute_fk',callback_group=self.group)
                self.rsp_read = self.create_client(GetParameters, RSP_PARAMETER_PATH+'/get_parameters', callback_group=self.group)
                self.rsp_refresh = self.create_client(SetParameters, RSP_PARAMETER_PATH+'/set_parameters', callback_group=self.group)
                self.last_mount = None
                qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.create_subscription(TFMessage, '/tf_static', self.on_fixed_mount, qos, callback_group=self.group)
            if gate_discovery:
                from .scene_manager import STATIC_SCENE_READY
                self.static_scene_ready = self.create_client(Trigger, STATIC_SCENE_READY, callback_group=self.group)
                # This endpoint is advertised only after the static scene writer reads back its applied geometry.
                self.admission_dependencies = (self.model_client, self.scene_client, self.static_scene_ready)
                if self.check_fk:
                    self.admission_dependencies += (self.fk_client,)
                # These endpoints exist independently of graph discovery. A successful
                # readiness reply is not an admission, and the legacy endpoint is unchanged.
                self.create_service(Trigger, START_SCENE_READY_ENDPOINT,
                                    self.report_discovery_readiness, callback_group=self.service_group)
                self.create_service(Trigger, START_SCENE_GUARDED_ENDPOINT,
                                    self.admit_with_discovered_dependencies, callback_group=self.service_group)
                if self.trace_timing:
                    self.discovery_trace_start_ns = time.monotonic_ns()
                    self.discovery_trace_seen = set()
                    self.trace_discovery('armed', None)
                self.discovery_timer = self.create_timer(
                    .05, self.advertise_when_discovered, callback_group=self.service_group,
                    clock=Clock(clock_type=ClockType.STEADY_TIME))
            else:
                self.advertise_admission()

        def advertise_admission(self):
            self.create_service(Trigger, '/shared_start_scene_admission', self.admit, callback_group=self.service_group)

        def trace_discovery(self, event, missing):
            self.get_logger().info('PANDA_START_SCENE_DISCOVERY_V1 ' + json.dumps(dict(
                event=event, missing=missing, elapsed_ns=time.monotonic_ns() - self.discovery_trace_start_ns),
                sort_keys=True))

        def missing_discovery_dependencies(self):
            names = DISCOVERY_ENDPOINTS if self.check_fk else DISCOVERY_ENDPOINTS[:-1]
            return tuple(name for name, client in zip(names, self.admission_dependencies, strict=True)
                         if not client.service_is_ready())

        def discovery_readiness_response(self, response, missing):
            response.success = not missing
            response.message = json.dumps(dict(policy=DISCOVERY_READINESS_POLICY, missing=missing,
                authority_reads_started=False, motion_commanded=False), sort_keys=True)
            return response

        def report_discovery_readiness(self, _request, response):
            return self.discovery_readiness_response(response, self.missing_discovery_dependencies())

        def admit_with_discovered_dependencies(self, request, response):
            missing = self.missing_discovery_dependencies()
            if missing:
                return self.discovery_readiness_response(response, missing)
            return self.admit(request, response)

        def advertise_when_discovered(self):
            if self.trace_timing:
                missing = self.missing_discovery_dependencies()
                # At most one record per combination of the four service states.
                if missing not in self.discovery_trace_seen:
                    self.discovery_trace_seen.add(missing)
                    self.trace_discovery('observed', missing)
                if missing:
                    return
            elif not all(client.service_is_ready() for client in self.admission_dependencies):
                return
            self.advertise_admission()
            self.discovery_timer.cancel()
            self.get_logger().info('Static scene ready and initial authority services discovered; startup admission is available')

        def on_joints(self, message):
            with self.lock:
                self.latest = (message, time.monotonic())

        def on_fixed_mount(self, message):
            observed = fixed_mount_sample(message, self.geometry['base_translation_world'])
            if observed is not None:
                with self.lock:
                    self.last_mount = observed, time.monotonic()

        def call(self, client, request, deadline, mark, stage):
            mark(stage + ':discovery')
            remaining = deadline-time.monotonic()
            if remaining <= 0 or not client.wait_for_service(timeout_sec=remaining):
                raise ValueError('initial authority service unavailable within 2 s budget')
            mark(stage + ':request')
            future = client.call_async(request)
            event = threading.Event()
            future.add_done_callback(lambda _: event.set())
            if not event.wait(max(0., deadline-time.monotonic())):
                client.remove_pending_request(future)
                raise ValueError('initial authority read exceeded 2 s budget')
            response = future.result()
            mark(stage + ':response')
            if response is None:
                raise ValueError('initial authority read returned no response')
            return response

        def measured(self, deadline, *, after_stamp_ns=None):
            reason = 'initial joints unavailable'
            while rclpy.ok() and time.monotonic() < deadline:
                with self.lock:
                    latest = self.latest
                if latest is not None:
                    message, receipt = latest
                    steady_now = time.monotonic()
                    try:
                        state = joint_record(message,self.get_clock().now().nanoseconds*1e-9,
                            steady_now-receipt,steady_now_s=steady_now)
                    except ValueError as error:
                        reason = str(error)
                    else:
                        if after_stamp_ns is None or state['stamp_ns'] > after_stamp_ns:
                            return message, state
                        reason = 'no later measured joints after startup scene placeholder'
                time.sleep(.01)
            raise ValueError(reason+' within unchanged 2 s admission budget')

        def authoritative_mount_publisher(self):
            expected = (STATE_PUBLISHER, '/')
            info = [row for row in self.get_publishers_info_by_topic('/tf_static')
                    if (row.node_name, row.node_namespace) == expected]
            if (self.get_node_names_and_namespaces().count(expected) != 1 or len(info) != 1
                    or info[0].qos_profile.durability != DurabilityPolicy.TRANSIENT_LOCAL
                    or info[0].qos_profile.reliability != ReliabilityPolicy.RELIABLE
                    or len(bytes(info[0].endpoint_gid)) != 16 or not any(info[0].endpoint_gid)):
                raise ValueError('static-frame repair requires the unique Gazebo state publisher')
            return bytes(info[0].endpoint_gid).hex()

        def replay_fixed_mount(self, deadline, trace, mark):
            from .finger_contact_geometry import configure
            from .robot_description import build_gazebo_robot_description

            if self.get_parameter('use_sim_time').value is not True:
                raise ValueError('static-frame repair is restricted to simulation')
            identity_before = self.authoritative_mount_publisher()
            expected = configure(build_gazebo_robot_description(self.get_parameter('mounting_xacro').value),
                                 self.finger_contact_profile)
            params = self.call(self.rsp_read, GetParameters.Request(names=['robot_description','use_sim_time']),
                               deadline, mark, 'rsp_model').values
            if (len(params) != 2 or params[0].type != ParameterType.PARAMETER_STRING or params[0].string_value != expected
                    or params[1].type != ParameterType.PARAMETER_BOOL or params[1].bool_value is not True):
                raise ValueError('static-frame repair requires the unchanged Gazebo description')
            with self.lock:
                before = self.last_mount[0]['stamp_ns'] if self.last_mount is not None else 0
            sent = time.monotonic()
            clock_ns = self.get_clock().now().nanoseconds
            if clock_ns <= 0 or sent >= deadline:
                raise ValueError('static-frame repair lost the original admission window')
            trace.update(discovered_static_publisher_gid=identity_before, mount_before_stamp_ns=before,
                         request_ros_ns=clock_ns, robot_state_publisher_urdf_sha256=sha(expected.encode()))
            # An equal-value update asks the existing authority to republish its fixed tree.
            result = self.call(self.rsp_refresh,
                SetParameters.Request(parameters=[Parameter(name='robot_description', value=params[0])]),
                deadline, mark, 'rsp_static_replay')
            trace['refresh_acknowledged'] = len(result.results) == 1 and result.results[0].successful is True
            if not trace['refresh_acknowledged']:
                raise ValueError('Gazebo state publisher refused its unchanged description')
            while rclpy.ok() and time.monotonic() < deadline:
                with self.lock:
                    latest = self.last_mount
                now = self.get_clock().now().nanoseconds
                if (latest is not None and latest[1] >= sent and latest[0]['stamp_ns'] > before
                        and latest[0]['stamp_ns'] >= clock_ns and 0 <= now-latest[0]['stamp_ns'] <= MAX_AGE_S*1e9):
                    if self.authoritative_mount_publisher() != identity_before:
                        raise ValueError('Gazebo state publisher changed during static-frame repair')
                    trace['mount_after'] = latest[0]
                    mark('static_mount_observed')
                    return
                time.sleep(.01)
            raise ValueError('no new compatible fixed transform within original 2 s admission window')

        def admit(self, request, response):
            started = time.monotonic()
            evidence = {}
            stages = []

            def mark(stage):
                if self.trace_timing:
                    stages.append([stage, time.monotonic()-started])

            if self.trace_timing:
                self.timing_trace.append(dict(event='admission_entered', started_monotonic_s=started))
            try:
                deadline = started+2.
                model_request = GetParameters.Request(names=['robot_description','robot_description_semantic'])
                model = self.call(self.model_client, model_request, deadline, mark, 'model')
                evidence['actual_model_parameter_hashes'] = [sha(value.string_value.encode()) for value in model.values]
                if len(model.values) != 2 or any(v.type != 4 or v.string_value != expected
                                                for v,expected in zip(model.values,self.descriptions)):
                    raise ValueError('actual MoveIt model parameters differ from admission configuration')
                scene_request = GetPlanningScene.Request()
                scene_request.components.components = 1023

                def observe(after_stamp_ns):
                    mark('first_measured_joints')
                    self.measured(deadline, after_stamp_ns=after_stamp_ns)
                    scene = self.call(self.scene_client, scene_request, deadline, mark, 'scene').scene
                    mark('scene_yaml')
                    evidence['raw_scene_yaml'] = message_to_yaml(scene)
                    mark('second_measured_joints')
                    message, measured = self.measured(deadline, after_stamp_ns=after_stamp_ns)
                    mark('scene_projection')
                    evidence['raw_joint_yaml'] = message_to_yaml(message)
                    publishers = self.get_publishers_info_by_topic('/joint_states')
                    if len(publishers) != 1:
                        raise ValueError('initial joint publisher is not unique')
                    return scene, message, measured, publishers[0]

                def on_placeholder():
                    mark('initial_scene_placeholder')
                    evidence.setdefault('first_startup_placeholder', dict(
                        raw_scene_yaml=evidence['raw_scene_yaml'], raw_joint_yaml=evidence['raw_joint_yaml']))

                message, measured, publisher, active_scene = read_initial_scene(
                    observe, self.geometry, self.robot_name, self.allowed_pairs, deadline, on_placeholder)
                record = dict(policy=POLICY, verified=True, motion_commanded=False,
                    joint_state=measured, raw_joint_yaml=evidence['raw_joint_yaml'],
                    expected_geometry=self.geometry, declared_srdf_pairs=self.allowed_pairs,
                    active_scene=active_scene, raw_scene_yaml=evidence['raw_scene_yaml'], requested_scene_components=1023,
                    robot_description_sha256=sha(self.descriptions[0].encode()),
                    robot_description_semantic_sha256=sha(self.descriptions[1].encode()),
                    world_sha256=sha(self.world.read_bytes()),
                    source_endpoint='/get_planning_scene', source_rpc_identity_verified=False,
                    joint_publisher=dict(node_name=publisher.node_name,
                                         endpoint_gid=bytes(publisher.endpoint_gid).hex()),
                    wall_elapsed_s=time.monotonic()-started)
                if self.check_fk:
                    from .admission_model import FK_POLICY, verify_fk

                    def hand_fk(sample, stage):
                        req = GetPositionFK.Request(fk_link_names=['panda_hand'])
                        req.header.frame_id = 'panda_link0'
                        req.header.stamp = sample.header.stamp
                        req.robot_state.is_diff = True
                        req.robot_state.joint_state = sample
                        return self.call(self.fk_client, req, deadline, mark, stage)

                    answer = hand_fk(message, 'fk')
                    evidence['fk_reply'] = fk_shape(answer)
                    if evidence['fk_reply'] == dict(code=MoveItErrorCodes.FRAME_TRANSFORM_FAILURE,
                                                   links=['panda_hand'], frames=['world']):
                        trace = dict(policy=STATIC_FK_REPLAY, original_fk=evidence['fk_reply'],
                                     original_joint_stamp_ns=measured['stamp_ns'],
                                     original_scene_sha256=active_scene['signature_sha256'])
                        evidence['fixed_mount_replay'] = trace
                        self.replay_fixed_mount(deadline, trace, mark)
                        scene, message, fresh, after = observe(trace['original_joint_stamp_ns'])
                        refreshed_scene = scene_record(scene,self.geometry,fresh,self.robot_name,self.allowed_pairs)
                        if (after.node_name != publisher.node_name or bytes(after.endpoint_gid) != bytes(publisher.endpoint_gid)
                                or refreshed_scene['signature'] != active_scene['signature']
                                or any(abs(a-b) > lim for a,b,lim in zip(fresh['positions'],measured['positions'],POSITION_LIMITS))):
                            raise ValueError('initial scene or robot state changed during static-frame repair')
                        answer = hand_fk(message, 'fk_after_static_replay')
                        evidence['fk_reply'] = fk_shape(answer)
                        measured = fresh
                        record.update(joint_state=fresh, active_scene=refreshed_scene,
                            raw_joint_yaml=evidence['raw_joint_yaml'], raw_scene_yaml=evidence['raw_scene_yaml'],
                            fixed_mount_replay=trace)
                    mark('fk_verification')
                    if evidence['fk_reply'] != dict(code=MoveItErrorCodes.SUCCESS, links=['panda_hand'], frames=['panda_link0']):
                        raise ValueError('MoveIt FK did not return the requested hand/frame')
                    p=answer.pose_stamped[0].pose
                    record['endpoint_fk']=dict(policy=FK_POLICY,joint_stamp_ns=measured['stamp_ns'],frame_id='panda_link0',
                        link='panda_hand',moveit_pose=[p.position.x,p.position.y,p.position.z,
                            p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
                    verify_fk(record,self.descriptions[0],self.kdl)
                    record['wall_elapsed_s']=time.monotonic()-started
                mark('readback_validation')
                validate_readback(record)
                if record['wall_elapsed_s'] > 2.:
                    raise ValueError('initial authority verification exceeded 2 s budget')
                response.success = True
                mark('encode_success')
                response.message = json.dumps(record, allow_nan=False)
            except Exception as error:
                response.success = False
                mark('encode_rejection')
                response.message = json.dumps(dict(policy=POLICY,verified=False,motion_commanded=False,
                                                   reason=str(error), rejected_evidence=evidence),allow_nan=False)
            if self.trace_timing:
                mark('callback_exit')
                self.timing_trace.append(dict(event='admission_timing', started_monotonic_s=started,
                    verified=response.success, stages=stages))
            return response

    rclpy.init(args=args)
    node = Admission()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        # Avoid synchronous ROS logging inside the measured callback.
        for entry in node.timing_trace:
            print('ADMISSION_TIMING_TRACE '+json.dumps(entry, allow_nan=False), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
