"""Declared world setup only; planner targets still come from RGB-D snapshots."""
from copy import deepcopy
from hashlib import sha256
import json
import re
import xml.etree.ElementTree as ET

from . import regression_cohorts, sensor_regression, sensor_runtime
from .controlled_target_snapshot import validate_snapshot

POLICY = 'declared_regression_scene_v1'
CAPTURE_POLICY = 'declared_scene_development_capture_v1'
PACING_KEY = 'simulation_pacing_profile'
PACED_055 = 'gazebo_rtf_055_v1'
TARGET_POSE_PROFILE_KEY = 'target_pose_acquisition_profile'
TARGET_POSE_100_HZ = 'gazebo_target_pose_100hz_v1'
TARGET_POSE_PLAN_POLICY = 'declared_target_pose_acquisition_plan_v1'
TARGET_POSE_FREQUENCY = (
    "./world/model[@name='target_cube']/plugin[@filename='gz-sim-pose-publisher-system']/update_frequency")


def pacing_profile(runtime):
    if PACING_KEY not in runtime:
        return None
    if runtime[PACING_KEY] != PACED_055:
        raise ValueError('unregistered simulation pacing profile')
    return PACED_055


def pacing_args(runtime):
    profile = pacing_profile(runtime)
    return ['--simulation-pacing-profile', profile] if profile else []


def target_pose_profile(runtime):
    if TARGET_POSE_PROFILE_KEY not in runtime:
        return None
    if runtime[TARGET_POSE_PROFILE_KEY] != TARGET_POSE_100_HZ:
        raise ValueError('unregistered target pose acquisition profile')
    return TARGET_POSE_100_HZ


def world_options(runtime):
    pacing = pacing_profile(runtime)
    target_pose = target_pose_profile(runtime)
    if target_pose is not None and pacing != PACED_055:
        raise ValueError('target pose acquisition requires the registered paced runtime')
    return dict(pacing=pacing, target_pose=target_pose)


def world_args(runtime):
    options = world_options(runtime)
    args = ['--simulation-pacing-profile', options['pacing']] if options['pacing'] else []
    if options['target_pose']:
        args += ['--target-pose-acquisition-profile', options['target_pose']]
    return args


def bound_target_pose_profile(record):
    if 'target_pose_acquisition' not in record:
        return None
    value = record['target_pose_acquisition']
    if (not isinstance(value,dict) or set(value)!={'policy','from_hz','to_hz','prior_scene_world_sha256'}
            or value['policy']!=TARGET_POSE_100_HZ
            or type(value['from_hz']) is not int or value['from_hz']!=30
            or type(value['to_hz']) is not int or value['to_hz']!=100
            or not isinstance(value['prior_scene_world_sha256'],str)
            or not re.fullmatch('[0-9a-f]{64}',value['prior_scene_world_sha256'])
            or value['prior_scene_world_sha256']==record.get('scene_world_sha256')):
        raise ValueError('declared target pose acquisition record differs')
    return TARGET_POSE_100_HZ


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def scenes(family):
    if family not in ('fixed','random','obstacle'):
        raise ValueError('declared world family must be fixed, random or obstacle')
    result = {}
    for case in regression_cohorts.matrix(family):
        scene_id = case['case_id'].rsplit('.', 1)[0]
        value = {key: deepcopy(case[key]) for key in ('repetition', 'scenario', 'target_xy', 'obstacle')}
        value.update(scene_id=scene_id, family=family)
        if scene_id in result and canonical(result[scene_id]) != canonical(value):
            raise ValueError('paired declared scene definitions differ')
        result[scene_id] = value
    return list(result.values())


def definition(scene_id):
    for family in ('fixed','random','obstacle'):
        for value in scenes(family):
            if scene_id == value['scene_id']:
                return value
    raise ValueError('undeclared regression scene')


def bind_target_pose_acquisition(plan, scene_id=None):
    """Keep the original plan intact while identifying the opted-in source capture."""
    if (not isinstance(plan,dict) or not isinstance(plan.get('body'),dict)
            or not isinstance(plan.get('plan_id'),str) or plan['body'].get('policy')==TARGET_POSE_PLAN_POLICY):
        raise ValueError('target pose acquisition requires an original registered plan')
    sources = plan['body'].get('sources',[])
    if not sources or (scene_id is not None and not any(source['scene_id']==scene_id for source in sources)):
        raise ValueError('target pose acquisition scene is not in the original plan')
    body = dict(policy=TARGET_POSE_PLAN_POLICY, scene_id=scene_id, parent_plan=deepcopy(plan), pacing=PACED_055,
                **{TARGET_POSE_PROFILE_KEY:TARGET_POSE_100_HZ})
    return dict(body=body, plan_id=sha256(canonical(body).encode()).hexdigest())


def source_acquisition_plan(plan, runtime):
    if world_options(runtime)['target_pose'] is None:
        return plan
    from .finger_contact_geometry import PAD_FORMAL_POLICY, PAD_FORMAL_STOP_POLICY, PAD_QUALIFICATION_POLICY, PAD_STOP_POLICY
    if plan['body']['policy'] not in (PAD_QUALIFICATION_POLICY,PAD_FORMAL_POLICY,PAD_STOP_POLICY,PAD_FORMAL_STOP_POLICY):
        raise ValueError('target pose acquisition requires a registered flat-pad acquisition plan')
    return bind_target_pose_acquisition(plan)


def resolve_target_pose_acquisition(plan, scene_id, *, pacing=None, target_pose=None):
    body = plan.get('body') if isinstance(plan,dict) else None
    wrapped = isinstance(body,dict) and body.get('policy')==TARGET_POSE_PLAN_POLICY
    if not wrapped and target_pose is None:
        return plan, None
    if (not wrapped or target_pose != TARGET_POSE_100_HZ or target_pose_profile(body) != target_pose
            or pacing != PACED_055):
        raise ValueError('target pose acquisition profile differs from the bound acquisition plan')
    parent = body.get('parent_plan')
    bound_scene = body['scene_id']
    if ((bound_scene is not None and bound_scene!=scene_id)
            or canonical(plan)!=canonical(bind_target_pose_acquisition(parent,bound_scene))):
        raise ValueError('bound target pose acquisition plan changed')
    if not any(source['scene_id']==scene_id for source in parent['body']['sources']):
        raise ValueError('target pose acquisition scene is not in the original plan')
    return parent, plan['plan_id']


def prepare_world(base, scene_id=None, *, pacing=None, target_pose=None):
    if pacing is not None and (pacing != PACED_055 or scene_id is None):
        raise ValueError('pacing requires the frozen 0.55 profile and a declared scene')
    if target_pose is not None and (target_pose != TARGET_POSE_100_HZ or pacing != PACED_055):
        raise ValueError('target pose acquisition requires the registered profile and paced declared scene')
    if scene_id is None:
        return base, None
    scene = definition(scene_id)
    if sha256(base).hexdigest() != regression_cohorts.SPEC['fixed_world_sha256']:
        raise ValueError('declared scene requires the unchanged pinned base world')
    root = ET.fromstring(base, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    if pacing is not None:
        factors = root.findall('./world/physics/real_time_factor')
        if len(factors) != 1 or factors[0].text != '1.0':
            raise ValueError('pacing requires exactly one original 1.0 real-time factor')
        factors[0].text = '0.55'
    targets = root.findall('./world/model[@name="target_cube"]/pose')
    if len(targets) != 1 or len(targets[0].text.split()) != 6:
        raise ValueError('declared target pose missing or ambiguous')
    pose = targets[0].text.split()
    targets[0].text = ' '.join([*(f'{value:.6f}' for value in scene['target_xy']), *pose[2:]])
    if scene['obstacle'] is not None:
        obstacles = root.findall('./world/model[@name="obstacle_block"]')
        if len(obstacles) != 1:
            raise ValueError('declared obstacle missing or ambiguous')
        obstacle = obstacles[0]
        x, y, z = scene['obstacle']['obstacle_pose_xyz']
        obstacle.find('pose').text = ' '.join([*(f'{value:.6f}' for value in (x, y, z + .72)), '0', '0', '0'])
        for size in obstacle.findall('.//box/size'):
            size.text = ' '.join(f'{value:.6f}' for value in scene['obstacle']['obstacle_size_xyz'])
    world = ET.tostring(root, encoding='utf-8', xml_declaration=True)
    record = dict(scene, policy=POLICY,
                  parent_protocol_id=sensor_regression.protocol_manifest()['manifest_id'],
                  base_world_sha256=sha256(base).hexdigest(), scene_world_sha256=sha256(world).hexdigest(),
                  setup_truth_used_for_planner_target=False, formal_cohort_qualified=False)
    if target_pose is not None:
        fields = root.findall(TARGET_POSE_FREQUENCY)
        if len(fields) != 1 or fields[0].text != '30':
            raise ValueError('target pose profile requires exactly one original 30 Hz pose publisher')
        fields[0].text = '100'
        world = ET.tostring(root, encoding='utf-8', xml_declaration=True)
        record['target_pose_acquisition'] = dict(policy=target_pose, from_hz=30, to_hz=100,
                                                 prior_scene_world_sha256=record['scene_world_sha256'])
        record['scene_world_sha256'] = sha256(world).hexdigest()
    return world, record


def require_capture_options(scene_id, implementation, binding, *, controlled=False,
                            snapshot_file='', geometry='legacy', admission='none'):
    if scene_id is None:
        return
    definition(scene_id)
    if implementation != 'serialized' or binding != 'absolute_sdf':
        raise ValueError('declared scene requires explicit serialized absolute sensor binding')
    if controlled and (not snapshot_file or geometry != 'shared_nominal_geometry_v1'
                       or admission != 'shared_start_scene_admission_v1'):
        raise ValueError('declared task scene requires controlled RGB-D input and shared geometry/admission')


def require_sensor_runtime(frozen_sensor, *, allow_bounded_render=False):
    """Check the legacy pin or the explicitly scoped, installed render variant."""
    selection = frozen_sensor['selected_sensor']
    render_key = sensor_runtime.BOUNDED_RENDER_KEY
    legacy = selection['sha256'] == sensor_regression.SPEC['sensor_sha256']
    bounded = allow_bounded_render is True and frozen_sensor.get(render_key) == sensor_runtime.BOUNDED_RENDER_POLICY
    if (selection['implementation'] != 'serialized' or selection['policy'] != 'sdk_sensor_selection_v2'
            or frozen_sensor['policy'] != 'pinned_sdk_sensor_runtime_v1'
            or frozen_sensor['sdk_sha256'] != sensor_regression.SPEC['sdk_sha256']
            or not ((legacy and render_key not in frozen_sensor) or (bounded and not legacy))):
        raise ValueError('declared scene sensor runtime differs from pinned input protocol')
    if bounded:
        if errors := sensor_runtime.runtime_file_errors(frozen_sensor):
            raise ValueError('declared scene bounded sensor verification: ' + '; '.join(errors))
    return frozen_sensor.get(render_key)


def capture_context(scene_id, snapshot, base, frozen_sensor, *, pacing=None, target_pose=None):
    """A single development capture binding, never a formal cohort result."""
    validate_snapshot(snapshot)
    world, record = prepare_world(base, scene_id, pacing=pacing, target_pose=target_pose)
    if record is None:
        raise ValueError('explicit changed scene required')
    require_sensor_runtime(frozen_sensor, allow_bounded_render=True)
    derived, _, _ = sensor_runtime.prepare_sensor_world(world, frozen_sensor['selected_sensor'], 'absolute_sdf')
    if snapshot['body']['world_sha256'] != sha256(derived).hexdigest():
        raise ValueError('declared scene and RGB-D source world differ')
    body = dict(policy=CAPTURE_POLICY, scene=record, snapshot_id=snapshot['snapshot_id'],
                derived_world_sha256=sha256(derived).hexdigest(), sensor_runtime=deepcopy(frozen_sensor),
                source_capture_commit=snapshot['body']['source_commit'],
                scope='single development capture; unchanged limits, no random/obstacle gate awarded')
    return dict(context_id=sha256(canonical(body).encode()).hexdigest(), body=body)


def require_task_input(scene_id, snapshot, derived_world, source_commit):
    if scene_id is None:
        return
    definition(scene_id)
    validate_snapshot(snapshot)
    if (snapshot['body']['world_sha256'] != sha256(derived_world).hexdigest()
            or snapshot['body']['source_commit'] != source_commit):
        raise ValueError('declared task requires newly acquired same-source exact-world RGB-D input')


def command(backend, scene_id, output, snapshot_file, executable):
    from .fixed_regression import COMMON, NATIVE, PYTHON
    definition(scene_id)
    if backend not in ('native', 'python'):
        raise ValueError('unknown declared-scene backend')
    script = 'run_mtc_gazebo_smoke.py' if backend == 'native' else 'run_shared_hand_python_smoke.py'
    return [str(executable), 'scripts/' + script, '--output-dir', str(output),
            '--controlled-target-snapshot-file', str(snapshot_file)] + COMMON + (NATIVE if backend == 'native' else PYTHON) + [
            '--sensor-implementation', 'serialized', '--sensor-binding', 'absolute_sdf', '--regression-scene', scene_id]


def validate_capture_context(context, snapshot, base, frozen_sensor, *, pacing=None, target_pose=None):
    expected = capture_context(context['body']['scene']['scene_id'], snapshot, base, frozen_sensor,
                               pacing=pacing, target_pose=target_pose)
    if canonical(context) != canonical(expected):
        raise ValueError('declared scene capture context changed')
    world, _ = prepare_world(base, expected['body']['scene']['scene_id'], pacing=pacing, target_pose=target_pose)
    spec = deepcopy(sensor_regression.SPEC)
    spec.update(base_world_sha256=sha256(world).hexdigest(),
                fixed_world_sha256=expected['body']['derived_world_sha256'],
                fixed_snapshot_id=snapshot['snapshot_id'],
                source_capture_commit=snapshot['body']['source_commit'])
    render_key = sensor_runtime.BOUNDED_RENDER_KEY
    if render_key in frozen_sensor:
        spec['sensor_sha256'] = frozen_sensor['selected_sensor']['sha256']
        spec[render_key] = frozen_sensor[render_key]
    return spec, world
