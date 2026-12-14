"""Shared bounded-hand obstacle qualification, separate from all historical plans."""
from copy import deepcopy
from functools import partial
import json
from pathlib import Path
import re
from types import SimpleNamespace

from .bounded_hand_effort import LINEAR_RELEASE,QUINTIC_RELEASE,RELEASE_WAVEFORMS
from .hand_effort_runtime import POLICY as HAND_POLICY
from .settled_obstacle_qualification import HeldRegistry
from .sdk_render_workers import EIGHT,PROFILES as WORKER_PROFILES,STOCK,verify as verify_workers
from . import prospective_scene_regression as prospective
from .finger_contact_geometry import FLAT, PAD_FORMAL_POLICY, PAD_QUALIFICATION_POLICY, qualified_pad_scene, pad_source_binding

POLICY = 'bounded_hand_obstacle_qualification_v1'
RUNTIME_KEY = 'bounded_obstacle_runtime'
PAD_MODEL_KEY = 'qualified_flat_pad_urdf_sha256'
PAD_SPAWN_KEY = 'qualified_gazebo_flat_pad_urdf_sha256'
PAD_STOP_CLOCK_KEY = 'qualified_arm_stop_clock_policy'
CLOCK_POLICY = 'private_cm_4_44_supplied_sim_time_v1'
PYTHON_FLAGS = ('--enable-held-dispatch', '--compact-held-read', '--batched-held-tail',
                '--held-gc-boundary', '--verify-hand-library-maps')
PYTHON_CONFIG = dict(enable_held_dispatch=True, compact_held_read=True, batched_held_tail=True,
                     held_gc_boundary=True, slow_checked_carry=False)


class Registry(HeldRegistry):
    POLICY = POLICY
    RELEASE_WAVEFORM=LINEAR_RELEASE
    WORKER_PROFILE=STOCK
    SPEC = dict(HeldRegistry.SPEC, bounded_hand=HAND_POLICY, controller_clock=CLOCK_POLICY,
                bridge='gazebo_rgbd_process_partition_v1', python_held_transport=PYTHON_CONFIG,
                admission_requires_runtime_map_for_each_hand_library=True,
                command_or_limit_relaxation=False)

    @classmethod
    def task_command(cls, cmd, backend, *, runtime):
        part = runtime[RUNTIME_KEY]
        cmd = HeldRegistry.task_command(cmd, backend)
        index = cmd.index('--gripper-execution-policy') + 1
        if cmd[index] != 'shared_hand_execution_v1' or cmd.count('--gripper-execution-policy') != 1:
            raise ValueError('bounded candidate must replace exactly one stock hand policy')
        cmd[index] = HAND_POLICY
        cmd += ['--controller-clock-profile', part['profile_path'], '--separate-rgbd-bridge']
        if backend == 'python':
            cmd.extend(PYTHON_FLAGS)
        if cls.RELEASE_WAVEFORM!=LINEAR_RELEASE:
            cmd+=['--hand-release-waveform',cls.RELEASE_WAVEFORM]
        if cls.WORKER_PROFILE!=STOCK:
            cmd+=['--sdk-render-worker-profile',cls.WORKER_PROFILE]
        return cmd


registry = Registry()


class QuinticRegistry(Registry):
    POLICY='bounded_hand_quintic_release_obstacle_v1'
    RELEASE_WAVEFORM=QUINTIC_RELEASE
    SPEC=dict(Registry.SPEC,release_waveform=QUINTIC_RELEASE,
              release_derivative_scope='zero endpoint velocity and acceleration only on final release')


quintic_registry=QuinticRegistry()


class EightWorkerRegistry(QuinticRegistry):
    POLICY='bounded_hand_quintic_eight_worker_obstacle_v1'
    WORKER_PROFILE=EIGHT
    SPEC=dict(QuinticRegistry.SPEC,sdk_render_worker_profile=EIGHT,
              raster_evidence='owned SDK environment and eight observed thread identities; stock readers refuse')


eight_worker_registry=EightWorkerRegistry()


class EightWorkerNominalRegistry(EightWorkerRegistry):
    POLICY='bounded_hand_quintic_eight_worker_nominal_v1'
    parent=SimpleNamespace(**vars(prospective.registered),PLACEMENT_XY=EightWorkerRegistry.parent.PLACEMENT_XY)
    SPEC=dict(EightWorkerRegistry.SPEC,nominal_families=['fixed','random'],source_slots=None,physical_slots=None)

    def plan(self,commit,family,mode,run_id):
        if family not in ('fixed','random'):raise ValueError('nominal worker protocol is for fixed or random only')
        base=self.parent.plan(commit,family,mode,run_id)
        body=base['body']
        sources,tasks=len(body['sources']),len(body['tasks'])
        expected=(1 if family=='fixed' else 3) if mode=='qualification' else (10 if family=='fixed' else 30)
        if (sources,tasks)!=(expected,2*expected):raise ValueError('nominal matrix denominator changed')
        spec=dict(self.spec,source_slots=sources,physical_slots=tasks,input_qualification_only=mode=='qualification',
                  placement_goal_xy=list(self.parent.PLACEMENT_XY))
        return self.envelope(dict(body,parent_plan=base,policy=self.policy,stock_workcell=spec,
                                  placement_goal_xy=list(self.parent.PLACEMENT_XY)),'plan_id')


eight_worker_nominal_registry=EightWorkerNominalRegistry()


class PadQualificationRegistry(EightWorkerNominalRegistry):
    POLICY=PAD_QUALIFICATION_POLICY
    FINGER_CONTACT_PROFILE=FLAT
    parent=SimpleNamespace(**dict(vars(EightWorkerNominalRegistry.parent),
        make_corpus=partial(prospective.registered.make_corpus,allow_bounded_render=True)))
    SPEC=dict(EightWorkerNominalRegistry.SPEC,finger_contact_profile=FLAT,
              contact_evidence='exact bilateral pad pairs at each checked hold; original physical and clearance rules',
              seal_requires_installed_urdf_digest=True)

    def plan(self,commit,family,mode,run_id):
        if mode!='qualification' or family not in ('obstacle','fixed','random'):
            raise ValueError('pad registry admits qualification only before the same-model stop protocol is ready')
        base=self.parent.plan(commit,family,mode,run_id)
        body=base['body']
        expected=1 if family=='fixed' else 3
        if (len(body['sources']),len(body['tasks']))!=(expected,2*expected):
            raise ValueError('pad qualification denominator differs')
        spec=dict(self.spec,source_slots=expected,physical_slots=2*expected,placement_goal_xy=list(self.parent.PLACEMENT_XY))
        return self.envelope(dict(body,parent_plan=base,policy=self.policy,stock_workcell=spec,
                                  placement_goal_xy=list(self.parent.PLACEMENT_XY)),'plan_id')

    @classmethod
    def task_command(cls,cmd,backend,*,runtime):
        from .rgbd_bridge_partition import exit_args
        from .qualified_python_success import task_args
        model=runtime.get(PAD_MODEL_KEY)
        if not isinstance(model,str) or not re.fullmatch('[0-9a-f]{64}',model):
            raise ValueError('pad qualification needs a frozen installed model')
        args=['--peer-flat-pad-urdf-sha256',model] if backend=='native' else ['--finger-contact-profile',FLAT]
        return super().task_command(cmd,backend,runtime=runtime)+args+['--fixed-pad-diagnostic']+exit_args(runtime)+task_args(runtime,backend)

    @staticmethod
    def capture_errors(backend,cfg,task,*,directory):
        from .stock_obstacle_qualification import capture_errors
        return capture_errors(backend,cfg,task,directory=directory,connected=True,pitched=True,settled=True,
            scene_sync=True,envelope_timing=True,origin=True,postplan=True,contact_profile=FLAT)


pad_qualification_registry=PadQualificationRegistry()


class PadFormalRegistry(PadQualificationRegistry):
    POLICY=PAD_FORMAL_POLICY
    SPEC=dict(PadQualificationRegistry.SPEC,input_qualification_only=False,requires_all_four_same_source_qualifications=True)

    def plan(self,commit,family,mode,run_id):
        denominators={'fixed':10,'random':30,'obstacle':30}
        if mode!='cohort' or family not in denominators:
            raise ValueError('formal pad registry accepts only fixed, random or obstacle cohorts')
        base=self.parent.plan(commit,family,mode,run_id)
        body=base['body'];expected=denominators[family]
        if (len(body['sources']),len(body['tasks']))!=(expected,2*expected):
            raise ValueError('formal pad denominator differs')
        spec=dict(self.spec,source_slots=expected,physical_slots=2*expected,placement_goal_xy=list(self.parent.PLACEMENT_XY))
        return self.envelope(dict(body,parent_plan=base,policy=self.policy,stock_workcell=spec,
                                  placement_goal_xy=list(self.parent.PLACEMENT_XY)),'plan_id')


pad_formal_registry=PadFormalRegistry()


def runtime_record(profile_path, clock, inputs, bridge):
    path = Path(profile_path)
    if (not path.is_absolute() or str(path) not in clock['files'] or clock['policy'] != CLOCK_POLICY
            or clock['qualification'] is not False or clock['files'].get(clock['library']) != clock['sha256']):
        raise ValueError('bound controller clock profile is required')
    if (inputs['model_limits_verified'] is not True or set(inputs['library_paths']) != {'controller', 'pid'}
            or not set(inputs['library_paths'].values()) <= inputs['files_sha256'].keys()
            or inputs['package_versions'] != {'joint_trajectory_controller': '4.39.0', 'control_toolbox': '4.10.0'}):
        raise ValueError('controller/PID versions, files or model limits differ')
    if bridge['policy'] != Registry.SPEC['bridge']:
        raise ValueError('bounded input requires the disjoint bridge contract')
    return deepcopy(dict(profile_path=str(path), clock=clock, hand=inputs, bridge=bridge))


def replay_runtime(backend, config, task, result, log_lines, expected, *, release_waveform='linear',
                   worker_profile='stock',stop_probe=False,lift_profile='off',fixed_pad_diagnostic=False,
                   pad_qualification=False):
    from .rgbd_bridge_partition import verify_log
    from .finger_contact_geometry import FIXED_PAD_SCENE, task_contact_profile
    try:
        probe=task.get('native_arm_cancel_probe' if backend=='native' else 'arm_motion_cancel_probe') is True
        if fixed_pad_diagnostic:
            scene=config['regression_scene']['scene_id']
            binding=pad_source_binding(task['controlled_target_snapshot'])
            if (scene!=task.get('fixed_pad_scene') or (pad_qualification and not qualified_pad_scene(scene,binding))
                    or (not pad_qualification and (scene!=FIXED_PAD_SCENE or binding is not None))):
                raise ValueError('pad qualification and fixed development scopes cannot be mixed')
        elif pad_qualification:
            raise ValueError('missing declared pad evidence')
        if probe!=stop_probe or (stop_probe and not (worker_profile==EIGHT and release_waveform==QUINTIC_RELEASE
                and config.get('probe_arm_cancellation') is True and task.get('final_state')=='FAILED')):
            raise ValueError('bounded arm-stop and full-task replay scopes cannot be mixed')
        if (expected != runtime_record(expected['profile_path'], expected['clock'], expected['hand'], expected['bridge'])
                or config.get('controller_clock_diagnostic') != expected['clock']
                or config.get('rgbd_bridge_partition') != expected['bridge']
                or config.get('bounded_hand_installed_inputs') != expected['hand']):
            raise ValueError('capture did not use the frozen split bridge/clock/hand runtime')
        if (release_waveform not in RELEASE_WAVEFORMS
                or config.get('fixed_pad_diagnostic',False) is not fixed_pad_diagnostic
                or task.get('fixed_pad_diagnostic',False) is not fixed_pad_diagnostic
                or (fixed_pad_diagnostic and (worker_profile!=EIGHT or stop_probe or lift_profile!='off'
                    or config.get('finger_contact_profile')!='flat_pad_v1'
                    or task_contact_profile(task)!='flat_pad_v1'))
                or config.get('sdk_render_worker_profile','stock')!=worker_profile
                or config.get('fixed_lift_time_profile','off')!=lift_profile
                or task.get('fixed_lift_time_profile','off')!=lift_profile
                or (lift_profile=='off' and any('fixed_lift_time_law' in event for event in task.get('arm_timing_events',[])))
                or (lift_profile!='off' and (lift_profile not in ('reference','stretch_6_5')
                    or backend!='python' or worker_profile!=EIGHT or stop_probe))
                or worker_profile not in WORKER_PROFILES
                or config['gripper_execution_policy'] != HAND_POLICY or task['gripper_execution_policy'] != HAND_POLICY
                or config.get('hand_release_waveform','linear')!=release_waveform
                or (task.get('hand_effort_runtime') or task.get('native_bounded_hand_runtime') or {}).get(
                    'release_waveform','linear')!=release_waveform
                or 'diagnose_late_held_state' in config or 'observe_calibration_contact' in config):
            raise ValueError('bounded qualification execution flags differ')
        sdk = result['selected_sensor_runtime']['observed_sdk']
        if worker_profile==EIGHT:
            verify_workers(sdk.get('raster_workers'),sdk['identity']['pid'])
        elif sdk.get('raster_workers') is not None:
            raise ValueError('unexpected SDK raster worker evidence in stock profile')
        observed = sdk['diagnostic_maps']
        if set(observed) != {'controller_clock', 'bounded_hand'}:
            raise ValueError('process map evidence is missing or ambiguous')
        mapped = observed['controller_clock']
        if (mapped['mapped_paths'] != [expected['clock']['library']] or mapped['sha256'] != expected['clock']['sha256']
                or not _inode(mapped)):
            raise ValueError('observed controller clock map differs')
        libraries = observed['bounded_hand']
        hand = expected['hand']
        if set(libraries) != set(hand['library_paths']) or any(
                not _inode(libraries[role]) or libraries[role]['path'] != path
                or libraries[role]['sha256'] != hand['files_sha256'][path]
                for role, path in hand['library_paths'].items()):
            raise ValueError('observed hand or PID map differs from installed inputs')
        if result['observed_rgbd_bridge_partition'] != verify_log(log_lines, expected['bridge']):
            raise ValueError('actual separated bridge routes differ')
        if backend == 'python':
            if config.get('home_scene_ack_policy','none') != task.get('home_scene_ack_policy','none'):
                raise ValueError('Home scene readiness configuration differs from capture')
            if (task['hand_effort_runtime']['input_identity'] != hand or not stop_probe and any(
                    record.get(name) is not value for record in (config, task)
                    for name, value in PYTHON_CONFIG.items())):
                raise ValueError('bounded Python dispatch profile or hand input identity differs')
        elif backend != 'native':
            raise ValueError('unknown bounded backend')
        return []
    except (AttributeError, KeyError, OSError, TypeError, ValueError) as error:
        return ['bounded qualification runtime: ' + str(error)]


def _inode(row):
    return type(row.get('device')) is int and row['device'] >= 0 and type(row.get('inode')) is int and row['inode'] > 0


def replay_terminal(backend, task, log_lines):
    marker = '[mtc_plan_smoke]: {' if backend == 'native' else '[gazebo_pick_pipeline]: {'
    values = []
    try:
        for line in log_lines:
            if marker in line:
                value = json.loads('{' + line.split(marker, 1)[1])
                if value.get('final_state') in ('SUCCESS', 'FAILED'):
                    values.append(value)
        if not values or values[-1] != task or any(value != task for value in values):
            raise ValueError('saved terminal differs from the owned task log')
        return []
    except (AttributeError, TypeError, ValueError) as error:
        return ['bounded qualification terminal: ' + str(error)]


def replay_hand(backend, task):
    if backend == 'native':
        from .native_hand_effort_readback import readback_errors
        return readback_errors(task)
    from .hand_effort_readback import python_readback_errors
    from .held_dispatch import readback_errors as dispatch_errors
    return python_readback_errors(task) + dispatch_errors(task)
