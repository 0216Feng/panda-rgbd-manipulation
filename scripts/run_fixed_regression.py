#!/usr/bin/env python3
"""Plan by default; execute the complete frozen fixed cohort only after qualification."""
import argparse
from hashlib import sha256
import io
import json
import math
import os
import re
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/panda_manipulation'))
from panda_manipulation import fixed_regression as fixed, execution_profiles as profiles
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.command_clearance import readback_errors as clearance_errors
from panda_manipulation.home_feedback import verify_home_feedback
from panda_manipulation.physical_pose_trace import trace_file_errors
from panda_manipulation.payload_rotation import rotation_file_errors
from panda_manipulation.shared_numeric_limits import readback_errors as numeric_errors
from panda_manipulation.computation_budget import result_readback_errors as budget_errors
from panda_manipulation.owned_execution_identity import execution_files, validate_identity
from panda_manipulation.arm_action_deadlines import readback_errors as deadline_errors
from panda_manipulation.shared_hand_execution import readback_errors as hand_errors

GIT = ['git', '-c', f'safe.directory={ROOT}', '-c', 'core.autocrlf=false', '-c', 'core.safecrlf=false']
DEFAULT_SNAPSHOT = ROOT / 'artifacts/baselines/full_probe_recovery_20261014/input_source/snapshot.json'
WORLD = ROOT / 'src/panda_manipulation/worlds/panda_table.sdf'


def read(path):
    def reject_constant(value):
        raise ValueError('nonfinite JSON: ' + value)
    return json.loads(path.read_text(), parse_constant=reject_constant)


def write(path, value):
    write_text(path, json.dumps(value, indent=2, allow_nan=False) + '\n')


def write_text(path, text):
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(text)
    os.replace(temporary, path)


def git(*arguments):
    return subprocess.check_output(GIT + list(arguments), cwd=ROOT, text=True).strip()


def verify_source(manifest, config, commit, *, required_files=None):
    if config.get('source_commit') != commit:
        raise ValueError('capture source commit differs')
    digest = sha256()
    files = manifest['files']
    if required_files is None:
        from run_gazebo_physics_benchmark import benchmark_source_manifest
        required_files = benchmark_source_manifest()['files']
    if not set(required_files).issubset(files):
        raise ValueError('capture source coverage is incomplete')
    for name, value in sorted(files.items()):
        if Path(name).is_absolute() or '..' in Path(name).parts:
            raise ValueError('source path is not repository-relative')
        digest.update(name.encode() + b'\0' + value.encode() + b'\n')
    if digest.hexdigest() != manifest['sha256'] or config['source_sha256'] != manifest['sha256']:
        raise ValueError('capture source manifest digest differs')
    stream = io.BytesIO(subprocess.check_output(GIT + ['cat-file', '--batch'], cwd=ROOT,
        input=''.join(commit + ':' + name + '\n' for name in sorted(files)).encode()))
    for name in sorted(files):
        header = stream.readline().decode().split()
        if len(header) != 3 or header[1] != 'blob':
            raise ValueError('capture source blob missing: ' + name)
        data = stream.read(int(header[2]))
        if stream.read(1) != b'\n' or sha256(data).hexdigest() != files[name]:
            raise ValueError('capture source bytes differ: ' + name)


def runtime_identity():
    from run_conditioning_single_copy import read_build_profile
    from run_mtc_gazebo_smoke import bind_native_build_binary, execution_runtime_versions
    from panda_manipulation.bridge_runtime_identity import bridge_files
    return dict(source_commit=git('rev-parse', 'HEAD'), dirty=git('status', '--porcelain'),
        native=bind_native_build_binary(read_build_profile(target_names=('mtc_manipulation_smoke', 'recovery_admission_audit'))),
        prediction=read_build_profile(target_names=('payload_prediction_server',)),
        execution_files=execution_files(ROOT),
        package_versions=execution_runtime_versions(),ros_gz_bridge=bridge_files())


def grade_capture(base, backend, commit, snapshot, *, source_check=verify_source, return_code=None, expected_runtime=None,
                  protocol_context=None, scene_context=None, execution_profile=profiles.LEGACY, placement_goal_xy=None, allow_native_refresh=False, calibration_stress_profile=None,
                  allow_calibration_contact=False, allow_open_reverse=False, allow_private_loaded=False,allow_post_lift_refresh=False,
                  allow_upright_grasp=False,allow_endpoint_survey=False,expected_native_peer_urdf=None,stock_qualification=None):
    """Preserve producer verdict, independently replay decisive fixed-cohort gates."""
    integrity = []; errors = []; task = {}; physical = {}; result = {}; elapsed = None; log_text = ''
    bounded = None
    try:
        profiles.require(execution_profile)
        expected_world=fixed.SPEC['fixed_world_sha256']
        sensor_base=None
        sensor_spec=None
        if scene_context is not None:
            if protocol_context is not None or expected_runtime is None:
                raise ValueError('declared scene requires its own context and frozen runtime')
            from panda_manipulation import regression_scene
            sensor_spec,sensor_base=regression_scene.validate_capture_context(scene_context,snapshot,WORLD.read_bytes(),
                expected_runtime['selected_sensor_runtime'],**regression_scene.world_options(expected_runtime))
            expected_world=sensor_spec['fixed_world_sha256']
        if protocol_context is not None:
            from panda_manipulation import sensor_regression
            sensor_spec=sensor_regression.validate_context(protocol_context,snapshot)
            sensor_base=WORLD.read_bytes()
            expected_world=sensor_spec['fixed_world_sha256']
        if backend not in ('native', 'python'):raise ValueError('unknown fixed-cohort backend')
        result = read(base / 'result.json'); config = read(base / 'experiment_config.json')
        if 'terminal_quiescence_diagnostic' in config:
            raise ValueError('terminal quiescence diagnostic cannot fill qualification or formal slots')
        from panda_manipulation.reverse_approach_schedule import FIELD as REVERSE_SCHEDULE_FIELD
        if REVERSE_SCHEDULE_FIELD in config or REVERSE_SCHEDULE_FIELD in (result.get('pipeline_result') or {}):
            raise ValueError('reverse approach scheduling diagnostic cannot fill qualification or formal slots')
        manifest = read(base / 'source_manifest.json'); cleanup = read(base / 'cleanup.json')
        endpoint_scope='read-only original-face endpoint survey; no manipulation or qualification'
        if config.get('endpoint_survey_policy','none')!='none':
            from panda_manipulation.endpoint_survey import POLICY as ENDPOINT_POLICY,WRIST_POLICY,CONSISTENT_POLICY,CONTACT_POLICY,contract as endpoint_contract
            if not (allow_endpoint_survey and allow_private_loaded and allow_open_reverse
                    and not allow_upright_grasp and not allow_post_lift_refresh and not allow_native_refresh
                    and backend=='python' and execution_profile==profiles.FULL_RESET and placement_goal_xy is not None
                    and config['endpoint_survey_policy'] in (ENDPOINT_POLICY,WRIST_POLICY,CONSISTENT_POLICY,CONTACT_POLICY)
                    and config.get('endpoint_survey_spec')==endpoint_contract(config['endpoint_survey_policy'])
                    and config.get('scope')==endpoint_scope):
                raise ValueError('read-only endpoint survey cannot qualify an existing cohort')
        elif allow_endpoint_survey:raise ValueError('requested read-only endpoint survey missing')
        if config.get('upright_grasp_policy','none')!='none':
            from panda_manipulation.upright_grasp import POLICY as UPRIGHT_POLICY,SEED_FIRST_POLICY,YAW90_POLICY,spec_matches as upright_spec_matches
            if not (allow_upright_grasp and allow_private_loaded and allow_open_reverse and not allow_post_lift_refresh
                    and backend=='python' and execution_profile==profiles.FULL_RESET and placement_goal_xy is not None
                    and config['upright_grasp_policy'] in (UPRIGHT_POLICY,SEED_FIRST_POLICY,YAW90_POLICY)
                    and upright_spec_matches(config.get('upright_grasp_spec'),config['upright_grasp_policy'])):
                raise ValueError('upright grasp cannot qualify an existing cohort')
        elif allow_upright_grasp:raise ValueError('requested upright grasp policy missing')
        if config.get('post_lift_refresh_policy','none')!='none':
            from panda_manipulation.post_lift_refresh import POLICY as POST_LIFT_POLICY,spec_matches
            if not (allow_post_lift_refresh and allow_private_loaded and allow_open_reverse and backend=='python'
                    and execution_profile==profiles.FULL_RESET and placement_goal_xy is not None
                    and config['post_lift_refresh_policy']==POST_LIFT_POLICY
                    and spec_matches(config.get('post_lift_refresh_spec'))):
                raise ValueError('post-lift refresh cannot qualify an existing cohort')
        elif allow_post_lift_refresh:raise ValueError('requested post-lift refresh policy missing')
        if config.get('loaded_reverse_branch_policy','none')!='none':
            from panda_manipulation.private_loaded_reverse import POLICY as LOADED_POLICY
            if not (allow_private_loaded and allow_open_reverse and backend=='python'
                    and execution_profile==profiles.FULL_RESET and placement_goal_xy is not None
                    and config['loaded_reverse_branch_policy']==LOADED_POLICY
                    and config.get('ompl_pre_place_diagnostic') is True
                    and config.get('scope')==(endpoint_scope if allow_endpoint_survey else
                        'private loaded reverse diagnostic; never qualification or formal reliability')):
                raise ValueError('private loaded reverse diagnostic cannot qualify an existing cohort')
        elif allow_private_loaded:raise ValueError('private loaded reverse requested but missing')
        if config.get('open_reverse_branch_policy','none')!='none':
            from panda_manipulation.open_reverse_branch import POLICY as REVERSE_POLICY
            if not (allow_open_reverse and backend=='python' and placement_goal_xy is not None
                    and execution_profile==profiles.FULL_RESET and config['open_reverse_branch_policy']==REVERSE_POLICY
                    and config.get('scope')==(endpoint_scope if allow_endpoint_survey else
                        'private loaded reverse diagnostic; never qualification or formal reliability'
                        if allow_private_loaded else 'planned-open reverse seed diagnostic; never qualification or formal reliability')):
                raise ValueError('planned-open reverse seed diagnostic cannot qualify an existing cohort')
        elif allow_open_reverse:raise ValueError('planned-open reverse diagnostic policy missing')
        if config.get('observe_calibration_contact') is True and not allow_calibration_contact:
            raise ValueError('passive observation cannot qualify an existing cohort')
        if allow_calibration_contact and not (backend=='native' and allow_native_refresh
                and config.get('observe_calibration_contact') is True
                and config.get('native_calibration_refresh_policy')=='native_unapplied_suffix_refresh_v1'):
            raise ValueError('passive observer requires an explicit native refresh reader')
        if config.get('native_calibration_refresh_policy','none')!='none':
            expected_scope='explicit unapplied-suffix refresh diagnostic; never old qualification'
            if calibration_stress_profile is not None:
                if config.get('calibration_refresh_stress_profile')!=calibration_stress_profile or config.get('controlled_intervention') is not True:
                    raise ValueError('controlled stress profile/provenance mismatch')
                expected_scope='controlled calibration stress diagnostic; never natural reliability or qualification'
            elif config.get('calibration_refresh_stress_profile','none')!='none':raise ValueError('stress requires its separate reader')
            if config.get('observe_calibration_contact') is True:
                from panda_manipulation.calibration_contact_observer import POLICY as OBSERVER_POLICY,SCOPE as OBSERVER_SCOPE
                if not (allow_calibration_contact and config.get('calibration_contact_observer_policy')==OBSERVER_POLICY
                        and config.get('calibration_contact_base_scope')==expected_scope):
                    raise ValueError('passive calibration observation requires its separate diagnostic reader')
                expected_scope=OBSERVER_SCOPE
            elif allow_calibration_contact:raise ValueError('passive diagnostic observation missing')
            if not (allow_native_refresh and backend=='native' and placement_goal_xy is not None
                    and execution_profile==profiles.FULL_RESET
                    and config['native_calibration_refresh_policy']=='native_unapplied_suffix_refresh_v1'
                    and config.get('scope')==expected_scope):
                raise ValueError('refresh diagnostic cannot qualify an old fixed/goal protocol')
        elif allow_native_refresh:raise ValueError('diagnostic refresh policy missing')
        health = read(base / 'shutdown_health.json')
        native = backend == 'native'
        if native and 'observer_teardown_policy' in config:
            from panda_manipulation.observer_teardown import LIMIT_S
            receipt=read(base/'observer_teardown.json')
            if (config['observer_teardown_policy']!='post_launch_observer_teardown_v1' or
                    receipt.get('policy')!=config['observer_teardown_policy'] or receipt.get('state')!='COMPLETED' or
                    receipt.get('limit_s')!=LIMIT_S or not 0<=receipt.get('elapsed_s',-1)<LIMIT_S or
                    result.get('capture_state')!='FINALIZED' or result.get('observer_teardown')!=receipt or
                    (base/'observer_teardown_trace.log').read_bytes()):
                integrity.append('observer teardown incomplete or inconsistent')
        task = result['native_result' if native else 'pipeline_result']
        pad_qualification=False
        if native and config.get('controller_gate_policy')=='split_preplan_dispatch_v1' and task.get('final_state')=='SUCCESS':
            from panda_manipulation.controller_start import phase_readback
            phase_readback(task['execution_events'])
        if stock_qualification is not None:
            from panda_manipulation import stock_obstacle_qualification as stock
            from panda_manipulation.admission_model import verify_terminal
            frozen,binding=stock_qualification
            from panda_manipulation import connected_obstacle_qualification
            if frozen['body']['policy']==connected_obstacle_qualification.POLICY:stock=connected_obstacle_qualification
            from panda_manipulation import pitched_obstacle_qualification
            if frozen['body']['policy']==pitched_obstacle_qualification.POLICY:stock=pitched_obstacle_qualification
            from panda_manipulation import settled_obstacle_qualification
            if frozen['body']['policy']==settled_obstacle_qualification.POLICY:stock=settled_obstacle_qualification
            if frozen['body']['policy']==settled_obstacle_qualification.scene_registry.POLICY:stock=settled_obstacle_qualification.scene_registry
            if frozen['body']['policy']==settled_obstacle_qualification.envelope_registry.POLICY:stock=settled_obstacle_qualification.envelope_registry
            if frozen['body']['policy']==settled_obstacle_qualification.origin_registry.POLICY:stock=settled_obstacle_qualification.origin_registry
            if frozen['body']['policy']==settled_obstacle_qualification.held_registry.POLICY:stock=settled_obstacle_qualification.held_registry
            from panda_manipulation import bounded_obstacle_qualification
            for candidate in (bounded_obstacle_qualification.registry,bounded_obstacle_qualification.quintic_registry,
                              bounded_obstacle_qualification.eight_worker_registry,
                              bounded_obstacle_qualification.eight_worker_nominal_registry,
                              bounded_obstacle_qualification.pad_qualification_registry,
                              bounded_obstacle_qualification.pad_formal_registry):
                if frozen['body']['policy']!=candidate.POLICY:continue
                stock=candidate
                bounded=bounded_obstacle_qualification
            if (not scene_context or not expected_runtime or execution_profile!=profiles.FULL_RESET or
                    placement_goal_xy!=list(stock.parent.PLACEMENT_XY) or frozen['body']['source_commit']!=commit or
                    binding['snapshot_id']!=snapshot['snapshot_id'] or binding['context']!=scene_context or
                    snapshot['body'].get('acquisition_binding')!=binding['acquisition_binding']):
                raise ValueError('centered task requires a frozen new-purpose declared input')
            scene_id=scene_context['body']['scene']['scene_id']
            source,=[row for row in frozen['body']['sources'] if row['scene_id']==scene_id]
            stock.validate_binding(binding,source,commit,expected_runtime['selected_sensor_runtime'],frozen)
            contact_profile=getattr(stock,'FINGER_CONTACT_PROFILE','stock')
            pad_qualification=stock in (bounded_obstacle_qualification.pad_qualification_registry,
                                        bounded_obstacle_qualification.pad_formal_registry)
            if pad_qualification:
                model=expected_runtime[bounded.PAD_MODEL_KEY]
                mode='cohort' if stock is bounded_obstacle_qualification.pad_formal_registry else 'qualification'
                if (not re.fullmatch('[0-9a-f]{64}',model) or frozen['body']['mode']!=mode
                        or model!=(task.get('start_scene_admission') or {}).get('robot_description_sha256')
                        or config.get('peer_flat_pad_urdf_sha256')!=(model if native else None)):
                    raise ValueError('pad qualification model or acquisition scope differs')
            errors.extend(stock.capture_errors(backend,config,task,directory=base))
            if task.get('start_scene_admission_verified') or task.get('endpoint_fk_agreement') or task.get('final_state')=='SUCCESS':
                if verify_terminal(task,base/'world.sdf',contact_profile)!=result.get('fk_replay'):integrity.append('centered FK replay changed')
        if not pad_qualification and (config.get('fixed_pad_diagnostic') or task.get('fixed_pad_diagnostic')):
            raise ValueError('pad captures cannot populate a stock or development qualification')
        if not pad_qualification and (expected_native_peer_urdf is not None or native and (
                config.get('peer_flat_pad_urdf_sha256') or config.get('finger_contact_profile','stock')!='stock')):
            from panda_manipulation.finger_contact_geometry import pad_receipts
            if not (native and expected_native_peer_urdf and re.fullmatch('[0-9a-f]{64}',expected_native_peer_urdf)
                    and placement_goal_xy is not None and scene_context is not None and execution_profile==profiles.FULL_RESET
                    and config.get('finger_contact_profile')=='flat_pad_v1'
                    and expected_native_peer_urdf==config.get('peer_flat_pad_urdf_sha256')==(task.get('start_scene_admission') or {}).get('robot_description_sha256')):
                raise ValueError('matched pad peer is a separate development profile; model admission differs')
            if result['final_state']=='SUCCESS' and not pad_receipts(base/'rotation_samples.csv'):
                integrity.append('no elevated bilateral Gazebo pad receipt for the successful peer')
        if allow_endpoint_survey:
            from panda_manipulation.endpoint_survey import readback_errors as endpoint_errors
            integrity.extend(endpoint_errors(task))
            from panda_manipulation.wrist_seed import SURVEY_POLICY as WRIST_SURVEY,CONSISTENT_SURVEY_POLICY
            if config['endpoint_survey_policy'] in (WRIST_SURVEY,CONSISTENT_SURVEY_POLICY):
                model=task.get('wrist_seed_model',{})
                if (model!=config.get('wrist_seed_model')
                        or manifest['files'].get(model.get('source_key'))!=model.get('source_sha256')):
                    integrity.append('wrist seed model is not bound to committed source and actual node')
        if allow_open_reverse:
            from panda_manipulation.open_reverse_branch import readback_errors as reverse_seed_errors
            if task.get('open_reverse_branch_policy')!=config['open_reverse_branch_policy']:
                integrity.append('actual planned-open reverse policy differs')
            errors.extend(reverse_seed_errors(task))
        if allow_private_loaded:
            from panda_manipulation.private_loaded_reverse import readback_errors as loaded_errors
            if task.get('loaded_reverse_branch_policy')!=config['loaded_reverse_branch_policy']:
                integrity.append('actual private loaded reverse policy differs')
            errors.extend(loaded_errors(task))
        if allow_calibration_contact:
            from panda_manipulation.calibration_contact_observer import readback_errors,raw_contact_summary
            observer=read(base/'calibration_contact_receipts.json')
            observation_errors=readback_errors(observer,task)
            integrity.extend(observation_errors)
            if result.get('calibration_contact_observer_errors')!=observation_errors:
                integrity.append('passive observation producer/readback differ')
            if not observation_errors and read(base/'calibration_contact_summary.json')!=raw_contact_summary(observer):
                integrity.append('passive raw contact summary does not replay')
        physical = result['physical_validation' if native else 'physical_row']
        explicit_goal=None
        if placement_goal_xy is not None:
            from panda_manipulation import object_placement_goal
            explicit_goal=object_placement_goal.admit(base/'world.sdf',ROOT/'src/panda_manipulation/urdf/panda_gz.urdf.xacro',placement_goal_xy)
            if (config.get('explicit_object_placement_goal')!=explicit_goal
                    or config.get('place_position' if native else 'place_center')!=explicit_goal['object_center']):
                raise ValueError('explicit goal config/world binding differs')
            errors.extend(object_placement_goal.readback_errors(backend,explicit_goal,task,physical))
        elif config.get('explicit_object_placement_goal') is not None:
            raise ValueError('explicit goal requires its separate protocol reader')
        elapsed = result.get('elapsed_s') if native else physical.get('elapsed_s')
        log_text = (base / ('launch.log' if native else 'trial_001.log')).read_text()
        from python_execution_lifecycle import verify_frozen_bridge_exit, verify_qualified_success_path
        from panda_manipulation import qualified_python_success as success_path
        bridge_log=(base/'launch_raw.log').read_text() if native and config.get('capture_log_policy') else log_text
        verify_frozen_bridge_exit(expected_runtime,config,cleanup,health,bridge_log)
        qualified_policy = success_path.runtime_policy(expected_runtime or {})
        if qualified_policy is not None and not pad_qualification:
            raise ValueError('qualified Python success path requires the registered pad protocol')
        verify_qualified_success_path(base, config, task, physical, cleanup, health, bridge_log,
                                      policy=None if native else qualified_policy)
        if not native and qualified_policy is not None and (
                task.get('final_state') == 'SUCCESS' or task.get('gripper_command_history')
                or any(row.get('transport_attempted') for row in task.get('arm_action_deadline_events', []))):
            from panda_manipulation.monitor_bootstrap import FIELD, verify
            verify(task[FIELD], task['required_planning_scene_object_ids'])
        from panda_manipulation.controller_start import verify_configured_serial_start
        verify_configured_serial_start(log_text,config)
        if calibration_stress_profile is not None:
            from panda_manipulation.calibration_refresh_stress import report
            stress=report(log_text.splitlines(),task,calibration_stress_profile)
            integrity.extend(stress['injection_errors'])
        if native and config.get('capture_log_policy') is not None:
            from panda_manipulation.capture_log import POLICY as LOG_POLICY,readback_errors as log_storage_errors
            import run_mtc_plan_smoke as native_planning
            raw_log=(base/'launch_raw.log').read_bytes()
            if config['capture_log_policy']!=LOG_POLICY:integrity.append('native capture log policy differs')
            integrity.extend(log_storage_errors(result.get('capture_log'),raw_log))
            normalized=native_planning.sanitize_output(raw_log.decode('utf-8'))
            expected_normalization=dict(policy='native_launch_log_sanitization_v1',raw_file='launch_raw.log',normalized_file='launch.log',
                raw_sha256=sha256(raw_log).hexdigest(),normalized_sha256=sha256(normalized.encode()).hexdigest())
            if log_text!=normalized or result.get('native_log_normalization')!=expected_normalization:
                integrity.append('native raw/sanitized log replay differs')
        if pad_qualification and (mode=='cohort' or bounded.PAD_SPAWN_KEY in expected_runtime):
            from panda_manipulation.finger_contact_geometry import verify_pad_spawn
            verify_pad_spawn(log_text.splitlines(),expected_runtime[bounded.PAD_SPAWN_KEY])
        source_check(manifest, config, commit)
        if allow_endpoint_survey and config['endpoint_survey_policy']==CONSISTENT_SURVEY_POLICY:
            from panda_manipulation.ik_consistency import source_model_errors,MODEL_SOURCE_KEY
            xml=subprocess.check_output(GIT+['show',commit+':'+MODEL_SOURCE_KEY],cwd=ROOT)
            integrity.extend(source_model_errors(task.get('wrist_seed_model'),xml))
        if task.get('final_state') not in ('SUCCESS', 'FAILED'):
            integrity.append('task terminal missing')
        if config.get('world_sha256') != expected_world or sha256((base / 'world.sdf').read_bytes()).hexdigest() != expected_world:
            integrity.append('captured fixed world differs')
        if config.get('controlled_target_snapshot') != snapshot:
            integrity.append('controlled RGB-D input differs')
        if scene_context is not None:
            if (regression_scene.canonical(config.get('regression_scene')) != regression_scene.canonical(scene_context['body']['scene'])
                    or config.get('base_world_sha256') != sensor_spec['base_world_sha256']
                    or snapshot['body']['source_commit'] != commit):
                integrity.append('declared scene source/setup binding differs')
            from panda_manipulation.controlled_target_snapshot import native_readback_errors,python_readback_errors
            errors.extend((native_readback_errors if native else python_readback_errors)(task,snapshot))
        if sensor_spec is not None:
            from panda_manipulation.sensor_runtime import verify_full_capture_sensor
            integrity.extend(verify_full_capture_sensor(config,result,(base/'world.sdf').read_bytes(),sensor_base,sensor_spec,
                expected_runtime.get('selected_sensor_runtime') if expected_runtime is not None else None))
        expected = {fixed.COMMON[i][2:].replace('-', '_'): fixed.COMMON[i + 1]
                    for i in range(len(fixed.COMMON) - 1) if fixed.COMMON[i].startswith('--') and not fixed.COMMON[i + 1].startswith('--')}
        expected['timeout_s'] = 240.
        expected.update(require_clean_shutdown=True, owned_execute_trajectory=True,
                        observe_home_feedback=True, observe_physical_trace=True, observe_transfer_rotation=True)
        extra = fixed.NATIVE if native else fixed.PYTHON
        expected.update({extra[i][2:].replace('-', '_'): extra[i + 1]
                         for i in range(len(extra) - 1) if extra[i].startswith('--') and not extra[i + 1].startswith('--')})
        expected.update(profiles.expected_config(backend,execution_profile))
        if stock_qualification is not None:expected['grasp_selection_policy']=stock.SPEC['python_selection'] if not native else 'none'
        if bounded is not None:expected['gripper_execution_policy']=bounded.HAND_POLICY
        if native:expected.update(native_services=True, verify_execution_scene=True)
        expected['computation_budget_fault_profile'] = 'none'
        if native:expected.update(native_probe_force_profile='none', native_source_fault_profile='none')
        if any(type(config.get(key)) is not type(value) or config[key] != value for key, value in expected.items()):
            integrity.append('frozen execution configuration differs')
        if any(config.get(key) for key in ('debug_gazebo', 'debug_native_task', 'debug_move_group', 'debugger_observer_interference',
                                          'attach_gazebo_on_shutdown', 'recovery_probe_disturbance', 'probe_arm_cancellation',
                                          'probe_hand_cancellation', 'direct_place_diagnostic', 'ordered_bridge_exit_diagnostic')+
               (() if allow_private_loaded else ('ompl_pre_place_diagnostic',))):
            integrity.append('instrumented/fault capture cannot qualify normal fixed cohort')
        if result.get('ordered_bridge_exit_diagnostic') is True:
            integrity.append('private bridge exit diagnostic cannot qualify normal fixed cohort')
        observed_sdk = ((result.get('selected_sensor_runtime') or {}).get('observed_sdk') or {})
        if bounded is not None:
            integrity.extend(bounded.replay_runtime(backend,config,task,result,log_text.splitlines(),
                expected_runtime[bounded.RUNTIME_KEY],release_waveform=stock.RELEASE_WAVEFORM,
                worker_profile=stock.WORKER_PROFILE,fixed_pad_diagnostic=pad_qualification,pad_qualification=pad_qualification))
            terminal_log=raw_log.decode('utf-8') if native and config.get('capture_log_policy') is not None else log_text
            integrity.extend(bounded.replay_terminal(backend,task,terminal_log.splitlines()))
        elif 'controller_clock_diagnostic' in config or 'diagnostic_maps' in observed_sdk:
            integrity.append('controller clock overlay diagnostic cannot qualify a formal cohort')
        if task.get('direct_place_diagnostic'):
            integrity.append('direct-place diagnostic cannot qualify normal fixed cohort')
        if (config.get('payload_settling_policy')=='shared_payload_settling_reset_v2'
                or task.get('payload_settling_policy')=='shared_payload_settling_reset_v2') and execution_profile!=profiles.FULL_RESET:
            integrity.append('experimental settling reset cannot qualify the frozen normal cohort')
        if execution_profile==profiles.FULL_RESET and config.get('settling_disturbance_profile')!='none':
            integrity.append('normal reset-v4 profile requires explicit disturbance-free capture')
        from panda_manipulation.settling_disturbance import events_from_lines
        if config.get('settling_disturbance_profile','none')!='none' or events_from_lines(log_text.splitlines()):
            integrity.append('settling physical disturbance cannot qualify a nominal frozen cohort')
        if config.get('loaded_placement_margin_policy','none')!='none' or task.get('loaded_placement_margin_policy','none')!='none':
            integrity.append('experimental placement margin capture cannot qualify normal fixed cohort')
        stop = cleanup.get('gazebo_stop_service', {})
        from check_ros_graph_smoke import shutdown_report
        replayed_health = shutdown_report(log_text, cleanup.get('graceful_launch_exit') is True)
        if any(health.get(key) != value for key, value in replayed_health.items()):
            integrity.append('shutdown log replay contradicts retained health')
        if (stop.get('acknowledged') is not True or stop.get('clean_exit_observed') is not True
                or cleanup.get('residual_owned_group') is not False or health.get('verified') is not True):
            integrity.append('strict Stop/owned cleanup not verified')
        if return_code is not None and return_code != (0 if result['final_state'] == 'SUCCESS' else 1):
            integrity.append('runner exit contradicts capture verdict')
        if result.get('final_state') != 'SUCCESS' or result.get('errors') != [] or task.get('final_state') != 'SUCCESS':
            errors.append('original capture/task did not pass')
        errors.extend(fixed.physical_errors(physical, elapsed))
        errors.extend(fixed.physical_arithmetic_errors(physical, native,explicit_goal['settled_center_world'])
            if explicit_goal is not None else fixed.physical_arithmetic_errors(physical,native))
        if task.get('command_clearance_policy') != fixed.SPEC['required_command_clearance_policy']:
            errors.append('actual finite command metric policy missing')
        errors.extend(clearance_errors(task, native))
        errors.extend(numeric_errors(task, config, native))
        errors.extend(budget_errors(task, native))
        errors.extend(bounded.replay_hand(backend,task) if bounded is not None else hand_errors(task, native))
        errors.extend(profiles.readback_errors(config,task,backend,execution_profile,
            allow_native_refresh=allow_native_refresh,allow_post_lift_refresh=allow_post_lift_refresh,
            allow_upright_grasp=allow_upright_grasp,registered_centered=stock_qualification is not None,
            registered_bounded_hand=bounded is not None))
        if not native:errors.extend(deadline_errors(task))
        home = result.get('independent_home_feedback') if native else physical.get('home_feedback')
        if stock_qualification is not None and task.get('final_state')=='SUCCESS':
            from panda_manipulation.shared_hand_policy import GOALS_M
            from panda_manipulation.ik_consistency import ARM,FINGERS
            samples=(home or {}).get('samples',[])
            if ((home or {}).get('joint_names')!=ARM+FINGERS or len(samples)<3 or any(s.get('valid') is not True or
                    len(s.get('positions',[]))!=9 or any(not isinstance(x,(int,float)) or not math.isfinite(x) or abs(x-GOALS_M[2])>.001
                    for x in s['positions'][7:]) for s in samples)):
                errors.append('centered post-terminal finger measurements differ from the released goal')
        terminal = dict(final_state=task.get('final_state'), execute_trajectories=(task.get('execute_task_requested') is True and task.get('execution_performed') is True),
                        visualize_only_execution=False) if native else task
        try:
            verify_home_feedback(home, terminal)
            if home['final_state'] != 'SUCCESS':errors.append('independent home failed')
        except (ValueError, KeyError, TypeError) as error:errors.append('home replay: ' + str(error))
        errors.extend(trace_file_errors(base / 'validator_physical_pose_trace.json'))
        if native:rotation = [base / 'rotation_summary.json']
        else:rotation = list(base.glob('trial_001_telemetry_*/summary.json'))
        if len(rotation) != 1:errors.append('rotation output missing or ambiguous')
        else:errors.extend(rotation_file_errors(rotation[0].with_name('rotation_samples.csv' if native else 'samples.csv'), rotation[0]))
        if native and (result.get('build_profile_unchanged') is not True or result.get('build_profile_after') != config.get('build_profile_before')):
            integrity.append('native build profile changed')
        if not native and (result.get('prediction_build_profile_unchanged') is not True or result.get('prediction_build_profile_after') != config.get('prediction_build_profile_before')):
            integrity.append('prediction build profile changed')
        if (result.get('owned_execution_files_unchanged') is not True
                or not config.get('owned_execution_files_before')
                or result.get('owned_execution_files_after') != config['owned_execution_files_before']):
            integrity.append('owned execution files missing or changed')
        validate_identity(config.get('owned_execution_files_before'))
        if expected_runtime is not None:
            profile_key = 'build_profile_before' if native else 'prediction_build_profile_before'
            if (config.get(profile_key) != expected_runtime['native' if native else 'prediction']
                    or config.get('owned_execution_files_before') != expected_runtime['execution_files']
                    or config.get('runtime_package_versions') != expected_runtime['package_versions']):
                integrity.append('capture runtime differs from frozen cohort runtime')
        if log_text.count('owned_execute_trajectory_v1 ready') != 1 or log_text.count("Loading 'panda_manipulation_cpp/OwnedExecuteTrajectory'") != 1 or "Loading 'move_group/MoveGroupExecuteTrajectoryAction'" in log_text:
            integrity.append('sole owned execution capability not verified')
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        integrity.append('capture evidence: ' + str(error))
    failed_controller = fixed.controller_failure(task, log_text)
    task = task if isinstance(task, dict) else {}
    physical = physical if isinstance(physical, dict) else {}
    result = result if isinstance(result, dict) else {}
    if failed_controller:errors.append('unexplained controller failure evidence')
    return dict(passed=not errors and not integrity, controller_failure=failed_controller,
        integrity_verified=not integrity, task_terminal_verified=task.get('final_state') in ('SUCCESS', 'FAILED'),
        task_state=task.get('final_state'), physics_state=physical.get('final_state'), elapsed_s=elapsed,
        original_capture_state=result.get('final_state'), original_capture_errors=result.get('errors'),
        metrics={key: physical.get(key) for key in ('lift_delta_m', 'place_error_m', 'final_tilt_deg')},
        errors=errors + integrity,
        evidence_files_sha256={path.relative_to(base).as_posix(): sha256(path.read_bytes()).hexdigest()
                               for path in sorted(base.rglob('*')) if path.is_file()})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--snapshot-file', type=Path, default=DEFAULT_SNAPSHOT)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--readiness-native', type=Path)
    parser.add_argument('--readiness-python', type=Path)
    args = parser.parse_args(argv)
    out = args.output_dir.resolve()
    if out.exists() or not out.is_relative_to(ROOT / 'artifacts/runs'):
        parser.error('choose a new ignored artifacts/runs output; no resume or replacements')
    commit = git('rev-parse', 'HEAD')
    if git('status', '--porcelain'):parser.error('commit source before freezing a plan')
    snapshot = load_snapshot(args.snapshot_file.resolve())
    frozen = fixed.plan(commit, snapshot, sha256(WORLD.read_bytes()).hexdigest())
    if read(ROOT / 'docs/regression_cohorts_v1.json') != fixed.protocol_manifest():
        parser.error('committed protocol differs from generator')
    journal = fixed.initial_journal(frozen)
    out.mkdir(parents=True)
    write(out / 'plan.json', frozen); write(out / 'input_snapshot.json', snapshot)
    def persist(rows, halt):
        write(out / 'journal.json', rows)
        write(out / 'summary.json', dict(fixed.summary(rows), halt_reason=halt, execute_requested=args.execute))
        csv_text, markdown = fixed.reports(rows)
        write_text(out / 'attempts.csv', csv_text); write_text(out / 'report.md', markdown)
    persist(journal, None)
    if not args.execute:
        print('PLAN ONLY: 20 frozen cases; no ROS process launched; gates INCOMPLETE.')
        return 0
    if args.readiness_native is None or args.readiness_python is None:
        persist(journal, 'same-source untraced native/Python qualification required')
        return 2
    def cohort_identity():
        return dict(runtime_identity(), input_snapshot_sha256=sha256((out / 'input_snapshot.json').read_bytes()).hexdigest(),
                    plan_file_sha256=sha256((out / 'plan.json').read_bytes()).hexdigest())
    try:
        frozen_identity = cohort_identity()
        readiness = {backend: grade_capture(path.resolve(), backend, commit, snapshot, expected_runtime=frozen_identity)
                     for backend, path in (('native', args.readiness_native), ('python', args.readiness_python))}
    except Exception as error:
        persist(journal, 'qualification inspection failed: ' + type(error).__name__ + ': ' + str(error))
        print('REFUSED: qualification inspection failed; no case dispatched.')
        return 2
    write(out / 'readiness.json', readiness); write(out / 'runtime_identity.json', frozen_identity)
    if frozen_identity['dirty'] or not all(row['passed'] for row in readiness.values()):
        persist(journal, 'same-source untraced qualification not passed; no case dispatched')
        print('REFUSED: qualification failed; all 20 cases remain UNRUN.')
        return 2
    def invoke(case):
        destination = out / 'captures' / case['case_id']
        if destination.exists():raise ValueError('existing case output; never replace')
        with (out / (case['case_id'] + '_runner.log')).open('x') as log:
            return subprocess.run(fixed.command(case, destination, out / 'input_snapshot.json', sys.executable),
                                  cwd=ROOT, stdout=log, stderr=subprocess.STDOUT).returncode
    report, halt = fixed.execute(frozen, journal, identity=cohort_identity, frozen_identity=frozen_identity,
        invoke=invoke, grade=lambda case, code: grade_capture(out / 'captures' / case['case_id'], case['backend'], commit, snapshot,
            return_code=code, expected_runtime=frozen_identity),
        persist=persist)
    print(json.dumps(dict(report, halt_reason=halt)))
    return 0 if not halt and all(row['gate'] == 'PASS' for row in report['backends'].values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
