#!/usr/bin/env python3
"""One source-bound Python shared-hand development smoke, not a paired cohort."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess

import run_gazebo_physics_benchmark as physics
from panda_manipulation import sensor_runtime
from panda_manipulation import qualified_python_success as success_path, regression_scene
from panda_manipulation.rgbd_bridge_partition import EXIT_OPTION,ORDERED_EXIT_POLICIES
from panda_manipulation.grasp_selection_bias import FIRST_COMPLETE, PYTHON_POLICIES
from panda_manipulation.loaded_transfer_orientation import PROFILES as LOADED_TILT_PROFILES, validate_profile
from panda_manipulation.shared_hand_policy import python_readback_errors
from panda_manipulation.shared_hand_execution import POLICY as EXECUTION_POLICY, readback_errors as execution_readback_errors
from panda_manipulation.shared_payload_contact import POLICY as CONTACT_POLICY, python_readback_errors as contact_errors
from panda_manipulation.prediction_source_contract import POLICY as SOURCE_POLICY, readback_errors as source_errors
from panda_manipulation.preclose_approach import (
    POLICY as PRECLOSE_POLICY, RECOVERY_POLICY as RECOVERY_PRECLOSE_POLICY, readback_errors as preclose_errors,
)
from panda_manipulation.shared_recovery import (
    recovery_disturbance_errors, recovery_disturbance_report,
    DISTURBANCE_PROFILES, DEFAULT_DISTURBANCE_PROFILE,
)


ROOT = physics.REPO_ROOT


def carry_contact_report(out,terminal):
    from panda_manipulation.carry_contact_window import readback_errors
    traces=list(out.glob('trial_001_telemetry_*/carry_contacts.json'))
    report=dict(windows=0,complete=False,errors=['carry contact output is missing or ambiguous'])
    if len(traces)==1:
        try:
            data=traces[0].read_bytes();receipt=json.loads(data)
            failures=readback_errors(receipt,terminal)
            report=dict(windows=len(receipt['windows']),complete=bool(receipt['windows']) and not failures,
                        errors=failures,trace_sha256=hashlib.sha256(data).hexdigest())
        except (ValueError,KeyError,TypeError,OSError) as error:
            report['errors']=[str(error)]
    return report


def ompl_pre_place_readback(task):
    """Check explicit diagnostic coverage independently of the task success label."""
    goals=task.get('pre_place_goal_requests',[])
    checks=task.get('placement_fallback_checks',[])
    events=task.get('private_prediction_events',[])
    errors=[];pose_count=0
    if task.get('use_cartesian_pre_place_transfer') is not False or task.get('use_ompl_for_place') is not True:
        errors.append('OMPL pre-place diagnostic actual route differs')
    if not isinstance(goals,list) or not isinstance(checks,list) or not isinstance(events,list):
        errors.append('OMPL pre-place diagnostic records are malformed');goals=[];checks=[];events=[]
    if len(goals)>4 or len(checks)>len(goals):
        errors.append('OMPL pre-place diagnostic candidate bound differs')
    for goal in goals:
        try:
            constraints=goal['request']['goal_constraints']
            for constraint in constraints:
                for orientation in constraint['orientation_constraints']:
                    pose_count+=1
                    values=[orientation[f'absolute_{axis}_axis_tolerance'] for axis in 'xyz']
                    if (goal['executed'] is not False or orientation['link_name']!='panda_hand'
                            or type(orientation['weight']) not in (int,float) or orientation['weight']!=1.
                            or any(type(value) not in (int,float) or not math.isfinite(value)
                                   or not 0<value<=.04 for value in values)):
                        raise ValueError('goal orientation bound differs')
        except (ValueError,KeyError,TypeError,AttributeError) as error:
            errors.append('OMPL pre-place diagnostic goal: '+str(error))
    if not goals or not pose_count or not checks:
        errors.append('OMPL pre-place diagnostic modified branch was not exercised')
    seen=set();passes=0
    for check in checks:
        try:
            sequence=check['private_prediction_sequence']
            if type(sequence) is not int or not 1<=sequence<=len(events) or sequence in seen:
                raise ValueError('private query sequence differs')
            seen.add(sequence);event=events[sequence-1];request=event['request']
            if (check['stage']!='pre_place_descent' or check['executed'] is not False
                    or type(check['required_fraction']) not in (int,float) or check['required_fraction']!=1.
                    or type(event['sequence']) is not int or event['sequence']!=sequence
                    or type(event['mode']) is not int or event['mode']!=1
                    or event['source_phase']!='ATTACHED_TRANSFER' or event['phase']!='ATTACHED_DESCENT'
                    or request['source_phase']!='ATTACHED_TRANSFER' or request['phase']!='ATTACHED_DESCENT'
                    or len(request['waypoints'])!=2 or event['source_validation_errors']!=[]
                    or event['source_acquisition_report']['source_snapshot_received'] is not True):
                raise ValueError('private descent query binding differs')
            if check['success'] is True and event['fraction']==1. and event['errors']==[]:
                passes+=1
        except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
            errors.append('OMPL pre-place diagnostic descent: '+str(error))
    exercised=bool(goals and pose_count and checks and not errors)
    if not passes:errors.append('OMPL pre-place diagnostic selected descent did not complete')
    return dict(requested_route='ompl_pre_place',actual_use_cartesian_pre_place_transfer=task.get('use_cartesian_pre_place_transfer'),
        actual_use_ompl_for_place=task.get('use_ompl_for_place'),goal_request_count=len(goals),
        pose_goal_count=pose_count,private_descent_query_count=len(checks),
        changed_branch_exercised=exercised,changed_branch_completed=exercised and passes>0,
        completed_private_descent_queries=passes,errors=errors,
        qualification=False)


def main(*, sensor_wait_sha=None, shadow_case=None, pacing_case=None, deferral_case=None, executor_witness=False,
         defer_close_hold_gc=False, attach_control_bridge=False, ordered_control_bridge=False,
         held_executor_witness=False, central_deferral=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--timeout-s',type=float,default=300.)
    parser.add_argument('--sensor-implementation',choices=['stock','serialized'],default=None)
    parser.add_argument('--sensor-binding',choices=['search_path','absolute_sdf'],default=None)
    parser.add_argument('--controller-clock-profile', type=Path,
                        help='load and observe a pinned development-only controller clock library')
    parser.add_argument('--regression-scene',default=None)
    parser.add_argument('--simulation-pacing-profile',choices=[regression_scene.PACED_055])
    parser.add_argument('--target-pose-acquisition-profile',choices=[regression_scene.TARGET_POSE_100_HZ])
    parser.add_argument(EXIT_OPTION,choices=ORDERED_EXIT_POLICIES)
    parser.add_argument('--terminal-quiescence-diagnostic', action='store_true')
    parser.add_argument('--reverse-approach-scheduling-diagnostic', action='store_true')
    parser.add_argument(success_path.OPTION, choices=(success_path.POLICY,))
    parser.add_argument('--placement-goal-xy',nargs=2,type=float,default=None,metavar=('X','Y'))
    parser.add_argument('--ompl-pre-place-diagnostic',action='store_true',
                        help='select the existing OMPL pre-place route; development only, never qualification')
    parser.add_argument('--direct-place-diagnostic', action='store_true',
                        help='select direct placement and private released-retreat lookahead; never qualification')
    parser.add_argument('--loaded-placement-margin-policy',default='none',choices=['none','hand_payload_goal_margin_5mm_v1'])
    parser.add_argument('--open-reverse-branch-policy',default='none',choices=['none','planned_open_reverse_seed_v1'])
    parser.add_argument('--loaded-reverse-branch-policy',default='none',choices=['none','private_loaded_reverse_seed_v1'])
    parser.add_argument('--use-nominal-placement-ik-seed',action='store_true')
    parser.add_argument('--use-pre-place-first-ik-seed',action='store_true')
    parser.add_argument('--constrain-loaded-transfer-orientation',action='store_true')
    parser.add_argument('--loaded-transfer-tilt-profile',default='nominal',choices=LOADED_TILT_PROFILES)
    parser.add_argument('--private-sparse-transfer-response',action='store_true')
    parser.add_argument('--private-corridor-sampling',action='store_true')
    parser.add_argument('--private-bounded-joint-search',action='store_true')
    parser.add_argument('--private-bounded-joint-clearance-screen',action='store_true')
    parser.add_argument('--private-nominal-timing-retry',action='store_true')
    parser.add_argument('--post-lift-refresh-policy',default='none',choices=['none','python_post_lift_owned_refresh_v1'])
    parser.add_argument('--upright-grasp-policy',default='none',choices=['none','gravity_box_face_grasp_v1','gravity_box_face_seed_first_v2','gravity_box_face_seed_first_yaw90_v3'])
    parser.add_argument('--upright-ik-prior-file',type=Path)
    parser.add_argument('--endpoint-survey-policy',default='none',choices=['none','original_face_endpoint_survey_v1','goal_conditioned_wrist_endpoint_survey_v2','consistent_wrist_endpoint_survey_v3','original_contact_face_endpoint_survey_v4'])
    parser.add_argument('--numeric-limits-policy',default='none',choices=['none','shared_planning_numeric_limits_v1'])
    parser.add_argument('--pregrasp-probe-policy',default='none',choices=['none','shared_palm_pregrasp_1s_v1'])
    parser.add_argument('--arm-action-deadline-policy',default='none',choices=['none','owned_arm_action_deadlines_v1'])
    parser.add_argument('--loaded-transfer-watch-policy',default='none',choices=['none','owned_loaded_transfer_watch_v1'])
    parser.add_argument('--loaded-start-alignment-policy',default='none',choices=['none','watched_loaded_start_alignment_v1'])
    parser.add_argument('--loaded-hold-probe-policy',default='none',choices=['none','stationary_loaded_hold_v1'])
    parser.add_argument('--carry-prefix-fixture-file',default='')
    parser.add_argument('--carry-prefix-fixture-sha256',default='')
    parser.add_argument('--enable-carry-prefix-join',action='store_true')
    parser.add_argument('--carry-prefix-execution-role',default='none',choices=['none','reference','slower'])
    parser.add_argument('--loaded-transfer-pose-clock',default='receipt',choices=['receipt','acquisition'])
    from panda_manipulation.finger_contact_geometry import PROFILES as FINGER_PROFILES
    parser.add_argument('--finger-contact-profile',default='stock',choices=FINGER_PROFILES)
    parser.add_argument('--enable-flat-transfer-duration-screen',action='store_true')
    parser.add_argument('--enable-flat-transfer-time-stretch',action='store_true')
    parser.add_argument('--enable-flat-transfer-spline-projection',action='store_true')
    parser.add_argument('--enable-projection-replan',action='store_true')
    parser.add_argument('--enable-acceleration-repair',action='store_true')
    parser.add_argument('--enable-first-pass-reference',action='store_true')
    parser.add_argument('--select-projection-reference',action='store_true')
    parser.add_argument('--transfer-geometric-hint-file',default='')
    parser.add_argument('--transfer-geometric-hint-sha256',default='')
    parser.add_argument('--enable-geometric-hint-lift-screen',action='store_true')
    parser.add_argument('--enable-velocity-limited-descent',action='store_true')
    parser.add_argument('--enable-continuous-loaded-descent',action='store_true')
    parser.add_argument('--enable-transfer-duration-guard',action='store_true')
    parser.add_argument('--enable-tilted-grasp-standoff',action='store_true')
    parser.add_argument('--center-pad-case',choices=('none','original','centered'),default='none')
    parser.add_argument('--stopped-prefix-file',type=Path)
    parser.add_argument('--stopped-prefix-sha256')
    parser.add_argument('--stopped-prefix-pick-seed',action='store_true')
    parser.add_argument('--stopped-prefix-tight-connection',action='store_true')
    parser.add_argument('--enable-neutral-pre-place',action='store_true')
    parser.add_argument('--enable-lazy-pregrasp',action='store_true')
    parser.add_argument('--enable-calibrated-suffix',action='store_true')
    parser.add_argument('--calibrated-bridge-capture',type=Path)
    parser.add_argument('--calibrated-bridge-sha256',default='')
    parser.add_argument('--calibrated-bridge-slower',action='store_true')
    parser.add_argument('--calibrated-bridge-role',choices=['none','reference','slower'],default='none')
    parser.add_argument('--calibrated-bridge-preview-descent',action='store_true')
    parser.add_argument('--calibrated-bridge-execute-placement',action='store_true')
    parser.add_argument('--enable-low-attitude-transfer',action='store_true')
    parser.add_argument('--enable-reachable-pre-place',action='store_true')
    parser.add_argument('--enable-release-first-pre-place',action='store_true')
    parser.add_argument('--grip-compare-ik-prior-file',type=Path)
    parser.add_argument('--grip-compare-prefix-file',type=Path)
    parser.add_argument('--grip-compare-seed-only',action='store_true',
                        help='live-check only the fixed candidate in the guarded common-prefix comparison')
    parser.add_argument('--enable-scene-ranked-pregrasp',action='store_true')
    parser.add_argument('--owned-execute-trajectory',action='store_true')
    parser.add_argument('--command-clearance-policy',default='none',choices=['none','phase_world_clearance_v1'])
    parser.add_argument('--debug-gazebo',action='store_true',help='development-only owned GDB exit diagnostic; never a reliability trial')
    parser.add_argument('--attach-gazebo-on-shutdown',action='store_true',help='diagnostic only: attach after failed Stop, never during task execution')
    parser.add_argument('--diagnose-execution-descent', action='store_true')
    parser.add_argument('--observe-attachment-readback', action='store_true')
    parser.add_argument('--observe-home-feedback', action='store_true')
    parser.add_argument('--require-clean-shutdown', action='store_true')
    parser.add_argument('--gripper-execution-policy', default='legacy', choices=['legacy', EXECUTION_POLICY,'shared_hand_effort_execution_v2'])
    parser.add_argument('--payload-contact-policy', default='legacy', choices=['legacy', CONTACT_POLICY])
    parser.add_argument('--owned-attachment-calibration-policy',default='auto',
                        choices=['auto','python_owned_attachment_pose_calibration_v2'])
    parser.add_argument('--payload-settling-policy',default='none',choices=['none','shared_payload_settling_v1','shared_payload_settling_reset_v2'])
    from panda_manipulation.settling_disturbance import PROFILES as SETTLING_FAULT_PROFILES,require_profile as require_settling_fault
    parser.add_argument('--settling-disturbance-profile',default='none',choices=['none']+list(SETTLING_FAULT_PROFILES))
    parser.add_argument('--payload-recovery-policy', default='none', choices=['none', 'shared_failed_lift_recovery_v1'])
    parser.add_argument('--task-geometry-policy', default='legacy', choices=['legacy', 'shared_nominal_geometry_v1'])
    parser.add_argument('--controlled-target-snapshot-file',default='')
    parser.add_argument('--observe-physical-trace',action='store_true')
    parser.add_argument('--observe-transfer-rotation',action='store_true')
    parser.add_argument('--observe-carry-contacts',action='store_true')
    parser.add_argument('--grasp-selection-policy',default='none',choices=PYTHON_POLICIES)
    parser.add_argument('--arm-timing-policy',default='none',choices=['none','shared_arm_timing_v1'])
    parser.add_argument('--computation-budget-policy',default='none',choices=['none','shared_task_computation_budget_v1'])
    parser.add_argument('--computation-budget-fault-profile',default='none',choices=['none','pre_command_delay_41s_v1'])
    parser.add_argument('--start-scene-admission-policy',default='none',choices=['none','shared_start_scene_admission_v1'])
    parser.add_argument('--verify-workcell-fk',action='store_true')
    parser.add_argument('--outside-branch-proposals',action='store_true')
    parser.add_argument('--observe-probe-contacts',action='store_true')
    parser.add_argument('--center-stock-pinch',action='store_true')
    parser.add_argument('--model-palm-clearance',action='store_true')
    parser.add_argument('--online-outside-connection',action='store_true')
    parser.add_argument('--outside-shape-timing',action='store_true')
    parser.add_argument('--outside-release-midpoints',action='store_true')
    parser.add_argument('--stock-pitch-compensation',action='store_true')
    parser.add_argument('--settled-transfer-handoff',action='store_true')
    parser.add_argument('--require-scene-handoff',action='store_true')
    parser.add_argument('--bound-transfer-derivatives',action='store_true')
    parser.add_argument('--use-scene-origin',action='store_true')
    parser.add_argument('--fresh-handoff-entry',action='store_true')
    parser.add_argument('--diagnose-late-held-state',action='store_true',help='observe but never dispatch transfer stage 2')
    parser.add_argument('--enable-held-dispatch',action='store_true',help='require fresh held proof for each checked online segment')
    parser.add_argument('--compact-held-read',action='store_true',help='use lossless compact transport for held-state reads')
    parser.add_argument('--batched-held-tail',action='store_true',help='use independent batched contact witness')
    parser.add_argument('--slow-checked-carry',action='store_true',help='request the fixed 1.1 time scale for four checked transfers')
    parser.add_argument('--held-gc-boundary',action='store_true',help='place cyclic collection before a checked hold; diagnostic only')
    parser.add_argument('--separate-rgbd-bridge',action='store_true',help='separate bulk RGB-D from control/contact transport')
    parser.add_argument('--verify-hand-library-maps',action='store_true',
                        help='verify the actual Gazebo hand controller and PID library maps')
    parser.add_argument('--hand-release-waveform',default='linear',choices=('linear','quintic_release_v1'))
    parser.add_argument('--sdk-render-worker-profile',default='stock',choices=('stock','llvmpipe_workers_8'))
    parser.add_argument('--fixed-lift-time-profile',default='off',choices=('off','reference','stretch_6_5'))
    parser.add_argument('--fixed-pad-diagnostic',action='store_true')
    parser.add_argument('--recovery-probe-disturbance', action='store_true')
    parser.add_argument('--recovery-disturbance-profile', choices=list(DISTURBANCE_PROFILES),
                        default=DEFAULT_DISTURBANCE_PROFILE)
    args = parser.parse_args()
    if args.calibrated_bridge_execute_placement and not args.calibrated_bridge_preview_descent:
        parser.error('placement execution requires measured descent preview')
    bridge=None
    if (args.calibrated_bridge_capture or args.calibrated_bridge_sha256 or args.calibrated_bridge_slower
            or args.calibrated_bridge_role!='none' or args.calibrated_bridge_preview_descent):
        if not (args.calibrated_bridge_capture and len(args.calibrated_bridge_sha256)==64
                and args.enable_calibrated_suffix and args.enable_flat_transfer_spline_projection
                and (args.calibrated_bridge_role=='none' or args.calibrated_bridge_slower)
                and (not args.calibrated_bridge_preview_descent or args.calibrated_bridge_role!='none')
                and args.require_clean_shutdown and args.owned_execute_trajectory):
            parser.error('calibrated bridge requires a hash-bound fixture and guarded projection')
        path=args.calibrated_bridge_capture.resolve()
        if not path.is_relative_to(ROOT/'artifacts/runs'):
            parser.error('calibrated bridge fixture must stay in the local runs directory')
        bridge=dict(path=str(path),sha256=args.calibrated_bridge_sha256,slower_bridge=args.calibrated_bridge_slower,
                    carry_role=args.calibrated_bridge_role,preview_descent=args.calibrated_bridge_preview_descent,
                    execute_placement=args.calibrated_bridge_execute_placement)
    if args.loaded_transfer_pose_clock=='acquisition' and (
            args.loaded_transfer_watch_policy=='none' or args.start_scene_admission_policy=='none'):
        parser.error('acquisition pose clock requires watched Gazebo transfer and start scene admission')
    if args.loaded_transfer_watch_policy!='none':
        from panda_manipulation.loaded_transfer_watch import validate_route
        try:
            validate_route(reverse=args.loaded_reverse_branch_policy,calibrated=args.enable_calibrated_suffix,
                refresh=args.post_lift_refresh_policy,clock=args.loaded_transfer_pose_clock,
                fixed_prefix=args.grip_compare_prefix_file is not None)
        except ValueError as error:
            parser.error(str(error))
    from panda_manipulation.finger_contact_geometry import fixed_pad_scope, pad_source_binding, require_experiment
    from panda_manipulation.post_lift_refresh import POLICY as REFRESH_POLICY
    try:
        from panda_manipulation.controlled_target_snapshot import load_snapshot
        pad_input=load_snapshot(args.controlled_target_snapshot_file) if (
            args.fixed_pad_diagnostic and args.controlled_target_snapshot_file) else None
        pad_binding=pad_source_binding(pad_input)
        if args.qualified_python_success_path is not None:
            success_path.require_input(args.regression_scene, pad_input)
        fixed_pad_scope(args.fixed_pad_diagnostic,args.finger_contact_profile,scene=args.regression_scene,
            guarded=(args.enable_held_dispatch and args.compact_held_read and args.batched_held_tail
                and args.held_gc_boundary and args.stock_pitch_compensation and not args.slow_checked_carry
                and args.sdk_render_worker_profile=='llvmpipe_workers_8' and args.require_clean_shutdown
                and not args.debug_gazebo and not args.attach_gazebo_on_shutdown),
            lift_time=args.fixed_lift_time_profile,hand=args.gripper_execution_policy,release=args.hand_release_waveform,
            binding=pad_binding)
        require_experiment(args.finger_contact_profile,
            frozen_path=bool(args.carry_prefix_fixture_file or args.carry_prefix_fixture_sha256),
            controlled=bool(args.controlled_target_snapshot_file),
            stamped_hold=args.fixed_pad_diagnostic or args.loaded_hold_probe_policy!='none'
                         and args.loaded_transfer_pose_clock=='acquisition',
            calibrated_refresh=(args.enable_calibrated_suffix and args.post_lift_refresh_policy==REFRESH_POLICY
                                and args.observe_transfer_rotation and args.require_clean_shutdown))
    except (OSError,ValueError) as error:
        parser.error(str(error))
    if args.enable_flat_transfer_duration_screen and (args.finger_contact_profile!='flat_pad_v1'
            or not args.constrain_loaded_transfer_orientation or args.command_clearance_policy!='phase_world_clearance_v1'):
        parser.error('duration screen requires flat-pad constrained carry with clearance evidence')
    if (args.enable_flat_transfer_time_stretch and (args.enable_calibrated_suffix or not args.enable_flat_transfer_duration_screen)
            or args.enable_flat_transfer_spline_projection and args.enable_calibrated_suffix):
        from panda_manipulation.loaded_transfer_duration import validate_calibrated_stretch_scope
        try:
            validate_calibrated_stretch_scope(calibrated=args.enable_calibrated_suffix,
                low_attitude=args.enable_low_attitude_transfer,watch=args.loaded_transfer_watch_policy,
                clock=args.loaded_transfer_pose_clock,clearance=args.command_clearance_policy,
                fixed_prefix=args.grip_compare_prefix_file is not None,
                legacy_duration_screen=args.enable_flat_transfer_duration_screen)
        except ValueError as error:
            parser.error(str(error))
    if args.enable_flat_transfer_spline_projection and (
            args.enable_flat_transfer_time_stretch or not (args.enable_velocity_limited_descent or args.enable_calibrated_suffix)):
        parser.error('spline projection requires measured descent without uniform stretch')
    geometric_hint=None
    if args.transfer_geometric_hint_file or args.transfer_geometric_hint_sha256:
        from panda_manipulation.loaded_transfer_hint import load
        if not args.transfer_geometric_hint_file or not args.enable_flat_transfer_duration_screen:
            parser.error('transfer hint requires the guarded flat-pad duration experiment')
        try:
            geometric_hint=load(args.transfer_geometric_hint_file,args.transfer_geometric_hint_sha256)
        except (ValueError,KeyError,TypeError,OSError) as error:parser.error(str(error))
    if args.enable_geometric_hint_lift_screen and geometric_hint is None:
        parser.error('geometric hint lift screen requires a declared hint')
    if args.enable_velocity_limited_descent and (not args.enable_geometric_hint_lift_screen
            or args.loaded_reverse_branch_policy=='none' or not args.owned_execute_trajectory):
        parser.error('velocity-limited descent requires geometric hint screening and guarded private execution')
    if args.enable_continuous_loaded_descent and (args.enable_velocity_limited_descent
            or args.loaded_reverse_branch_policy!='none'
            or args.grasp_selection_policy!=FIRST_COMPLETE or not args.owned_execute_trajectory
            or args.command_clearance_policy=='none'):
        parser.error('continuous loaded descent requires separate guarded first-complete execution')
    if args.enable_transfer_duration_guard and not args.enable_continuous_loaded_descent:
        parser.error('transfer duration guard requires guarded continuous descent')
    stopped_spec={}
    if args.stopped_prefix_tight_connection and not args.stopped_prefix_pick_seed:
        parser.error('tight connection requires the admission-only pick seed')
    if args.stopped_prefix_file or args.stopped_prefix_sha256 or args.stopped_prefix_pick_seed:
        if not (args.stopped_prefix_file and args.stopped_prefix_sha256 and args.center_pad_case=='centered' and
                args.enable_calibrated_suffix and args.observe_physical_trace and args.require_clean_shutdown):
            parser.error('admission-only stopped prefix requires a centered controlled task and bound fixture')
        from panda_manipulation.stopped_prefix_probe import load as load_stopped
        stopped_spec=dict(path=str(args.stopped_prefix_file.resolve()),sha256=args.stopped_prefix_sha256)
        fixture=load_stopped(stopped_spec['path'],stopped_spec['sha256'])
        if args.stopped_prefix_pick_seed:
            if 'pick_seed' not in fixture:parser.error('stopped prefix lacks a certified pick seed')
            stopped_spec['seeded']=True
        if args.stopped_prefix_tight_connection:
            if 'connection_endpoint' not in fixture:parser.error('fixture lacks a bound connection endpoint')
            stopped_spec['tight_connection']=True
    if args.center_pad_case!='none' and not (args.select_projection_reference and args.enable_tilted_grasp_standoff
            and args.regression_scene=='obstacle.center_tall_barrier.01' and args.finger_contact_profile=='flat_pad_v1'):
        parser.error('pad comparison needs the center flat-pad selector profile')
    if args.enable_tilted_grasp_standoff and (not args.enable_continuous_loaded_descent
            or args.task_geometry_policy != 'shared_nominal_geometry_v1'
            or args.owned_attachment_calibration_policy != 'python_owned_attachment_pose_calibration_v2'):
        parser.error('tilted grasp standoff requires continuous shared geometry and measured attachment calibration')
    if args.enable_neutral_pre_place and (not args.enable_tilted_grasp_standoff or not args.enable_transfer_duration_guard):
        parser.error('neutral pre-place requires guarded tilted-standoff diagnostics')
    if args.enable_lazy_pregrasp and not args.enable_neutral_pre_place:
        parser.error('ordered lazy pre-grasp requires guarded neutral pre-place diagnostics')
    if args.enable_calibrated_suffix and not args.enable_lazy_pregrasp:
        parser.error('calibrated suffix requires ordered neutral pre-grasp diagnostics')
    if args.enable_reachable_pre_place and not (args.enable_neutral_pre_place and args.enable_low_attitude_transfer and args.private_bounded_joint_clearance_screen):
        parser.error('reachable pre-place requires guarded neutral IK and bounded world-clearance transfer')
    if args.enable_release_first_pre_place and (args.enable_reachable_pre_place or not (
            args.enable_neutral_pre_place and args.enable_low_attitude_transfer and args.private_bounded_joint_clearance_screen)):
        parser.error('release-first requires guarded clearance transfer and an exclusive seed route')
    if args.enable_low_attitude_transfer and (not args.enable_calibrated_suffix or not args.private_sparse_transfer_response
            or not args.private_bounded_joint_search or args.constrain_loaded_transfer_orientation
            or args.finger_contact_profile!='flat_pad_v1' or args.post_lift_refresh_policy!=REFRESH_POLICY):
        parser.error('low-attitude transfer requires bounded sparse calibrated flat-pad execution')
    if args.observe_carry_contacts and (not args.observe_transfer_rotation or args.loaded_transfer_watch_policy=='none'):
        parser.error('carry contact windows require watched transfer and rotation diagnostics')
    if args.loaded_hold_probe_policy!='none' and not args.observe_carry_contacts:
        parser.error('stationary hold diagnostic requires passive contact capture')
    if args.enable_carry_prefix_join and not args.carry_prefix_fixture_file:
        parser.error('watched prefix join requires a frozen fixture')
    carry_prefix_fixture=None
    if args.carry_prefix_fixture_file or args.carry_prefix_fixture_sha256:
        from panda_manipulation.carry_prefix_admission import load_fixture
        if not args.carry_prefix_fixture_file or args.loaded_hold_probe_policy=='none':
            parser.error('carry prefix fixture requires stationary hold')
        try:
            carry_prefix_fixture=load_fixture(args.carry_prefix_fixture_file,args.carry_prefix_fixture_sha256)
        except (ValueError,KeyError,TypeError,OSError) as error:parser.error(str(error))
    try:
        from panda_manipulation.carry_prefix_execution import validate_role
        validate_role(args.carry_prefix_execution_role,carry_prefix_fixture,args.enable_carry_prefix_join)
        validate_profile(args.loaded_transfer_tilt_profile,enabled=args.constrain_loaded_transfer_orientation,
            watch_policy=args.loaded_transfer_watch_policy,selection_policy=args.grasp_selection_policy)
        from panda_manipulation.loaded_start_alignment import validate_policy as validate_alignment_policy
        validate_alignment_policy(args.loaded_start_alignment_policy,tilt_profile=args.loaded_transfer_tilt_profile,
                                  watch_policy=args.loaded_transfer_watch_policy)
        from panda_manipulation.loaded_hold_probe import validate_policy as validate_hold_policy
        validate_hold_policy(args.loaded_hold_probe_policy,args.loaded_transfer_watch_policy)
    except ValueError as error:
        parser.error(str(error))
    upright_ik_prior=None;upright_ik_prior_bytes=None
    grip_compare_ik_prior=None
    if args.grip_compare_ik_prior_file is not None:
        from panda_manipulation.grip_compare_prior import model_identity,validate as validate_grip_prior
        try:
            if not args.enable_low_attitude_transfer or not args.require_clean_shutdown or args.upright_ik_prior_file:
                raise ValueError('grip comparison seed requires isolated controlled low-attitude planning')
            grip_compare_ik_prior=validate_grip_prior(json.loads(args.grip_compare_ik_prior_file.read_text()),
                model=model_identity(ROOT/'src/panda_manipulation'))
        except (OSError,ValueError,TypeError,KeyError,AttributeError) as error:
            parser.error(str(error))
    grip_compare_prefix=None
    if args.grip_compare_prefix_file is not None:
        from panda_manipulation.grip_compare_prefix import validate as validate_prefix
        try:
            grip_compare_prefix=validate_prefix(json.loads(args.grip_compare_prefix_file.read_text()),grip_compare_ik_prior)
        except (OSError,ValueError,TypeError,KeyError,AttributeError) as error:
            parser.error(str(error))
    if args.grip_compare_seed_only and (grip_compare_prefix is None or not args.enable_lazy_pregrasp):
        parser.error('fixed seed requires the guarded common-prefix comparison')
    if args.enable_scene_ranked_pregrasp and not (
            args.enable_lazy_pregrasp and args.controlled_target_snapshot_file and args.require_clean_shutdown
            and not args.grip_compare_ik_prior_file and not args.upright_ik_prior_file):
        parser.error('scene-ranked pre-grasp requires prior-free guarded controlled capture')
    if args.upright_ik_prior_file is not None:
        from panda_manipulation.grasp_ik_prior import admission_errors as prior_admission,validate as validate_prior
        try:
            errors=prior_admission(vars(args))
            if errors or not args.require_clean_shutdown or not args.controlled_target_snapshot_file:
                raise ValueError('IK prior requires guarded controlled capture: '+'; '.join(errors))
            model_sha=hashlib.sha256((ROOT/'src/panda_manipulation/urdf/panda_balanced.urdf.xacro').read_bytes()).hexdigest()
            upright_ik_prior_bytes=args.upright_ik_prior_file.read_bytes()
            upright_ik_prior=validate_prior(json.loads(upright_ik_prior_bytes),model_sha256=model_sha)
        except (OSError,ValueError,TypeError,KeyError,AttributeError) as error:parser.error(str(error))
    try:
        require_settling_fault(args.settling_disturbance_profile,args.payload_settling_policy,
            args.recovery_probe_disturbance or args.debug_gazebo or args.attach_gazebo_on_shutdown
            or args.computation_budget_fault_profile!='none' or args.direct_place_diagnostic or args.ompl_pre_place_diagnostic)
        if args.settling_disturbance_profile!='none' and not (
                args.require_clean_shutdown and args.owned_execute_trajectory and args.observe_home_feedback and args.observe_physical_trace
                and args.owned_attachment_calibration_policy=='python_owned_attachment_pose_calibration_v2'):
            raise ValueError('settling disturbance requires guarded controlled physical execution')
    except ValueError as error:parser.error(str(error))
    if args.direct_place_diagnostic and args.ompl_pre_place_diagnostic:
        parser.error('direct-place and pre-place diagnostics are mutually exclusive')
    if args.loaded_placement_margin_policy!='none' and not args.ompl_pre_place_diagnostic:
        parser.error('experimental loaded placement margin requires explicit OMPL diagnostic')
    if args.open_reverse_branch_policy!='none' and not (
            args.owned_attachment_calibration_policy=='python_owned_attachment_pose_calibration_v2'
            and args.numeric_limits_policy=='shared_planning_numeric_limits_v1'
            and args.computation_budget_policy=='shared_task_computation_budget_v1'
            and args.owned_execute_trajectory and args.require_clean_shutdown and args.placement_goal_xy is not None
            and not args.recovery_probe_disturbance and args.settling_disturbance_profile=='none'
            and (not args.ompl_pre_place_diagnostic or args.loaded_reverse_branch_policy!='none') and not args.direct_place_diagnostic
            and not args.debug_gazebo and not args.attach_gazebo_on_shutdown
            and args.computation_budget_fault_profile=='none'):
        parser.error('planned-open reverse diagnostic requires controlled guarded full-pose execution without other faults')
    if args.loaded_reverse_branch_policy!='none' and not (
            args.open_reverse_branch_policy=='planned_open_reverse_seed_v1' and args.ompl_pre_place_diagnostic
            and args.loaded_placement_margin_policy=='none'):
        parser.error('private loaded reverse requires the guarded open-reverse and OMPL pre-place diagnostics')
    if args.use_nominal_placement_ik_seed and args.loaded_reverse_branch_policy!='private_loaded_reverse_seed_v1':
        parser.error('nominal placement IK seed requires private loaded reverse diagnostics')
    if args.use_pre_place_first_ik_seed and args.loaded_reverse_branch_policy!='private_loaded_reverse_seed_v1':
        parser.error('pre-place-first IK seed requires private loaded reverse diagnostics')
    if args.constrain_loaded_transfer_orientation and not (
            args.loaded_reverse_branch_policy=='private_loaded_reverse_seed_v1' and args.arm_timing_policy!='none'):
        parser.error('loaded orientation constraint requires private loaded diagnostics and shared retiming')
    if args.private_sparse_transfer_response and not (args.constrain_loaded_transfer_orientation or args.enable_low_attitude_transfer):
        parser.error('private sparse transfer requires the constrained loaded transfer diagnostic')
    if args.private_corridor_sampling and not args.private_sparse_transfer_response:
        parser.error('private corridor sampling requires the sparse transfer diagnostic')
    if args.private_bounded_joint_search and (not args.private_sparse_transfer_response or args.private_corridor_sampling):
        parser.error('private bounded joint search requires sparse transfer without corridor sampling')
    if args.private_bounded_joint_clearance_screen and (not args.private_bounded_joint_search
            or not (args.enable_flat_transfer_duration_screen or args.center_pad_case in ('original','centered')
                    and args.select_projection_reference and args.enable_calibrated_suffix and args.finger_contact_profile=='flat_pad_v1')):
        parser.error('private clearance search requires the bounded flat-pad transfer experiment')
    if args.private_nominal_timing_retry and not args.private_bounded_joint_search:
        parser.error('nominal timing retry requires bounded sparse transfer')
    if args.post_lift_refresh_policy!='none' and not (
            (args.loaded_reverse_branch_policy=='private_loaded_reverse_seed_v1' or args.enable_calibrated_suffix)
            and args.payload_settling_policy=='shared_payload_settling_reset_v2'):
        parser.error('post-lift refresh requires private loaded execution and reset-v4 settling')
    if args.upright_grasp_policy!='none' and not (
            args.loaded_reverse_branch_policy=='private_loaded_reverse_seed_v1' and args.post_lift_refresh_policy=='none'):
        parser.error('upright grasp requires isolated private loaded execution without extra refresh')
    if args.endpoint_survey_policy!='none' and not (
            args.loaded_reverse_branch_policy=='private_loaded_reverse_seed_v1'
            and args.payload_settling_policy=='shared_payload_settling_reset_v2'
            and args.upright_grasp_policy=='none' and args.post_lift_refresh_policy=='none'):
        parser.error('read-only endpoint survey requires the isolated guarded reset-v4 diagnostic without execution-policy mixing')
    if (args.ompl_pre_place_diagnostic or args.direct_place_diagnostic) and not (
            args.owned_attachment_calibration_policy=='python_owned_attachment_pose_calibration_v2'
            and args.numeric_limits_policy=='shared_planning_numeric_limits_v1'
            and args.computation_budget_policy=='shared_task_computation_budget_v1'
            and args.owned_execute_trajectory and args.observe_home_feedback
            and not args.recovery_probe_disturbance and args.computation_budget_fault_profile=='none'
            and not args.debug_gazebo and not args.attach_gazebo_on_shutdown):
        parser.error('OMPL pre-place diagnostic requires controlled full-pose execution without other faults')
    if args.payload_settling_policy!='none' and (args.owned_attachment_calibration_policy!='python_owned_attachment_pose_calibration_v2'
            or args.computation_budget_policy=='none'):
        parser.error('payload settling requires full pose calibration and shared computation budget')
    if args.owned_attachment_calibration_policy!='auto' and not (
            args.require_clean_shutdown and args.payload_contact_policy==CONTACT_POLICY
            and args.task_geometry_policy=='shared_nominal_geometry_v1' and args.controlled_target_snapshot_file
            and args.start_scene_admission_policy=='shared_start_scene_admission_v1'
            and args.gripper_execution_policy in (EXECUTION_POLICY,'shared_hand_effort_execution_v2')):
        parser.error('full pose calibration requires controlled shared nominal execution')
    if args.sensor_implementation is not None and (not args.require_clean_shutdown or args.debug_gazebo or args.attach_gazebo_on_shutdown):
        parser.error('sensor identity capture requires untraced strict native lifecycle')
    clock_record = hand_inputs = None
    if args.controller_clock_profile:
        if not (args.sensor_implementation and args.require_clean_shutdown and args.controlled_target_snapshot_file):
            parser.error('controller clock diagnostic requires pinned sensor, controlled RGB-D input and strict shutdown')
        import controller_clock_diagnostic as clock
        try:
            clock_record = clock.freeze(args.controller_clock_profile)
        except (OSError, ValueError, TypeError, KeyError, clock.ET.ParseError) as error:
            parser.error(str(error))
    if args.verify_hand_library_maps:
        if not (clock_record and args.separate_rgbd_bridge and
                args.gripper_execution_policy == 'shared_hand_effort_execution_v2' and args.held_gc_boundary):
            parser.error('hand library evidence requires the guarded bounded-hand and split-clock/bridge profile')
        from panda_manipulation.hand_effort_runtime import TaskEffortRuntime
        try:
            hand_inputs = TaskEffortRuntime.load_inputs()
        except (OSError, ValueError, TypeError, KeyError, clock.ET.ParseError) as error:
            parser.error(str(error))
    if args.hand_release_waveform!='linear' and not (hand_inputs and args.regression_scene
            and args.observe_home_feedback and args.observe_physical_trace):
        parser.error('release waveform study requires bound hand maps, declared scene and measured Home')
    if args.sdk_render_worker_profile!='stock' and not (
            hand_inputs and args.hand_release_waveform!='linear'
            and isinstance(args.regression_scene,str) and args.regression_scene.startswith(('obstacle.','fixed.','random.'))
            and not (args.debug_gazebo or args.attach_gazebo_on_shutdown)):
        parser.error('SDK worker profile requires a guarded declared task with the quintic release')
    if args.fixed_lift_time_profile!='off' and not (
            args.regression_scene=='fixed.nominal.01' and args.sdk_render_worker_profile=='llvmpipe_workers_8'
            and args.enable_held_dispatch and args.outside_shape_timing and not args.slow_checked_carry):
        parser.error('fixed lift comparison is restricted to the guarded nominal diagnostic')
    try:
        regression_scene.require_capture_options(args.regression_scene,args.sensor_implementation,args.sensor_binding,
            controlled=True,snapshot_file=args.controlled_target_snapshot_file,geometry=args.task_geometry_policy,
            admission=args.start_scene_admission_policy)
        if args.simulation_pacing_profile and (not args.fixed_pad_diagnostic or not pad_binding or (
                sensor_wait_sha is not None and deferral_case is None)):
            raise ValueError('paced Python execution requires guarded pad qualification without an observer override')
        base_world,scene_binding=regression_scene.prepare_world(physics.DEFAULT_WORLD_PATH.read_bytes(),
            args.regression_scene,pacing=args.simulation_pacing_profile,target_pose=args.target_pose_acquisition_profile)
        world_bytes,world_binding,sensor_binding,sensor_before=sensor_runtime.prepare_capture_sensor(
            ROOT,base_world,args.sensor_implementation,args.sensor_binding)
    except (OSError,ValueError) as error:parser.error(str(error))
    if args.debug_gazebo and args.attach_gazebo_on_shutdown:parser.error('choose one Gazebo debugger mode')
    if (args.debug_gazebo or args.attach_gazebo_on_shutdown) and (not args.require_clean_shutdown or shutil.which('gdb') is None):
        parser.error('Gazebo debugger requires strict native lifecycle and installed GDB')
    if args.command_clearance_policy!='none' and (not args.owned_execute_trajectory or args.arm_action_deadline_policy=='none'):
        parser.error('command distances require guarded owned arm execution')
    if args.owned_execute_trajectory and not args.require_clean_shutdown:parser.error('owned execution requires isolated lifecycle capture')
    if args.arm_action_deadline_policy!='none' and args.numeric_limits_policy=='none':
        parser.error('owned arm deadlines require shared numeric limits')
    if not math.isfinite(args.timeout_s) or not 60<=args.timeout_s<=300:parser.error('outer timeout must be finite within 60..300 s')
    if args.numeric_limits_policy!='none' and (args.timeout_s!=240. or args.computation_budget_policy=='none'
            or args.payload_recovery_policy=='none'):parser.error('numeric limits require explicit 240 s deadline, cumulative budget and measured recovery')
    if args.pregrasp_probe_policy!='none' and (args.numeric_limits_policy=='none'
            or args.upright_grasp_policy!='none' or args.endpoint_survey_policy!='none'):
        parser.error('pre-grasp probe requires the unchanged shared candidate search and numeric limits')
    if args.grasp_selection_policy==FIRST_COMPLETE and (args.pregrasp_probe_policy=='none'
            or args.open_reverse_branch_policy=='none' or args.arm_action_deadline_policy=='none'):
        parser.error('first-complete selection requires the guarded pre-grasp probe and reverse search')
    if args.computation_budget_policy!='none' and (args.arm_timing_policy=='none'
            or args.start_scene_admission_policy=='none' or not args.controlled_target_snapshot_file):
        parser.error('computation budget requires guarded controlled shared final timing')
    if args.computation_budget_fault_profile!='none' and (args.computation_budget_policy=='none' or args.recovery_probe_disturbance):
        parser.error('pre-command budget fault requires shared allowance and no physical disturbance')
    if args.require_clean_shutdown and not (args.observe_home_feedback or args.computation_budget_fault_profile!='none'):
        parser.error('strict lifecycle development capture also requires independent home feedback')
    if args.payload_contact_policy != 'legacy' and (not args.require_clean_shutdown
            or args.gripper_execution_policy not in (EXECUTION_POLICY,'shared_hand_effort_execution_v2') or args.observe_attachment_readback):
        parser.error('shared payload contacts require strict shared execution and no legacy attachment observer')
    if (args.payload_recovery_policy != 'none' and args.payload_contact_policy != CONTACT_POLICY
            or args.recovery_probe_disturbance and args.payload_recovery_policy == 'none'):
        parser.error('recovery/disturbance requires the explicit shared payload recovery protocol')
    if not args.recovery_probe_disturbance and args.recovery_disturbance_profile != DEFAULT_DISTURBANCE_PROFILE:
        parser.error('a nondefault fault profile requires --recovery-probe-disturbance')
    out = args.output_dir.resolve()
    if out.exists() or not out.is_relative_to(ROOT / 'artifacts/runs'):
        parser.error('choose a new ignored artifacts/runs output')
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    if subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True).strip():
        parser.error('commit source before the shared hand development capture')
    controlled_snapshot=None
    if args.controlled_target_snapshot_file:
        from panda_manipulation.controlled_target_snapshot import load_snapshot
        controlled_snapshot=load_snapshot(args.controlled_target_snapshot_file)
    try:
        regression_scene.require_task_input(args.regression_scene,controlled_snapshot,world_bytes,commit)
    except (ValueError,KeyError,TypeError) as error:parser.error(str(error))
    wait_scene = sensor_runtime.PACING_SCENE if pacing_case is not None else 'obstacle.center_tall_barrier.01'
    if central_deferral:
        from panda_manipulation.rgbd_bridge_partition import ORDERED_RGBD_EXIT
        if (deferral_case is None or args.regression_scene!='obstacle.center_tall_barrier.01'
                or args.control_bridge_exit_policy!=ORDERED_RGBD_EXIT or executor_witness
                or defer_close_hold_gc or held_executor_witness):
            parser.error('central deferral requires the guarded central pair and ordered split bridges')
    if deferral_case is not None:
        if not central_deferral:wait_scene = sensor_runtime.DEFERRAL_SCENE
        if (deferral_case not in sensor_runtime.DEFERRAL_CASES or args.simulation_pacing_profile != regression_scene.PACED_055
                or sensor_wait_sha is None or shadow_case is not None or pacing_case is not None):
            parser.error('deferral pair requires the declared paced private observer')
    if executor_witness and deferral_case!='render_deferred':
        parser.error('hand executor witness requires the private render-deferred Home check')
    if defer_close_hold_gc and not executor_witness:
        parser.error('closed-hold GC deferral requires an executor witness')
    if held_executor_witness and not (
            args.regression_scene=='obstacle.negative_y_barrier.01' and args.fixed_pad_diagnostic
            and args.enable_held_dispatch and args.compact_held_read and args.batched_held_tail and args.held_gc_boundary
            and args.require_clean_shutdown and args.separate_rgbd_bridge and args.control_bridge_exit_policy
            and args.observe_home_feedback and args.observe_physical_trace and args.sensor_binding=='absolute_sdf'
            and args.sdk_render_worker_profile=='llvmpipe_workers_8' and args.sensor_implementation=='serialized'
            and not (sensor_wait_sha or shadow_case or pacing_case or deferral_case or executor_witness
                     or args.diagnose_late_held_state or attach_control_bridge or ordered_control_bridge)):
        parser.error('held executor witness requires the original negative-Y runtime without a sensor observer')
    if sensor_wait_sha is not None and not (
            args.regression_scene==wait_scene and args.fixed_pad_diagnostic
            and args.enable_held_dispatch and not args.diagnose_late_held_state
            and args.require_clean_shutdown and args.verify_hand_library_maps and args.separate_rgbd_bridge
            and args.observe_home_feedback and args.observe_physical_trace and args.sensor_binding=='absolute_sdf'
            and args.sdk_render_worker_profile=='llvmpipe_workers_8' and args.sensor_implementation=='serialized'):
        parser.error('wait observer is restricted to the registered guarded Python scene')
    out.mkdir(parents=True)
    manifest = physics.benchmark_source_manifest()
    if args.debug_gazebo:
        path='scripts/diagnostics/gazebo_shutdown.gdb'
        manifest['files'][path]=hashlib.sha256((ROOT/path).read_bytes()).hexdigest()
    if args.attach_gazebo_on_shutdown or attach_control_bridge:
        for path in ('scripts/diagnostics/allow_owned_gazebo_attach.py','scripts/owned_gazebo_attach.py'):
            manifest['files'][path]=hashlib.sha256((ROOT/path).read_bytes()).hexdigest()
    manifest['files']['scripts/run_shared_hand_python_smoke.py'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    if clock_record is not None:
        for name in ('controller_clock_diagnostic.py', 'build_controller_clock_overlay.py'):
            path = 'scripts/' + name
            manifest['files'][path] = hashlib.sha256((ROOT / path).read_bytes()).hexdigest()
    if args.endpoint_survey_policy!='none':
        for name in ('scripts/check_endpoint_survey.py','scripts/run_fixed_regression.py'):
            manifest['files'][name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    name = 'scripts/run_shared_recovery_fault_study.py'
    manifest['files'][name] = hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    if sensor_wait_sha is not None:
        name = 'scripts/diagnostics/run_pad_sensor_wait_capture.py'
        manifest['files'][name] = hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
    prediction_before = None
    if args.payload_contact_policy != 'legacy':
        from run_conditioning_single_copy import read_build_profile
        prediction_before = read_build_profile(target_names=('payload_prediction_server',))
        name = 'scripts/run_conditioning_single_copy.py'
        manifest['files'][name] = hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
    if args.require_clean_shutdown:
        for name in ('python_execution_lifecycle.py', 'run_mtc_gazebo_smoke.py',
                     'run_mtc_plan_smoke.py', 'check_ros_graph_smoke.py'):
            manifest['files']['scripts/' + name] = hashlib.sha256((ROOT / 'scripts' / name).read_bytes()).hexdigest()
    combined = hashlib.sha256()
    for name, digest in sorted(manifest['files'].items()):
        combined.update(name.encode() + b'\0' + digest.encode() + b'\n')
    manifest.update(sha256=combined.hexdigest(), source_commit=commit)
    write = lambda name, data: (out / name).write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
    write('source_manifest.json', manifest)
    (out / 'world.sdf').write_bytes(world_bytes)
    native_wait_binding = canonical_sensor = None
    if sensor_wait_sha is not None:
        from panda_manipulation.experiment_process import TAG
        canonical_sensor = sensor_before
        canonical_selection = canonical_sensor['selected_sensor']
        if sensor_wait_sha == canonical_selection['sha256']:
            raise ValueError('wait observer must not reuse the release sensor fingerprint')
        native_wait_binding, data = sensor_runtime.wait_world_evidence(
            out / 'world.sdf', canonical_selection['library_path'], sensor_wait_sha, os.environ.get(TAG),
            shadow_case=shadow_case, pacing_case=pacing_case, deferral_case=deferral_case)
        with Path(native_wait_binding['world']).open('xb') as world:
            world.write(data)
        sensor_before = sensor_runtime.freeze_sensor_runtime(dict(
            canonical_selection, library_path=native_wait_binding['observer'], sha256=sensor_wait_sha))
    placement_goal=None
    if args.placement_goal_xy is not None:
        if args.task_geometry_policy!='shared_nominal_geometry_v1':
            raise ValueError('explicit object goal requires shared upright geometry')
        from panda_manipulation.object_placement_goal import admit
        placement_goal=admit(out/'world.sdf',ROOT/'src/panda_manipulation/urdf/panda_gz.urdf.xacro',args.placement_goal_xy)
    config = dict(scope='development smoke, not a paired comparison', source_commit=commit,
                  source_sha256=manifest['sha256'], timeout_s=args.timeout_s, planner='RRTConnectkConfigDefault',
                  target_center=[.52, 0., .04], place_center=placement_goal['object_center'] if placement_goal else [.45, -.08, .041],
                  grasp_candidate_policy='shared_palm_v1', gripper_command_policy='shared_hand_goals_v1',
                  world_sha256=hashlib.sha256((out / 'world.sdf').read_bytes()).hexdigest(),
                  strict_shutdown_verified=False)
    config.update(sensor_implementation=args.sensor_implementation,sensor_binding=sensor_binding,
                  sensor_world_binding=world_binding,selected_sensor_runtime_before=sensor_before,
                  base_world_sha256=hashlib.sha256(base_world).hexdigest(),regression_scene=scene_binding)
    if native_wait_binding is not None:
        config.update(scope='private SDK sensor wait diagnostic; no qualification credit',
                      native_sensor_wait_binding=native_wait_binding, canonical_sensor_runtime=canonical_sensor)
    if clock_record is not None:config['controller_clock_diagnostic'] = clock_record
    if hand_inputs is not None:config['bounded_hand_installed_inputs'] = hand_inputs
    if placement_goal is not None:config['explicit_object_placement_goal']=placement_goal
    if scene_binding is not None:
        config['target_center']=[controlled_snapshot['body']['selected_pose']['position'][axis] for axis in 'xyz']
        config['target_center_source']='controlled_rgbd_snapshot'
    config['diagnose_execution_descent'] = args.diagnose_execution_descent
    config['observe_attachment_readback'] = args.observe_attachment_readback
    config['observe_home_feedback'] = args.observe_home_feedback
    config['require_clean_shutdown'] = args.require_clean_shutdown
    config['gripper_execution_policy'] = args.gripper_execution_policy
    config['hand_release_waveform'] = args.hand_release_waveform
    if args.sdk_render_worker_profile!='stock':config['sdk_render_worker_profile']=args.sdk_render_worker_profile
    if args.fixed_lift_time_profile!='off':config['fixed_lift_time_profile']=args.fixed_lift_time_profile
    if args.fixed_pad_diagnostic:config['fixed_pad_diagnostic']=True
    if executor_witness:config['hand_executor_witness']=True
    if held_executor_witness:config['held_executor_witness']=True
    if defer_close_hold_gc:config['defer_close_hold_gc']=True
    config['payload_contact_policy'] = args.payload_contact_policy
    from panda_manipulation.payload_contact_session import HOME_ACK_POLICY, home_ack_applies
    if home_ack_applies(args.fixed_pad_diagnostic, args.enable_held_dispatch, args.payload_contact_policy):
        config['home_scene_ack_policy'] = HOME_ACK_POLICY
    config['private_prediction_source_policy'] = SOURCE_POLICY if args.payload_contact_policy != 'legacy' else 'none'
    config['preclose_approach_policy'] = PRECLOSE_POLICY if args.payload_contact_policy != 'legacy' else 'none'
    config['payload_recovery_policy'] = args.payload_recovery_policy
    config['task_geometry_policy'] = args.task_geometry_policy
    config['controlled_target_snapshot']=controlled_snapshot
    config['start_scene_admission_policy']=args.start_scene_admission_policy
    config['verify_workcell_fk']=args.verify_workcell_fk
    config['outside_branch_proposals']=args.outside_branch_proposals
    config['observe_probe_contacts']=args.observe_probe_contacts
    config['center_stock_pinch']=args.center_stock_pinch
    config['model_palm_clearance']=args.model_palm_clearance
    config['online_outside_connection']=args.online_outside_connection
    config['outside_shape_timing']=args.outside_shape_timing
    config['outside_release_midpoints']=args.outside_release_midpoints
    config['stock_pitch_compensation']=args.stock_pitch_compensation
    config['settled_transfer_handoff']=args.settled_transfer_handoff
    config['require_scene_handoff']=args.require_scene_handoff
    config['bound_transfer_derivatives']=args.bound_transfer_derivatives
    config['use_scene_origin']=args.use_scene_origin
    if args.diagnose_late_held_state:
        config['diagnose_late_held_state']=True
    if args.enable_held_dispatch:
        config['enable_held_dispatch']=True
        config['compact_held_read']=args.compact_held_read
        config['batched_held_tail']=args.batched_held_tail
        config['slow_checked_carry']=args.slow_checked_carry
        config['held_gc_boundary']=args.held_gc_boundary
    if args.separate_rgbd_bridge:
        from panda_manipulation.rgbd_bridge_partition import partition
        from ament_index_python.packages import get_package_share_directory
        bridge_file=Path(get_package_share_directory('panda_manipulation'))/'config/gazebo_bridge.yaml'
        config['rgbd_bridge_partition']=partition(bridge_file.read_bytes())[2]
    config['fresh_handoff_entry']=args.fresh_handoff_entry
    config['controller_start_order']='serial_broadcaster_arm_hand' if args.stock_pitch_compensation else 'parallel'
    if args.stock_pitch_compensation:
        from panda_manipulation.reconcile_start import LOAD_POLICY
        config['serial_controller_load_policy']=LOAD_POLICY
    config['observe_physical_trace']=args.observe_physical_trace
    config['observe_transfer_rotation']=args.observe_transfer_rotation
    if args.observe_carry_contacts:config['observe_carry_contacts']=True
    config['grasp_selection_policy']=args.grasp_selection_policy
    config['arm_timing_policy']=args.arm_timing_policy
    config['computation_budget_policy']=args.computation_budget_policy
    config['numeric_limits_policy']=args.numeric_limits_policy
    if args.pregrasp_probe_policy!='none':config['pregrasp_probe_policy']=args.pregrasp_probe_policy
    config['arm_action_deadline_policy']=args.arm_action_deadline_policy
    if args.loaded_transfer_watch_policy!='none':config['loaded_transfer_watch_policy']=args.loaded_transfer_watch_policy
    if args.loaded_start_alignment_policy!='none':config['loaded_start_alignment_policy']=args.loaded_start_alignment_policy
    if args.loaded_hold_probe_policy!='none':config['loaded_hold_probe_policy']=args.loaded_hold_probe_policy
    if carry_prefix_fixture is not None:config['carry_prefix_fixture_sha256']=args.carry_prefix_fixture_sha256
    if args.enable_carry_prefix_join:config['enable_carry_prefix_join']=True
    if args.carry_prefix_execution_role!='none':config['carry_prefix_execution_role']=args.carry_prefix_execution_role
    if args.loaded_transfer_pose_clock!='receipt':config['loaded_transfer_pose_clock']=args.loaded_transfer_pose_clock
    if args.finger_contact_profile!='stock':config['finger_contact_profile']=args.finger_contact_profile
    if args.enable_flat_transfer_duration_screen:config['enable_flat_transfer_duration_screen']=True
    if args.enable_flat_transfer_time_stretch:config['enable_flat_transfer_time_stretch']=True
    if args.enable_flat_transfer_spline_projection:config['enable_flat_transfer_spline_projection']=True
    if args.enable_projection_replan:config['enable_projection_replan']=True
    if args.enable_acceleration_repair:config['enable_acceleration_repair']=True
    if args.enable_first_pass_reference:config['enable_first_pass_reference']=True
    if args.select_projection_reference:config['select_projection_reference']=True
    if geometric_hint is not None:config['transfer_geometric_hint_sha256']=args.transfer_geometric_hint_sha256
    if args.enable_geometric_hint_lift_screen:config['enable_geometric_hint_lift_screen']=True
    if args.enable_velocity_limited_descent:config['enable_velocity_limited_descent']=True
    if args.enable_continuous_loaded_descent:config['enable_continuous_loaded_descent']=True
    if args.enable_transfer_duration_guard:config['enable_transfer_duration_guard']=True
    if args.center_pad_case!='none':config['center_pad_case']=args.center_pad_case
    if stopped_spec:config['stopped_prefix_sha256']=stopped_spec['sha256']
    if args.stopped_prefix_pick_seed:config['stopped_prefix_seeded']=True
    if args.enable_tilted_grasp_standoff:
        config.update(enable_tilted_grasp_standoff=True,scope='tilted grasp depth diagnostic; never formal qualification')
    if args.enable_neutral_pre_place:
        config.update(enable_neutral_pre_place=True,scope='neutral pre-place diagnostic; never formal qualification')
    if args.enable_lazy_pregrasp:
        config.update(enable_lazy_pregrasp=True,scope='ordered lazy pre-grasp diagnostic; never formal qualification')
    if args.enable_calibrated_suffix:
        config.update(enable_calibrated_suffix=True,scope='calibrated suffix diagnostic; never formal qualification')
    if bridge:
        config.update(calibrated_bridge_fixture_sha256=bridge['sha256'],calibrated_bridge_slower=bridge['slower_bridge'],
                      calibrated_bridge_role=bridge['carry_role'],calibrated_bridge_preview_descent=bridge['preview_descent'],
                      calibrated_bridge_execute_placement=bridge['execute_placement'])
    if args.enable_low_attitude_transfer:
        config.update(enable_low_attitude_transfer=True,scope='low-attitude candidate diagnostic; never formal qualification')
    if grip_compare_ik_prior is not None:
        if grip_compare_ik_prior['body']['world_sha256']!=config['world_sha256']:
            parser.error('grip comparison seed world differs from the frozen input')
        config['grip_compare_ik_prior']=grip_compare_ik_prior
    if args.grip_compare_seed_only:config['grip_compare_seed_only']=True
    if args.enable_scene_ranked_pregrasp:config['enable_scene_ranked_pregrasp']=True
    if grip_compare_prefix is not None:
        config['grip_compare_prefix']=grip_compare_prefix
    config['owned_execute_trajectory']=args.owned_execute_trajectory
    config['command_clearance_policy']=args.command_clearance_policy
    if args.ompl_pre_place_diagnostic:
        config['ompl_pre_place_diagnostic']=True
        config['scope']='explicit OMPL pre-place branch diagnostic, never qualification or formal reliability'
    if args.direct_place_diagnostic:
        config['direct_place_diagnostic']=True
        config['scope']='explicit direct-place released-retreat diagnostic, never qualification or formal reliability'
    if args.loaded_placement_margin_policy!='none':
        config['loaded_placement_margin_policy']=args.loaded_placement_margin_policy
        config['scope']='loaded-placement margin selection diagnostic, never qualification or formal reliability'
    if args.open_reverse_branch_policy!='none':
        config['open_reverse_branch_policy']=args.open_reverse_branch_policy
        config['scope']='planned-open reverse seed diagnostic; never qualification or formal reliability'
    if args.loaded_reverse_branch_policy!='none':
        config['loaded_reverse_branch_policy']=args.loaded_reverse_branch_policy
        config['scope']='private loaded reverse diagnostic; never qualification or formal reliability'
    if args.use_nominal_placement_ik_seed:config['use_nominal_placement_ik_seed']=True
    if args.use_pre_place_first_ik_seed:config['use_pre_place_first_ik_seed']=True
    if args.constrain_loaded_transfer_orientation:config['constrain_loaded_transfer_orientation']=True
    if args.loaded_transfer_tilt_profile!='nominal':config['loaded_transfer_tilt_profile']=args.loaded_transfer_tilt_profile
    if args.private_sparse_transfer_response:config['private_sparse_transfer_response']=True
    if args.private_corridor_sampling:config['private_corridor_sampling']=True
    if args.private_bounded_joint_search:config['private_bounded_joint_search']=True
    if args.private_bounded_joint_clearance_screen:config['private_bounded_joint_clearance_screen']=True
    if args.enable_reachable_pre_place:config['enable_reachable_pre_place']=True
    if args.enable_release_first_pre_place:config['enable_release_first_pre_place']=True
    if args.private_nominal_timing_retry:config['private_nominal_timing_retry']=True
    if args.post_lift_refresh_policy!='none':
        from panda_manipulation.post_lift_refresh import SPEC as POST_LIFT_SPEC
        config.update(post_lift_refresh_policy=args.post_lift_refresh_policy,post_lift_refresh_spec=POST_LIFT_SPEC)
    if args.upright_grasp_policy!='none':
        from panda_manipulation.upright_grasp import contract as upright_contract
        config.update(upright_grasp_policy=args.upright_grasp_policy,upright_grasp_spec=upright_contract(args.upright_grasp_policy))
    if upright_ik_prior is not None:
        config.update(upright_ik_prior=upright_ik_prior,
            upright_ik_prior_file_sha256=hashlib.sha256(upright_ik_prior_bytes).hexdigest())
    if args.endpoint_survey_policy!='none':
        from panda_manipulation.endpoint_survey import contract as survey_contract
        config.update(endpoint_survey_policy=args.endpoint_survey_policy,endpoint_survey_spec=survey_contract(args.endpoint_survey_policy),
            scope='read-only original-face endpoint survey; no manipulation or qualification')
        from panda_manipulation.wrist_seed import SURVEY_POLICY as WRIST_SURVEY,CONSISTENT_SURVEY_POLICY,load_model
        if args.endpoint_survey_policy in (WRIST_SURVEY,CONSISTENT_SURVEY_POLICY):
            config['wrist_seed_model']=load_model(ROOT/'src/panda_manipulation/urdf/panda_balanced.urdf.xacro')
    if args.owned_attachment_calibration_policy!='auto':
        config['owned_attachment_calibration_policy']=args.owned_attachment_calibration_policy
    config['payload_settling_policy']=args.payload_settling_policy
    config['settling_disturbance_profile']=args.settling_disturbance_profile
    config['debug_gazebo']=args.debug_gazebo
    config['attach_gazebo_on_shutdown']=args.attach_gazebo_on_shutdown
    config['debugger_observer_interference']=args.debug_gazebo or args.attach_gazebo_on_shutdown or attach_control_bridge
    if attach_control_bridge:config['scope']='private fixed task with control-bridge teardown witness'
    if ordered_control_bridge:
        config['scope']='private fixed task with ordered control-bridge exit'
        config['ordered_bridge_exit_diagnostic']=True
    if args.control_bridge_exit_policy is not None:
        config['control_bridge_exit_policy']=args.control_bridge_exit_policy
    if args.terminal_quiescence_diagnostic:
        from panda_manipulation.terminal_quiescence import POLICY
        config['terminal_quiescence_diagnostic'] = POLICY
    if args.reverse_approach_scheduling_diagnostic:
        from panda_manipulation.reverse_approach_schedule import FIELD, POLICY
        config[FIELD] = POLICY
    if args.qualified_python_success_path is not None:
        config[success_path.FIELD] = args.qualified_python_success_path
    if args.attach_gazebo_on_shutdown:config['scope']='post-unconfirmed-exit owned attach diagnostic, not formal reliability'
    if args.debug_gazebo:
        config['scope']='Python/Gazebo cooperative-exit diagnostic, not formal reliability or matched control'
        config['debugger_script_sha256']=manifest['files']['scripts/diagnostics/gazebo_shutdown.gdb']
    if args.debug_gazebo or args.attach_gazebo_on_shutdown:
        executable=Path(shutil.which('gdb')).resolve();debuggee=Path('/opt/ros/jazzy/lib/ros_gz_sim/gzserver').resolve()
        config['debugger_identity']=dict(executable=str(executable),executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),
            debuggee=str(debuggee),debuggee_sha256=hashlib.sha256(debuggee.read_bytes()).hexdigest(),
            version=subprocess.check_output([str(executable),'--version'],text=True,timeout=5).splitlines()[0])
    config['computation_budget_fault_profile']=args.computation_budget_fault_profile
    config['recovery_preclose_approach_policy'] = (RECOVERY_PRECLOSE_POLICY
        if args.payload_contact_policy != 'legacy' and args.payload_recovery_policy != 'none' else 'none')
    config['recovery_probe_disturbance'] = args.recovery_probe_disturbance
    config['recovery_disturbance_profile'] = args.recovery_disturbance_profile
    if prediction_before is not None:
        config['prediction_build_profile_before'] = prediction_before
    from panda_manipulation.owned_execution_identity import execution_files
    execution_before = execution_files(ROOT) if args.owned_execute_trajectory else None
    config['owned_execution_files_before'] = execution_before
    if execution_before is not None:
        from run_mtc_gazebo_smoke import execution_runtime_versions
        config['runtime_package_versions'] = execution_runtime_versions()
    config['gazebo_server_backend'] = 'native' if args.require_clean_shutdown else 'cli'
    config['move_group_lifecycle_fix'] = args.require_clean_shutdown
    write('experiment_config.json', config)
    row = physics.run_trial(1, args.timeout_s, out, world_path=out / 'world.sdf',
                            planner_id='RRTConnectkConfigDefault', perception_mode='rgbd',
                            loaded_path_precheck=True, grasp_candidate_policy='shared_palm_v1',
                            gripper_command_policy='shared_hand_goals_v1',
                            diagnose_execution_descent=args.diagnose_execution_descent,
                            observe_attachment_readback=args.observe_attachment_readback,
                            observe_home_feedback=args.observe_home_feedback,
                            require_clean_shutdown=args.require_clean_shutdown,
                            gripper_execution_policy=args.gripper_execution_policy,
                            hand_release_waveform=args.hand_release_waveform,
                            payload_contact_policy=args.payload_contact_policy,
                            payload_recovery_policy=args.payload_recovery_policy,
                            recovery_probe_disturbance=args.recovery_probe_disturbance,
                            recovery_disturbance_profile=args.recovery_disturbance_profile,
                            task_geometry_policy=args.task_geometry_policy,
                            controlled_target_snapshot_file=args.controlled_target_snapshot_file,
                            start_scene_admission_policy=args.start_scene_admission_policy,
                            verify_workcell_fk=args.verify_workcell_fk,
                            outside_branch_proposals=args.outside_branch_proposals,
                            observe_probe_contacts=args.observe_probe_contacts,
                            center_stock_pinch=args.center_stock_pinch,
                            model_palm_clearance=args.model_palm_clearance,
                            online_outside_connection=args.online_outside_connection,
                            outside_shape_timing=args.outside_shape_timing,
                            outside_release_midpoints=args.outside_release_midpoints,
                            stock_pitch_compensation=args.stock_pitch_compensation,
                            settled_transfer_handoff=args.settled_transfer_handoff,
                            require_scene_handoff=args.require_scene_handoff,
                            bound_transfer_derivatives=args.bound_transfer_derivatives,
                            use_scene_origin=args.use_scene_origin,
                            fresh_handoff_entry=args.fresh_handoff_entry,
                            diagnose_late_held_state=args.diagnose_late_held_state,
                            enable_held_dispatch=args.enable_held_dispatch,
                            compact_held_read=args.compact_held_read,
                            batched_held_tail=args.batched_held_tail,
                            slow_checked_carry=args.slow_checked_carry,
                            fixed_lift_time_profile=args.fixed_lift_time_profile,
                            fixed_pad_scene=args.regression_scene if args.fixed_pad_diagnostic else '',
                            held_gc_boundary=args.held_gc_boundary,
                            separate_rgbd_bridge=args.separate_rgbd_bridge,
                            hand_executor_witness=executor_witness,
                            held_executor_witness=held_executor_witness,
                            defer_close_hold_gc=defer_close_hold_gc,
                            physical_trace_path=str(out/'validator_physical_pose_trace.json') if args.observe_physical_trace else '',
                            transfer_rotation_diagnostics=args.observe_transfer_rotation,
                            observe_carry_contacts=args.observe_carry_contacts,
                            grasp_selection_policy=args.grasp_selection_policy,arm_timing_policy=args.arm_timing_policy,
                            computation_budget_policy=args.computation_budget_policy,
                            numeric_limits_policy=args.numeric_limits_policy,
                            pregrasp_probe_policy=args.pregrasp_probe_policy,
                            arm_action_deadline_policy=args.arm_action_deadline_policy,
                            loaded_transfer_watch_policy=args.loaded_transfer_watch_policy,
                            loaded_start_alignment_policy=args.loaded_start_alignment_policy,
                            loaded_hold_probe_policy=args.loaded_hold_probe_policy,
                            carry_prefix_fixture_file=args.carry_prefix_fixture_file,
                            carry_prefix_fixture_sha256=args.carry_prefix_fixture_sha256,
                            enable_carry_prefix_join=args.enable_carry_prefix_join,
                            carry_prefix_execution_role=args.carry_prefix_execution_role,
                            loaded_transfer_pose_clock=args.loaded_transfer_pose_clock,
                            finger_contact_profile=args.finger_contact_profile,
                            enable_flat_transfer_duration_screen=args.enable_flat_transfer_duration_screen,
                            enable_flat_transfer_time_stretch=args.enable_flat_transfer_time_stretch,
                            enable_flat_transfer_spline_projection=args.enable_flat_transfer_spline_projection,
                            enable_projection_replan=args.enable_projection_replan,
                            enable_acceleration_repair=args.enable_acceleration_repair,
                            enable_first_pass_reference=args.enable_first_pass_reference,
                            select_projection_reference=args.select_projection_reference,
                            transfer_geometric_hint_file=args.transfer_geometric_hint_file,
                            transfer_geometric_hint_sha256=args.transfer_geometric_hint_sha256,
                            enable_geometric_hint_lift_screen=args.enable_geometric_hint_lift_screen,
                            enable_velocity_limited_descent=args.enable_velocity_limited_descent,
                            enable_continuous_loaded_descent=args.enable_continuous_loaded_descent,
                            enable_transfer_duration_guard=args.enable_transfer_duration_guard,
                            enable_tilted_grasp_standoff=args.enable_tilted_grasp_standoff,
                            center_pad_case=args.center_pad_case,
                            stopped_prefix_spec=stopped_spec,
                            enable_neutral_pre_place=args.enable_neutral_pre_place,
                            enable_lazy_pregrasp=args.enable_lazy_pregrasp,
                            enable_calibrated_suffix=args.enable_calibrated_suffix,
                            calibrated_bridge_fixture_json=json.dumps(bridge,separators=(',',':')) if bridge else '',
                            enable_low_attitude_transfer=args.enable_low_attitude_transfer,
                            enable_reachable_pre_place=args.enable_reachable_pre_place,
                            enable_release_first_pre_place=args.enable_release_first_pre_place,
                            owned_execute_trajectory=args.owned_execute_trajectory,
                            command_clearance_policy=args.command_clearance_policy,
                            debug_gazebo=args.debug_gazebo,
                            attach_gazebo=args.attach_gazebo_on_shutdown,
                            attach_control_bridge=attach_control_bridge,
                            ordered_control_bridge=ordered_control_bridge,
                            control_bridge_exit_policy=args.control_bridge_exit_policy,
                            terminal_quiescence_diagnostic=args.terminal_quiescence_diagnostic,
                            reverse_approach_scheduling_diagnostic=args.reverse_approach_scheduling_diagnostic,
                            qualified_python_success_path=args.qualified_python_success_path,
                            computation_budget_fault_profile=args.computation_budget_fault_profile,
                            selected_sensor_runtime=sensor_before,
                            native_wait_binding=native_wait_binding,
                            controller_clock_diagnostic=clock_record,
                            bounded_hand_installed_inputs=hand_inputs,
                            sdk_render_worker_profile=args.sdk_render_worker_profile,
                            owned_attachment_calibration_policy=args.owned_attachment_calibration_policy,
                            payload_settling_policy=args.payload_settling_policy,
                            ompl_pre_place_diagnostic=args.ompl_pre_place_diagnostic,
                            loaded_placement_margin_policy=args.loaded_placement_margin_policy,
                            direct_place_diagnostic=args.direct_place_diagnostic,
                            settling_disturbance_profile=args.settling_disturbance_profile,
                            placement_goal_xy=args.placement_goal_xy,
                            open_reverse_branch_policy=args.open_reverse_branch_policy,
                            loaded_reverse_branch_policy=args.loaded_reverse_branch_policy,
                            use_nominal_placement_ik_seed=args.use_nominal_placement_ik_seed,
                            use_pre_place_first_ik_seed=args.use_pre_place_first_ik_seed,
                            constrain_loaded_transfer_orientation=args.constrain_loaded_transfer_orientation,
                            loaded_transfer_tilt_profile=args.loaded_transfer_tilt_profile,
                            private_sparse_transfer_response=args.private_sparse_transfer_response,
                            private_corridor_sampling=args.private_corridor_sampling,
                            private_bounded_joint_search=args.private_bounded_joint_search,
                            private_bounded_joint_clearance_screen=args.private_bounded_joint_clearance_screen,
                            private_nominal_timing_retry=args.private_nominal_timing_retry,
                            post_lift_refresh_policy=args.post_lift_refresh_policy,upright_grasp_policy=args.upright_grasp_policy,
                            endpoint_survey_policy=args.endpoint_survey_policy,
                            upright_ik_prior_json=json.dumps(upright_ik_prior,sort_keys=True,separators=(',',':'),allow_nan=False) if upright_ik_prior else '',
                            grip_compare_ik_prior_json=json.dumps(grip_compare_ik_prior,sort_keys=True,separators=(',',':'),allow_nan=False) if grip_compare_ik_prior else '',
                            grip_compare_seed_only=args.grip_compare_seed_only,
                            enable_scene_ranked_pregrasp=args.enable_scene_ranked_pregrasp,
                            grip_compare_prefix_json=json.dumps(grip_compare_prefix,sort_keys=True,separators=(',',':'),allow_nan=False) if grip_compare_prefix else '')
    statuses = [status for line in (out / 'trial_001.log').read_text().splitlines()
                if (status := physics.parse_pipeline_status(line)) is not None]
    terminal = next((status for status in reversed(statuses) if status.get('final_state') in ('SUCCESS', 'FAILED')), {})
    errors = python_readback_errors(terminal)
    planning_timing=None
    if args.payload_contact_policy!='legacy':
        from panda_manipulation.shared_arm_timing import ompl_response_timing_readback
        planning_timing=ompl_response_timing_readback((out/'trial_001.log').read_text())
        errors.extend(planning_timing['errors'])
    if terminal.get('upright_ik_prior')!=upright_ik_prior:errors.append('requested/effective IK prior differs')
    if terminal.get('grip_compare_seed_only',False) is not args.grip_compare_seed_only:
        errors.append('fixed seed candidate policy differs from the requested diagnostic')
    if terminal.get('enable_scene_ranked_pregrasp',False) is not args.enable_scene_ranked_pregrasp:
        errors.append('scene ranking policy differs from the requested diagnostic')
    if terminal.get('grip_compare_ik_prior')!=grip_compare_ik_prior:
        errors.append('requested/effective grip comparison seed differs')
    if terminal.get('grip_compare_prefix')!=grip_compare_prefix:
        errors.append('requested/effective common transfer prefix differs')
    from panda_manipulation.grip_compare_prior import readback_errors as grip_prior_errors
    errors.extend(grip_prior_errors(terminal))
    from panda_manipulation.grasp_ik_prior import readback_errors as ik_prior_errors
    errors.extend(ik_prior_errors(terminal))
    from panda_manipulation.open_reverse_branch import readback_errors as reverse_seed_errors
    if terminal.get('open_reverse_branch_policy','none')!=args.open_reverse_branch_policy:
        errors.append('requested/effective planned-open reverse policy differs')
    errors.extend(reverse_seed_errors(terminal))
    if placement_goal is not None:
        from panda_manipulation.object_placement_goal import readback_errors as placement_errors
        errors.extend(placement_errors('python',placement_goal,terminal,row))
    from panda_manipulation.loaded_placement_margin import readback_errors as margin_errors
    if terminal.get('loaded_placement_margin_policy','none')!=args.loaded_placement_margin_policy:
        errors.append('requested/effective loaded placement margin policy differs')
    errors.extend(margin_errors(terminal))
    from panda_manipulation.private_loaded_reverse import readback_errors as loaded_reverse_errors
    if terminal.get('loaded_reverse_branch_policy','none')!=args.loaded_reverse_branch_policy:
        errors.append('requested/effective private loaded reverse policy differs')
    if terminal.get('use_nominal_placement_ik_seed',False)!=args.use_nominal_placement_ik_seed:
        errors.append('requested/effective nominal placement IK seed differs')
    if terminal.get('use_pre_place_first_ik_seed',False)!=args.use_pre_place_first_ik_seed:
        errors.append('requested/effective pre-place-first IK seed differs')
    if terminal.get('constrain_loaded_transfer_orientation',False)!=args.constrain_loaded_transfer_orientation:
        errors.append('requested/effective loaded transfer orientation differs')
    if terminal.get('loaded_transfer_tilt_profile','nominal')!=args.loaded_transfer_tilt_profile:
        errors.append('actual loaded transfer tilt profile differs')
    if terminal.get('loaded_start_alignment_policy','none')!=args.loaded_start_alignment_policy:
        errors.append('actual loaded start alignment policy differs')
    if terminal.get('loaded_hold_probe_policy','none')!=args.loaded_hold_probe_policy:
        errors.append('actual loaded hold probe policy differs')
    if terminal.get('loaded_transfer_pose_clock','receipt')!=args.loaded_transfer_pose_clock:
        errors.append('actual loaded transfer pose clock differs')
    if terminal.get('finger_contact_profile','stock')!=args.finger_contact_profile:
        errors.append('actual finger contact profile differs')
    if terminal.get('enable_flat_transfer_duration_screen',False) is not args.enable_flat_transfer_duration_screen:
        errors.append('actual duration screen option differs')
    if terminal.get('enable_flat_transfer_time_stretch',False) is not args.enable_flat_transfer_time_stretch:
        errors.append('actual transfer time stretch option differs')
    if terminal.get('enable_projection_replan',False) is not args.enable_projection_replan:
        errors.append('requested projection retry profile differs')
    if terminal.get('enable_acceleration_repair',False) is not args.enable_acceleration_repair:
        errors.append('requested derivative repair profile differs')
    if terminal.get('enable_first_pass_reference',False) is not args.enable_first_pass_reference:
        errors.append('requested first-pass reference profile differs')
    if terminal.get('select_projection_reference',False) is not args.select_projection_reference:
        errors.append('requested geometry-selected reference profile differs')
    if terminal.get('enable_flat_transfer_spline_projection',False) is not args.enable_flat_transfer_spline_projection:
        errors.append('actual transfer spline projection option differs')
    from panda_manipulation.loaded_transfer_hint import readback_errors as hint_errors
    errors.extend(hint_errors(terminal,geometric_hint,args.transfer_geometric_hint_sha256))
    if terminal.get('enable_geometric_hint_lift_screen',False) is not args.enable_geometric_hint_lift_screen:
        errors.append('actual geometric hint lift screen option differs')
    if args.enable_geometric_hint_lift_screen:
        from panda_manipulation.carry_prefix_lift_branch import readback_errors as hint_lift_errors
        errors.extend(hint_lift_errors(terminal,geometric_hint))
    from panda_manipulation.velocity_limited_descent import readback_errors as descent_errors
    errors.extend(descent_errors(terminal,args.enable_velocity_limited_descent,
        continuous=args.enable_continuous_loaded_descent))
    from panda_manipulation.transfer_dispatch_guard import readback_errors as transfer_guard_errors
    errors.extend(transfer_guard_errors(terminal,args.enable_transfer_duration_guard))
    from panda_manipulation.grasp_standoff import readback_errors as standoff_errors
    errors.extend(standoff_errors(terminal,args.enable_tilted_grasp_standoff))
    if terminal.get('center_pad_case','none')!=args.center_pad_case:errors.append('pad comparison case differs')
    if (terminal.get('stopped_prefix_sha256') or None)!=args.stopped_prefix_sha256:errors.append('stopped-prefix scope differs')
    from panda_manipulation.neutral_pre_place import readback_errors as neutral_errors
    errors.extend(neutral_errors(terminal,args.enable_neutral_pre_place))
    from panda_manipulation.ordered_lazy_pregrasp import readback_errors as lazy_errors
    errors.extend(lazy_errors(terminal,args.enable_lazy_pregrasp))
    from panda_manipulation.calibrated_suffix import readback_errors as calibrated_errors
    errors.extend(calibrated_errors(terminal,args.enable_calibrated_suffix))
    from panda_manipulation.low_attitude_transfer import readback_errors as attitude_errors
    errors.extend(attitude_errors(terminal,args.enable_low_attitude_transfer))
    if terminal.get('enable_reachable_pre_place',False)!=args.enable_reachable_pre_place:
        errors.append('requested reachable pre-place profile differs from terminal')
    if terminal.get('enable_release_first_pre_place',False)!=args.enable_release_first_pre_place:
        errors.append('requested release-first pre-place profile differs from terminal')
    frozen_execution=None
    if carry_prefix_fixture is not None:
        from panda_manipulation.carry_prefix_admission import readback_errors as prefix_admission_errors
        errors.extend(prefix_admission_errors(terminal,carry_prefix_fixture,args.carry_prefix_fixture_sha256))
        from panda_manipulation.carry_prefix_lift_branch import readback_errors as prefix_lift_errors
        errors.extend(prefix_lift_errors(terminal,carry_prefix_fixture))
        from panda_manipulation.carry_prefix_join import readback_errors as prefix_join_errors
        errors.extend(prefix_join_errors(terminal,carry_prefix_fixture,args.enable_carry_prefix_join))
        from panda_manipulation.carry_prefix_execution import readback as frozen_readback
        frozen_execution=frozen_readback(terminal,carry_prefix_fixture,args.carry_prefix_execution_role)
        errors.extend(frozen_execution['errors'])
    errors.extend(loaded_reverse_errors(terminal))
    from panda_manipulation.stationary_alignment import readback_errors as stationary_alignment_errors
    errors.extend(stationary_alignment_errors(terminal))
    log_path=out/'trial_001.log'
    launch_text=log_path.read_text() if log_path.is_file() else ''
    orientation_space=None
    if args.constrain_loaded_transfer_orientation:
        from panda_manipulation.loaded_transfer_orientation import state_space_readback
        orientation_space=state_space_readback(launch_text,terminal)
        errors.extend('loaded orientation state space: '+value for value in orientation_space['errors'])
    from panda_manipulation.private_sparse_transfer_response import (
        readback as sparse_readback,corridor_readback,bounded_joint_readback,bounded_clearance_readback,bounded_portfolio_readback)
    sparse_response=sparse_readback(launch_text,terminal,
                                    requested=args.private_sparse_transfer_response,
                                    timing_retry_requested=args.private_nominal_timing_retry)
    errors.extend('private sparse response: '+value for value in sparse_response['errors'])
    corridor_sampling=corridor_readback(launch_text,sparse_response,requested=args.private_corridor_sampling)
    errors.extend('private corridor sampling: '+value for value in corridor_sampling['errors'])
    bounded_joint=bounded_joint_readback(launch_text,sparse_response,requested=args.private_bounded_joint_search,
        clearance_screen=args.private_bounded_joint_clearance_screen)
    errors.extend('private bounded joint search: '+value for value in bounded_joint['errors'])
    bounded_clearance=bounded_clearance_readback(launch_text,sparse_response,requested=args.private_bounded_joint_clearance_screen)
    errors.extend('private bounded clearance search: '+value for value in bounded_clearance['errors'])
    bounded_portfolio=bounded_portfolio_readback(launch_text,sparse_response,requested=args.private_bounded_joint_clearance_screen)
    errors.extend('private bounded route portfolio: '+value for value in bounded_portfolio['errors'])
    if terminal.get('post_lift_refresh_policy','none')!=args.post_lift_refresh_policy:
        errors.append('requested/effective post-lift refresh policy differs')
    if terminal.get('upright_grasp_policy','none')!=args.upright_grasp_policy:
        errors.append('requested/effective upright grasp policy differs')
    if terminal.get('endpoint_survey_policy','none')!=args.endpoint_survey_policy:
        errors.append('requested/effective endpoint survey policy differs')
    if args.endpoint_survey_policy!='none':
        from panda_manipulation.endpoint_survey import readback_errors as survey_errors
        errors.extend(survey_errors(terminal))
    route_report=ompl_pre_place_readback(terminal) if args.ompl_pre_place_diagnostic and args.loaded_reverse_branch_policy=='none' else None
    if route_report is not None:errors.extend(route_report['errors'])
    direct_report = None
    if args.direct_place_diagnostic:
        from panda_manipulation.placement_fallback import direct_retreat_readback
        direct_report = direct_retreat_readback(terminal, require_goal_records=True)
        errors.extend(direct_report['errors'])
    if args.payload_settling_policy!='none':
        from panda_manipulation.payload_settling import readback_errors as settling_errors
        if terminal.get('payload_settling_policy')!=args.payload_settling_policy:
            errors.append('requested/effective payload settling policy differs')
        errors.extend(settling_errors(terminal))
    if args.owned_attachment_calibration_policy!='auto' and terminal.get('owned_attachment_calibration_policy')!=args.owned_attachment_calibration_policy:
        errors.append('actual owned attachment pose policy differs from explicit request')
    if (args.owned_attachment_calibration_policy=='auto' and args.payload_contact_policy!= 'legacy'
            and terminal.get('owned_attachment_calibration_policy')!='python_owned_attachment_calibration_v1'):
        errors.append('automatic attachment calibration no longer uses the original translation policy')
    if args.command_clearance_policy!='none':
        from panda_manipulation.command_clearance import readback_errors
        if terminal.get('command_clearance_policy')!=args.command_clearance_policy:errors.append('actual command distance policy missing')
        errors.extend(readback_errors(terminal))
    if args.arm_action_deadline_policy!='none':
        from panda_manipulation.arm_action_deadlines import readback_errors
        if terminal.get('arm_action_deadline_policy')!=args.arm_action_deadline_policy:
            errors.append('actual owned arm action deadline policy missing')
        errors.extend(readback_errors(terminal))
    if args.loaded_transfer_watch_policy!='none':
        from panda_manipulation.loaded_transfer_watch import readback_errors as watch_errors
        if terminal.get('loaded_transfer_watch_policy')!=args.loaded_transfer_watch_policy:
            errors.append('actual loaded transfer watch policy missing')
        errors.extend(watch_errors(terminal))
    if args.numeric_limits_policy!='none':
        from panda_manipulation.shared_numeric_limits import readback_errors
        errors.extend(readback_errors(terminal,config))
    if args.pregrasp_probe_policy!='none':
        from panda_manipulation.shared_numeric_limits import pregrasp_readback_errors
        errors.extend(pregrasp_readback_errors(terminal,args.pregrasp_probe_policy))
    if args.computation_budget_policy!='none':
        from panda_manipulation.computation_budget import result_readback_errors
        if terminal.get('computation_budget_policy')!=args.computation_budget_policy:errors.append('actual computation budget policy missing')
        errors.extend(result_readback_errors(terminal))
    if args.computation_budget_fault_profile!='none':
        from panda_manipulation.computation_budget_fault import report_errors
        fault=row.get('computation_budget_fault_stop')
        errors.extend(report_errors(fault))
    if args.grasp_selection_policy!='none':
        from panda_manipulation.grasp_selection_bias import python_readback_errors as selection_errors
        errors.extend(selection_errors(terminal,args.grasp_selection_policy))
    if args.arm_timing_policy!='none':
        from panda_manipulation.shared_arm_timing import python_readback_errors as timing_errors
        errors.extend(timing_errors(terminal))
    if args.start_scene_admission_policy != 'none':
        from panda_manipulation.start_scene_admission import replay_readback
        try:
            if terminal['start_scene_admission_policy'] != args.start_scene_admission_policy:
                raise ValueError('initial admission policy differs')
            replay_readback(terminal['start_scene_admission'])
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            errors.append('initial admission: '+str(error))
    if terminal.get('task_geometry_policy', 'legacy') != args.task_geometry_policy:
        errors.append('Python nominal geometry configuration differs from runtime')
    if args.task_geometry_policy != 'legacy':
        from panda_manipulation.shared_nominal_geometry import python_readback_errors as geometry_errors
        errors.extend(geometry_errors(terminal))
    if controlled_snapshot is not None:
        from panda_manipulation.controlled_target_snapshot import python_readback_errors as input_errors
        errors.extend(input_errors(terminal,controlled_snapshot))
    prediction_after = None
    if prediction_before is not None:
        prediction_after = read_build_profile(target_names=('payload_prediction_server',))
        if prediction_before != prediction_after:
            errors.append('private prediction compiler/object/installed binary profile changed during capture')
    if terminal.get('gripper_execution_policy', 'legacy') != args.gripper_execution_policy:
        errors.append('Python hand execution configuration differs from runtime')
    if args.gripper_execution_policy=='shared_hand_effort_execution_v2':
        if (terminal.get('hand_effort_runtime') or {}).get('release_waveform','linear')!=args.hand_release_waveform:
            errors.append('effective Python release waveform differs')
        from panda_manipulation.hand_effort_readback import python_readback_errors as effort_errors
        errors.extend(effort_errors(terminal))
    else:errors.extend(execution_readback_errors(terminal))
    if terminal.get('payload_contact_policy', 'legacy') != args.payload_contact_policy:
        errors.append('Python payload contact configuration differs from runtime')
    if terminal.get('home_scene_ack_policy', 'none') != config.get('home_scene_ack_policy', 'none'):
        errors.append('Home scene readiness configuration differs from runtime')
    if terminal.get('payload_recovery_policy', 'none') != args.payload_recovery_policy:
        errors.append('Python payload recovery configuration differs from runtime')
    if terminal.get('recovery_preclose_approach_policy', 'none') != config['recovery_preclose_approach_policy']:
        errors.append('Python recovery preclose configuration differs from runtime')
    if args.recovery_probe_disturbance:
        lines = (out/'trial_001.log').read_text().splitlines()
        fault_report = recovery_disturbance_report(lines, terminal, args.recovery_disturbance_profile)
        errors.extend(recovery_disturbance_errors(lines, terminal, args.recovery_disturbance_profile))
    settling_fault_report=None
    if args.settling_disturbance_profile!='none':
        from panda_manipulation.settling_disturbance import report,report_errors
        settling_fault_report=report((out/'trial_001.log').read_text().splitlines(),terminal,args.settling_disturbance_profile)
        errors.extend(report_errors(settling_fault_report))
    if args.payload_contact_policy != 'legacy':
        errors.extend(source_errors(terminal))
        errors.extend(contact_errors(terminal))
        errors.extend(preclose_errors(terminal))
    if args.observe_attachment_readback:
        audit = row.get('attachment_readback')
        if not isinstance(audit, dict) or audit.get('final_state') != 'SUCCESS':
            errors.append('independent attachment readback did not pass')
    if args.observe_home_feedback:
        audit = row.get('home_feedback')
        if not isinstance(audit, dict) or audit.get('final_state') != 'SUCCESS':
            errors.append('independent post-terminal home feedback did not pass')
    strict_verified = bool(args.require_clean_shutdown and row.get('lifecycle', {}).get('strict_shutdown_verified'))
    if args.require_clean_shutdown and not strict_verified:
        errors.append('complete launch shutdown health was not verified')
    if args.qualified_python_success_path is not None:
        from python_execution_lifecycle import verify_qualified_success_path
        try:
            lifecycle = row['lifecycle']
            verify_qualified_success_path(out, config, terminal, row, lifecycle['cleanup'],
                lifecycle['shutdown_health'], (out/'trial_001.log').read_text(), policy=args.qualified_python_success_path)
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
            errors.append('qualified Python success path: ' + str(error))
    if args.enable_held_dispatch:
        from panda_manipulation.held_dispatch import readback_errors as held_dispatch_errors
        if terminal.get('enable_held_dispatch') is not True:
            errors.append('held dispatch profile absent from executed task')
        else:
            errors.extend(held_dispatch_errors(terminal))
        if terminal.get('compact_held_read',False) is not args.compact_held_read:
            errors.append('held read encoding differs from declared launch')
        if terminal.get('batched_held_tail',False) is not args.batched_held_tail:
            errors.append('held tail transport differs from declared launch')
        if terminal.get('slow_checked_carry',False) is not args.slow_checked_carry:
            errors.append('checked carry rate differs from declared launch')
        if terminal.get('fixed_lift_time_profile','off')!=args.fixed_lift_time_profile:
            errors.append('fixed lift time profile differs from declared launch')
        if terminal.get('fixed_pad_diagnostic',False) is not args.fixed_pad_diagnostic:
            errors.append('fixed pad scope differs from declared launch')
        if terminal.get('held_gc_boundary',False) is not args.held_gc_boundary:
            errors.append('held GC boundary differs from declared launch')
    if row['final_state'] != 'SUCCESS' or terminal.get('final_state') != 'SUCCESS':
        errors.append(row.get('reason', 'complete physical pipeline did not pass'))
    bridge_observed=None
    if args.separate_rgbd_bridge:
        from panda_manipulation.rgbd_bridge_partition import verify_log
        try:
            bridge_observed=verify_log((out/'trial_001.log').read_text().splitlines(),config['rgbd_bridge_partition'])
        except (OSError,ValueError,TypeError,KeyError) as error:
            errors.append('RGB-D bridge partition: '+str(error))
    result = dict(final_state='FAILED' if errors else 'SUCCESS', errors=errors,
                  physical_row=row, pipeline_result=terminal, paired_comparison_completed=False,
                  strict_shutdown_verified=strict_verified)
    if args.separate_rgbd_bridge:result['observed_rgbd_bridge_partition']=bridge_observed
    if frozen_execution is not None:result['frozen_carry_execution']=frozen_execution
    if planning_timing is not None:result['planning_response_timing']=planning_timing
    if orientation_space is not None:result['orientation_state_space']=orientation_space
    if args.private_sparse_transfer_response or sparse_response['errors']:
        result['private_sparse_transfer_routing']=sparse_response
    if args.private_corridor_sampling or corridor_sampling['errors']:
        result['private_corridor_sampling']=corridor_sampling
    if args.private_bounded_joint_search or bounded_joint['errors']:
        result['private_bounded_joint_search']=bounded_joint
    if args.private_bounded_joint_clearance_screen or bounded_clearance['errors']:
        result['private_bounded_joint_clearance_screen']=bounded_clearance
    if args.private_bounded_joint_clearance_screen or bounded_portfolio['errors']:
        result['private_bounded_joint_portfolio']=bounded_portfolio
    if route_report is not None:result['ompl_pre_place_diagnostic']=route_report
    if direct_report is not None:result['direct_place_diagnostic']=direct_report
    if settling_fault_report is not None:result['settling_disturbance']=settling_fault_report
    result['debugger_observer_interference']=args.debug_gazebo or args.attach_gazebo_on_shutdown or attach_control_bridge
    if ordered_control_bridge:result['ordered_bridge_exit_diagnostic']=True
    if native_wait_binding is not None:
        result['native_sensor_wait_binding'] = native_wait_binding
    if sensor_before is not None:
        sensor_report=row.get('selected_sensor_runtime')
        result['selected_sensor_runtime']=sensor_report
        if not isinstance(sensor_report,dict) or not sensor_report.get('verified'):
            errors.append('selected sensor runtime observation failed: '+str(sensor_report))
            result['final_state']='FAILED'
    if args.observe_physical_trace:
        from panda_manipulation.physical_pose_trace import trace_file_errors
        errors.extend(trace_file_errors(out/'validator_physical_pose_trace.json'))
        result['final_state']='FAILED' if errors else 'SUCCESS'
    if args.observe_transfer_rotation:
        from panda_manipulation.payload_rotation import rotation_file_errors
        summaries=list(out.glob('trial_001_telemetry_*/summary.json'))
        if len(summaries)!=1:
            errors.append('payload rotation telemetry output is missing or ambiguous')
        else:
            errors.extend(rotation_file_errors(summaries[0].with_name('samples.csv'),summaries[0]))
        result['final_state']='FAILED' if errors else 'SUCCESS'
    if args.observe_carry_contacts:
        result['carry_contact_observer']=carry_contact_report(out,terminal)
    if args.recovery_probe_disturbance:
        result['physical_disturbance_report'] = fault_report
    if prediction_before is not None:
        result['prediction_build_profile_after'] = prediction_after
        result['prediction_build_profile_unchanged'] = prediction_before == prediction_after
    if execution_before is not None:
        execution_after = execution_files(ROOT)
        result['owned_execution_files_after'] = execution_after
        result['owned_execution_files_unchanged'] = execution_after == execution_before
        if execution_after != execution_before:
            errors.append('owned execution runtime files changed during capture')
            result['final_state'] = 'FAILED'
    if args.verify_workcell_fk:
        if args.online_outside_connection:
            from panda_manipulation.outside_route import readback_errors as connected_errors
            from panda_manipulation.joint_refusal import readback_errors as joint_refusal_errors
            failures=connected_errors(terminal,out/'outside_timing')
            failures+=joint_refusal_errors(terminal)
            if terminal.get('use_scene_origin',False)!=args.use_scene_origin:failures.append('scene origin policy differs from task')
            if terminal.get('fresh_handoff_entry',False)!=args.fresh_handoff_entry:failures.append('fresh handoff policy differs from task')
            if terminal.get('bound_transfer_derivatives',False)!=args.bound_transfer_derivatives:
                failures.append('requested boundary envelope differs from task')
            if terminal.get('require_scene_handoff',False)!=args.require_scene_handoff:
                failures.append('requested scene handoff differs from task')
            if terminal.get('settled_transfer_handoff',False)!=args.settled_transfer_handoff:
                failures.append('requested stationary handoff differs from task')
            if terminal.get('stock_pitch_compensation',False)!=args.stock_pitch_compensation:
                failures.append('requested stock pitch differs from task')
            if terminal.get('outside_release_midpoints',False)!=args.outside_release_midpoints:
                failures.append('requested Python release grid differs from task')
            if failures:errors.extend(failures);result['final_state']='FAILED'
        if args.outside_branch_proposals:
            from panda_manipulation.outside_grasp import upright_readback_errors
            upright_errors=upright_readback_errors(terminal)
            if upright_errors:
                errors.extend(upright_errors)
                result['final_state']='FAILED'
        from panda_manipulation.admission_model import verify_terminal
        try:result['fk_replay']=verify_terminal(terminal,out/'world.sdf',args.finger_contact_profile)
        except (ValueError,TypeError,KeyError,ImportError,RuntimeError) as exc:
            errors.append('FK admission: '+str(exc));result['final_state']='FAILED'
    write('result.json', result)
    print(json.dumps({key: value for key, value in result.items() if key != 'pipeline_result'}))
    return 1 if errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
