"""Run isolated Gazebo pick trials and write physical-validation reports."""

from __future__ import annotations

import argparse
from contextlib import ExitStack
import hashlib
import json
import math
import os
import random
import selectors
import shutil
import signal
import shlex
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = REPO_ROOT / "src" / "panda_manipulation"
CPP_PACKAGE_ROOT = REPO_ROOT / "src" / "panda_manipulation_cpp"
SENSOR_PACKAGE_ROOT = REPO_ROOT / "src" / "panda_gazebo_sensors"
PACKAGE_ROOTS = (PACKAGE_ROOT, CPP_PACKAGE_ROOT, SENSOR_PACKAGE_ROOT)
DEFAULT_WORLD_PATH = PACKAGE_ROOT / "worlds" / "panda_table.sdf"
sys.path.insert(0, str(PACKAGE_ROOT))

from panda_manipulation.physics_benchmark import (  # noqa: E402
    CHALLENGE_SCENARIOS,
    ChallengeScenario,
    pipeline_process_exit_reason,
    read_report_rows,
    reclassify_infrastructure_failures,
    validation_to_row,
    write_reports,
    write_svg_report,
    write_trial_world,
)


PLANNER_SUITE = [
    "RRTConnectkConfigDefault",
    "PRMkConfigDefault",
    "RRTstarkConfigDefault",
]


def gazebo_diagnostic_command(command,enabled,attach=False):
    if enabled and attach:raise ValueError('choose one Gazebo debugger mode')
    if attach:
        if command[:2]!=['ros2','launch']:raise ValueError('owned attach prefix requires ROS launch')
        wrapper=REPO_ROOT/'scripts/diagnostics/allow_owned_gazebo_attach.py'
        return command[:2]+['--launch-prefix',shlex.quote(sys.executable)+' '+shlex.quote(str(wrapper))+
            ' --owner-pid '+str(os.getpid())+' --','--launch-prefix-filter','^gzserver$']+command[2:]
    if not enabled:return list(command)
    from run_mtc_gazebo_smoke import debugger_profile
    script=debugger_profile('gazebo')[2]
    if command[:2]!=['ros2','launch'] or not script.is_file() or shutil.which('gdb') is None:
        raise ValueError('Gazebo diagnostic needs ROS launch, pinned script and installed GDB')
    return command[:2]+['--launch-prefix','gdb --batch --return-child-result -x '+shlex.quote(str(script))+' --args',
        '--launch-prefix-filter','^gzserver$']+command[2:]


def gazebo_worker_command(command,profile):
    if profile=='stock':return command
    if (profile!='llvmpipe_workers_8' or command[:2]!=['ros2','launch']
            or '--launch-prefix' in command or '--launch-prefix-filter' in command
            or any(arg.startswith('sdk_render_worker_profile:=') for arg in command)):
        raise ValueError('software raster worker probe requires its own native SDK launch setting')
    return command+['sdk_render_worker_profile:=llvmpipe_workers_8']


def control_bridge_witness_command(command):
    if command[:2]!=['ros2','launch'] or '--launch-prefix' in command or shutil.which('gdb') is None:
        raise ValueError('control bridge witness needs a local GDB and no other launch debugger')
    wrapper=REPO_ROOT/'scripts/diagnostics/allow_owned_gazebo_attach.py'
    prefix=(shlex.quote(sys.executable)+' '+shlex.quote(str(wrapper))+
            ' --owner-pid '+str(os.getpid())+' --role control_bridge --')
    return command[:2]+['--launch-prefix',prefix,'--launch-prefix-filter','^parameter_bridge$']+command[2:]


def isolated_trial_environment(
    trial: int,
    process_id: Optional[int] = None,
) -> Dict[str, str]:
    """Isolate repeated ROS and Gazebo launches from stale discovery state."""
    environment = os.environ.copy()
    try:
        base_domain_id = int(environment.get("ROS_DOMAIN_ID", "0") or 0)
    except ValueError:
        base_domain_id = 0
    owner_pid = os.getpid() if process_id is None else process_id
    environment["ROS_DOMAIN_ID"] = str(
        (base_domain_id + owner_pid + trial) % 101
    )
    environment["GZ_PARTITION"] = f"panda_benchmark_{owner_pid}_{trial}"
    return environment


def stop_process_group(process: subprocess.Popen[str]) -> None:
    if process.poll() is not None:
        return
    for sig, wait_s in ((signal.SIGINT, 15), (signal.SIGTERM, 5)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=wait_s)
            return
        except (ProcessLookupError, subprocess.TimeoutExpired):
            continue
    os.killpg(process.pid, signal.SIGKILL)
    process.wait(timeout=5)


def stop_gazebo_world(world_path: Optional[Path]) -> None:
    """Stop a detached gz server that still owns this trial's world file."""
    if world_path is None:
        return
    world_signature = str(world_path.resolve())
    listing = subprocess.run(
        ["ps", "-eo", "pid=,args="],
        check=False,
        capture_output=True,
        text=True,
    ).stdout
    pids = []
    for line in listing.splitlines():
        stripped = line.strip()
        if not stripped:
            continue
        pid_text, _, command = stripped.partition(" ")
        if (
            world_signature in command
            and ("gz sim" in command or "ruby " in command)
        ):
            try:
                pids.append(int(pid_text))
            except ValueError:
                continue
    if not pids:
        return
    for sig, wait_s in ((signal.SIGTERM, 2.0), (signal.SIGKILL, 0.0)):
        for pid in pids:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        if wait_s:
            time.sleep(wait_s)


def parse_validation(line: str) -> Optional[Dict[str, Any]]:
    if "gazebo_pick_validator" not in line or "pipeline_state" not in line:
        return None
    json_start = line.find("{")
    if json_start < 0:
        return None
    try:
        payload = json.loads(line[json_start:])
    except json.JSONDecodeError:
        return None
    return payload if "lift_delta_m" in payload else None


def parse_pipeline_status(line: str) -> Optional[Dict[str, Any]]:
    if "gazebo_pick_pipeline" not in line or "final_state" not in line:
        return None
    json_start = line.find("{")
    if json_start < 0:
        return None
    try:
        payload = json.loads(line[json_start:])
    except json.JSONDecodeError:
        return None
    return payload if "final_state" in payload else None


def parse_attachment_readback(line: str) -> Optional[Dict[str, Any]]:
    if "attachment_readback_observer" not in line or "Attachment readback: " not in line:
        return None
    try:
        result = json.loads(line.split("Attachment readback: ", 1)[1])
    except json.JSONDecodeError:
        return None
    return result if isinstance(result, dict) and result.get("audit") == "execution_attachment_readback" else None


def parse_home_feedback(line: str) -> Optional[Dict[str, Any]]:
    if "home_feedback_observer" not in line or "Home feedback: " not in line:
        return None
    try:
        result = json.loads(line.split("Home feedback: ", 1)[1])
    except json.JSONDecodeError:
        return None
    return result if isinstance(result, dict) and result.get("audit") == "independent_post_terminal_home" else None


def parse_budget_fault_stop(line):
    if 'computation_budget_fault_observer' not in line or 'Budget refusal feedback: ' not in line:return None
    try:value=json.loads(line.split('Budget refusal feedback: ',1)[1])
    except json.JSONDecodeError:return None
    return value if isinstance(value,dict) and value.get('audit')=='independent_pre_command_budget_refusal' else None


def parse_arm_stop(line):
    if 'arm_stop_feedback_observer' not in line or 'Arm stop feedback: ' not in line:return None
    try:value=json.loads(line.split('Arm stop feedback: ',1)[1])
    except json.JSONDecodeError:return None
    return value if isinstance(value,dict) and value.get('audit')=='independent_arm_cancel_stationarity' else None


def parse_pipeline_activity(line: str) -> Optional[str]:
    """Use task-owned planning/execution logs, not stale startup verdicts."""
    _, separator, message = line.partition("[gazebo_pick_pipeline]: ")
    if not separator or not message.startswith(("Planning ", "Executing ")):
        return None
    return message.strip()


def trial_timeout_reason(
    timeout_s: float,
    pipeline_status: Optional[Dict[str, Any]],
    activity: Optional[str],
) -> str:
    prefix = f"trial timed out after {timeout_s:.0f}s"
    status = pipeline_status or {}
    state = status.get("final_state")
    if state in ("SUCCESS", "FAILED"):
        detail = status.get("failure_reason")
        reason = f"{prefix}; pipeline reported {state}; physical validation missing"
        return f"{reason}: {detail}" if detail else reason
    if activity:
        return f"{prefix}; last task activity: {activity}"
    waiting_reason = str(status.get("failure_reason") or "")
    if (
        ("controller action" in waiting_reason or "gripper action" in waiting_reason)
        and "not available" in waiting_reason
    ):
        return f"infrastructure startup timeout: {waiting_reason}"
    if waiting_reason:
        return f"{prefix}; last pipeline state: {waiting_reason}"
    return prefix


def parse_perception_validation(line: str) -> Optional[Dict[str, Any]]:
    if "perception_validator" not in line or "mean_error_m" not in line:
        return None
    json_start = line.find("{")
    if json_start < 0:
        return None
    try:
        payload = json.loads(line[json_start:])
    except json.JSONDecodeError:
        return None
    return payload if "samples" in payload else None


def merge_perception_validation(
    physical_validation: Dict[str, Any],
    perception_validation: Optional[Dict[str, Any]],
    perception_mode: str,
) -> Dict[str, Any]:
    merged = dict(physical_validation)
    merged["perception_mode"] = perception_mode
    if perception_mode not in ("aruco", "rgbd"):
        return merged
    if perception_validation is None:
        merged["perception_validation_state"] = "NOT_RECEIVED"
        if merged.get("final_state") == "SUCCESS":
            merged.update(
                {
                    "final_state": "FAILED",
                    "reason": "perception validation result was not received",
                }
            )
        return merged
    merged.update(
        {
            "perception_validation_state": perception_validation.get(
                "final_state"
            ),
            "perception_samples": perception_validation.get("samples"),
            "perception_mean_error_m": perception_validation.get(
                "mean_error_m"
            ),
            "perception_max_error_m": perception_validation.get(
                "max_error_m"
            ),
            "perception_std_error_m": perception_validation.get(
                "std_error_m"
            ),
            "perception_mean_x_error_m": perception_validation.get(
                "mean_x_error_m"
            ),
            "perception_mean_y_error_m": perception_validation.get(
                "mean_y_error_m"
            ),
            "perception_mean_z_error_m": perception_validation.get(
                "mean_z_error_m"
            ),
            "perception_first_detection_latency_s": perception_validation.get(
                "first_detection_latency_s"
            ),
            "perception_validation_duration_s": perception_validation.get(
                "validation_duration_s"
            ),
            "perception_detection_rate": perception_validation.get(
                "detection_rate"
            ),
        }
    )
    if perception_validation.get("final_state") != "SUCCESS":
        merged["final_state"] = "FAILED"
        merged["reason"] = (
            "perception validation failed: "
            f"{perception_validation.get('reason') or 'unknown failure'}"
        )
    return merged


def run_trial(
    trial: int,
    timeout_s: float,
    log_dir: Path,
    target_x: float = 0.52,
    target_y: float = 0.0,
    world_path: Optional[Path] = None,
    planner_id: Optional[str] = None,
    scenario: Optional[ChallengeScenario] = None,
    show_rviz: bool = False,
    show_gazebo_gui: bool = False,
    hold_after_result_s: float = 0.0,
    perception_mode: str = "synthetic",
    transfer_diagnostics: bool = False,
    pre_place_height_step: float = 0.0,
    cube_symmetric_placement: bool = False,
    place_endpoint_precheck: bool = False,
    loaded_path_precheck: bool = False,
    grasp_height_offset: Optional[float] = None,
    grasp_pitch_offset_deg: float = 0.0,
    grasp_candidate_prevalidation: bool = False,
    min_obstacle_clearance_m: float = 0.0,
    grasp_candidate_policy: str = 'legacy',
    gripper_command_policy: str = 'legacy',
    diagnose_execution_descent: bool = False,
    observe_attachment_readback: bool = False,
    observe_home_feedback: bool = False,
    require_clean_shutdown: bool = False,
    gripper_execution_policy: str = 'legacy',
    hand_release_waveform: str = 'linear',
    probe_hand_cancellation: bool = False,
    payload_contact_policy: str = 'legacy',
    payload_recovery_policy: str = 'none',
    recovery_probe_disturbance: bool = False,
    recovery_disturbance_profile: str = 'probe_down_3n_short_v1',
    task_geometry_policy: str = 'legacy',
    controlled_target_snapshot_file: str = '',
    start_scene_admission_policy: str = 'none',
    physical_trace_path: str = '',
    transfer_rotation_diagnostics: bool = False,
    grasp_selection_policy: str = 'none',
    arm_timing_policy: str = 'none',
    computation_budget_policy: str = 'none',
    numeric_limits_policy: str = 'none',
    pregrasp_probe_policy: str = 'none',
    arm_action_deadline_policy: str = 'none',
    loaded_transfer_watch_policy: str = 'none',
    observe_carry_contacts: bool = False,
    loaded_start_alignment_policy: str = 'none',
    loaded_hold_probe_policy: str = 'none',
    carry_prefix_fixture_file: str = '',
    carry_prefix_fixture_sha256: str = '',
    enable_carry_prefix_join: bool = False,
    carry_prefix_execution_role: str = 'none',
    loaded_transfer_pose_clock: str = 'receipt',
    finger_contact_profile: str = 'stock',
    enable_flat_transfer_duration_screen: bool = False,
    enable_flat_transfer_time_stretch: bool = False,
    enable_flat_transfer_spline_projection: bool = False,
    enable_projection_replan: bool = False,
    enable_acceleration_repair: bool = False,
    enable_first_pass_reference: bool = False,
    select_projection_reference: bool = False,
    transfer_geometric_hint_file: str = '',
    transfer_geometric_hint_sha256: str = '',
    enable_geometric_hint_lift_screen: bool = False,
    enable_velocity_limited_descent: bool = False,
    enable_continuous_loaded_descent: bool = False,
    enable_transfer_duration_guard: bool = False,
    enable_tilted_grasp_standoff: bool = False,
    center_pad_case: str = 'none',
    stopped_prefix_spec=None,
    enable_neutral_pre_place: bool = False,
    enable_lazy_pregrasp: bool = False,
    enable_calibrated_suffix: bool = False,
    calibrated_bridge_fixture_json: str = '',
    enable_low_attitude_transfer: bool = False,
    enable_reachable_pre_place: bool = False,
    enable_release_first_pre_place: bool = False,
    computation_budget_fault_profile: str = 'none',
    probe_arm_cancellation: bool = False,
    owned_execute_trajectory: bool = False,
    command_clearance_policy: str = 'none',
    debug_gazebo: bool = False,
    attach_gazebo: bool = False,
    selected_sensor_runtime=None,
    native_wait_binding=None,
    controller_clock_diagnostic=None,
    bounded_hand_installed_inputs=None,
    sdk_render_worker_profile='stock',
    owned_attachment_calibration_policy='auto',
    payload_settling_policy='none',
    ompl_pre_place_diagnostic: bool = False,
    loaded_placement_margin_policy: str = 'none',
    direct_place_diagnostic: bool = False,
    settling_disturbance_profile: str = 'none',
    placement_goal_xy=None,
    open_reverse_branch_policy='none',
    loaded_reverse_branch_policy='none',
    use_nominal_placement_ik_seed=False,
    use_pre_place_first_ik_seed=False,
    constrain_loaded_transfer_orientation=False,
    loaded_transfer_tilt_profile='nominal',
    private_sparse_transfer_response=False,
    private_corridor_sampling=False,
    private_bounded_joint_search=False,
    private_bounded_joint_clearance_screen=False,
    private_nominal_timing_retry=False,
    post_lift_refresh_policy='none',
    upright_grasp_policy='none',
    endpoint_survey_policy='none',
    upright_ik_prior_json='',
    grip_compare_ik_prior_json='',
    grip_compare_seed_only: bool = False,
    enable_scene_ranked_pregrasp: bool = False,
    grip_compare_prefix_json='',
    verify_workcell_fk=False,
    outside_branch_proposals=False,
    observe_probe_contacts=False,
    center_stock_pinch=False,
    model_palm_clearance=False,
    online_outside_connection=False,
    outside_shape_timing=False,
    outside_release_midpoints=False,
    stock_pitch_compensation=False,
    settled_transfer_handoff=False,
    require_scene_handoff=False,
    bound_transfer_derivatives=False,
    use_scene_origin=False,
    fresh_handoff_entry=False,
    diagnose_late_held_state=False,
    enable_held_dispatch=False,
    compact_held_read=False,
    batched_held_tail=False,
    slow_checked_carry=False,
    fixed_lift_time_profile='off',
    fixed_pad_scene='',
    stop_pad_urdf_sha256='',
    held_gc_boundary=False,
    separate_rgbd_bridge=False,
    hand_executor_witness=False,
    held_executor_witness=False,
    defer_close_hold_gc=False,
    attach_control_bridge=False,
    ordered_control_bridge=False,
    control_bridge_exit_policy=None,
    terminal_quiescence_diagnostic=False,
    reverse_approach_scheduling_diagnostic=False,
    qualified_python_success_path=None,
) -> Dict[str, Any]:
    from panda_manipulation import qualified_python_success as success_path
    from panda_manipulation.terminal_quiescence import (
        ENV as QUIESCENCE_ENV, POLICY as QUIESCENCE_POLICY, REQUEST_ENV, REQUEST_FILENAME, observers_ready,
    )
    from panda_manipulation.reverse_approach_schedule import (
        ENV as SCHEDULE_ENV, POLICY as SCHEDULE_POLICY, SCENE as SCHEDULE_SCENE,
    )
    registered_success = success_path.require_policy(qualified_python_success_path)
    use_task_quiescence = terminal_quiescence_diagnostic or registered_success is not None
    if registered_success is not None:
        from panda_manipulation.computation_budget import POLICY as BUDGET_POLICY
        from panda_manipulation.grasp_selection_bias import OUTSIDE_SCORE
        from panda_manipulation.rgbd_bridge_partition import ORDERED_SPLIT_EXIT_POLICIES
        if not (fixed_pad_scene and not stop_pad_urdf_sha256 and require_clean_shutdown and owned_execute_trajectory
                and controlled_target_snapshot_file and observe_home_feedback and perception_mode == 'rgbd'
                and enable_held_dispatch and control_bridge_exit_policy in ORDERED_SPLIT_EXIT_POLICIES
                and outside_branch_proposals and grasp_selection_policy == OUTSIDE_SCORE
                and computation_budget_policy == BUDGET_POLICY and loaded_path_precheck
                and open_reverse_branch_policy == 'none' and not enable_lazy_pregrasp
                and not (terminal_quiescence_diagnostic or reverse_approach_scheduling_diagnostic
                         or hand_executor_witness or held_executor_witness or probe_arm_cancellation
                         or probe_hand_cancellation or recovery_probe_disturbance or hold_after_result_s
                         or computation_budget_fault_profile != 'none')):
            raise ValueError('qualified Python success path requires a guarded full pick with independent Home')
    if reverse_approach_scheduling_diagnostic:
        from panda_manipulation.computation_budget import POLICY as BUDGET_POLICY
        from panda_manipulation.grasp_selection_bias import OUTSIDE_SCORE
        from panda_manipulation.rgbd_bridge_partition import ORDERED_RGBD_EXIT
        if not (fixed_pad_scene == SCHEDULE_SCENE and require_clean_shutdown and owned_execute_trajectory
                and controlled_target_snapshot_file and observe_home_feedback and perception_mode == 'rgbd'
                and enable_held_dispatch and control_bridge_exit_policy == ORDERED_RGBD_EXIT
                and outside_branch_proposals and grasp_selection_policy == OUTSIDE_SCORE
                and computation_budget_policy == BUDGET_POLICY and loaded_path_precheck
                and open_reverse_branch_policy == 'none' and not enable_lazy_pregrasp
                and not (terminal_quiescence_diagnostic or hand_executor_witness or held_executor_witness
                         or probe_arm_cancellation or probe_hand_cancellation or recovery_probe_disturbance
                         or computation_budget_fault_profile != 'none')):
            raise ValueError('reverse approach scheduling diagnostic requires the guarded negative-Y .02 task')
    if terminal_quiescence_diagnostic:
        from panda_manipulation.rgbd_bridge_partition import ORDERED_RGBD_EXIT
        if not (fixed_pad_scene and require_clean_shutdown and owned_execute_trajectory and
                controlled_target_snapshot_file and observe_home_feedback and perception_mode == 'rgbd' and
                enable_held_dispatch and control_bridge_exit_policy == ORDERED_RGBD_EXIT and
                not (probe_arm_cancellation or probe_hand_cancellation or hand_executor_witness or
                     held_executor_witness or computation_budget_fault_profile != 'none')):
            raise ValueError('terminal quiescence diagnostic requires a guarded full task with independent Home')
    if control_bridge_exit_policy is not None:
        from panda_manipulation.rgbd_bridge_partition import ORDERED_EXIT_POLICIES
        if (control_bridge_exit_policy not in ORDERED_EXIT_POLICIES or not require_clean_shutdown or not separate_rgbd_bridge
                or not (fixed_pad_scene or stop_pad_urdf_sha256) or attach_control_bridge or ordered_control_bridge
                or debug_gazebo or attach_gazebo or show_gazebo_gui or show_rviz or probe_hand_cancellation):
            raise ValueError('ordered candidate exit requires an uninstrumented flat-pad full task or arm stop')
    if attach_control_bridge and ordered_control_bridge:
        raise ValueError('choose one bridge diagnostic')
    if (attach_control_bridge or ordered_control_bridge) and not (fixed_pad_scene=='fixed.nominal.01' and require_clean_shutdown
            and separate_rgbd_bridge and not debug_gazebo and not attach_gazebo and not show_gazebo_gui
            and not probe_hand_cancellation and not probe_arm_cancellation):
        raise ValueError('bridge teardown witness requires the guarded fixed full task')
    if defer_close_hold_gc and not hand_executor_witness:
        raise ValueError('closed-hold GC deferral is isolated to the hand executor witness')
    if hand_executor_witness and not (fixed_pad_scene=='obstacle.negative_y_barrier.01'
            and enable_held_dispatch and require_clean_shutdown and not probe_arm_cancellation
            and gripper_execution_policy=='shared_hand_effort_execution_v2'):
        raise ValueError('hand executor witness requires the guarded negative-Y full task')
    if held_executor_witness and not (fixed_pad_scene=='obstacle.negative_y_barrier.01'
            and enable_held_dispatch and compact_held_read and batched_held_tail and held_gc_boundary
            and require_clean_shutdown and separate_rgbd_bridge and control_bridge_exit_policy is not None
            and not (hand_executor_witness or probe_arm_cancellation or probe_hand_cancellation
                     or show_gazebo_gui or show_rviz or debug_gazebo or attach_gazebo or attach_control_bridge)):
        raise ValueError('held executor witness requires the guarded negative-Y diagnostic')
    if upright_ik_prior_json:
        from panda_manipulation.grasp_ik_prior import admission_errors as prior_admission,validate as validate_prior
        errors=prior_admission(locals())
        if errors or not require_clean_shutdown or not controlled_target_snapshot_file:
            raise ValueError('IK prior requires guarded controlled capture: '+'; '.join(errors))
        model=REPO_ROOT/'src/panda_manipulation/urdf/panda_balanced.urdf.xacro'
        validate_prior(json.loads(upright_ik_prior_json),model_sha256=hashlib.sha256(model.read_bytes()).hexdigest())
    from panda_manipulation.settling_disturbance import require_profile
    if endpoint_survey_policy!='none':
        from panda_manipulation.endpoint_survey import POLICY as SURVEY_POLICY,WRIST_POLICY,CONSISTENT_POLICY,CONTACT_POLICY
        if endpoint_survey_policy not in (SURVEY_POLICY,WRIST_POLICY,CONSISTENT_POLICY,CONTACT_POLICY) or upright_grasp_policy!='none' or post_lift_refresh_policy!='none':
            raise ValueError('read-only endpoint survey cannot mix upright execution or model refresh policies')
    if upright_grasp_policy!='none':
        from panda_manipulation.upright_grasp import POLICY as UPRIGHT_POLICY,SEED_FIRST_POLICY,YAW90_POLICY
        if not (upright_grasp_policy in (UPRIGHT_POLICY,SEED_FIRST_POLICY,YAW90_POLICY) and loaded_reverse_branch_policy=='private_loaded_reverse_seed_v1'
                and post_lift_refresh_policy=='none'):
            raise ValueError('upright grasp requires isolated private loaded execution without model refresh')
    if post_lift_refresh_policy!='none':
        from panda_manipulation.post_lift_refresh import POLICY as POST_LIFT_POLICY
        if not (post_lift_refresh_policy==POST_LIFT_POLICY
                and (loaded_reverse_branch_policy=='private_loaded_reverse_seed_v1' or enable_calibrated_suffix)
                and payload_settling_policy=='shared_payload_settling_reset_v2'):
            raise ValueError('post-lift refresh requires private loaded placement and reset-v4 settling')
    require_profile(settling_disturbance_profile,payload_settling_policy,
        recovery_probe_disturbance or probe_hand_cancellation or probe_arm_cancellation
        or debug_gazebo or attach_gazebo or computation_budget_fault_profile!='none'
        or direct_place_diagnostic or ompl_pre_place_diagnostic)
    if settling_disturbance_profile!='none' and not (
            perception_mode=='rgbd' and require_clean_shutdown and owned_execute_trajectory and physical_trace_path
            and observe_home_feedback and owned_attachment_calibration_policy=='python_owned_attachment_pose_calibration_v2'):
        raise ValueError('settling disturbance requires guarded controlled physical execution')
    if type(direct_place_diagnostic) is not bool or (direct_place_diagnostic and ompl_pre_place_diagnostic):
        raise ValueError('direct-place diagnostic must be boolean and exclusive with pre-place diagnostic')
    if loaded_placement_margin_policy not in ('none','hand_payload_goal_margin_5mm_v1'):
        raise ValueError('unknown loaded placement margin policy')
    if loaded_placement_margin_policy!='none' and not ompl_pre_place_diagnostic:
        raise ValueError('experimental loaded placement margin requires explicit OMPL diagnostic')
    if type(ompl_pre_place_diagnostic) is not bool:
        raise ValueError('OMPL pre-place diagnostic selection must be boolean')
    if (ompl_pre_place_diagnostic or direct_place_diagnostic) and not (
            perception_mode=='rgbd' and scenario is None and not debug_gazebo and not attach_gazebo
            and owned_attachment_calibration_policy=='python_owned_attachment_pose_calibration_v2'
            and numeric_limits_policy=='shared_planning_numeric_limits_v1'
            and computation_budget_policy=='shared_task_computation_budget_v1'
            and owned_execute_trajectory and observe_home_feedback
            and not recovery_probe_disturbance and computation_budget_fault_profile=='none'
            and not probe_hand_cancellation and not probe_arm_cancellation):
        raise ValueError('OMPL pre-place diagnostic requires controlled full-pose execution without other faults')
    if payload_settling_policy not in ('none','shared_payload_settling_v1','shared_payload_settling_reset_v2'):
        raise ValueError('unknown payload settling policy')
    if payload_settling_policy!='none' and (owned_attachment_calibration_policy!='python_owned_attachment_pose_calibration_v2'
            or computation_budget_policy=='none'):
        raise ValueError('payload settling requires full pose calibration and shared computation budget')
    if owned_attachment_calibration_policy not in ('auto','python_owned_attachment_pose_calibration_v2'):
        raise ValueError('unsupported owned attachment calibration request')
    if owned_attachment_calibration_policy!='auto' and not (
            require_clean_shutdown and payload_contact_policy=='shared_payload_contacts_v1'
            and task_geometry_policy=='shared_nominal_geometry_v1' and controlled_target_snapshot_file
            and start_scene_admission_policy=='shared_start_scene_admission_v1'
            and gripper_execution_policy in ('shared_hand_execution_v1','shared_hand_effort_execution_v2')):
        raise ValueError('full pose calibration requires controlled shared nominal execution')
    if selected_sensor_runtime is not None:
        if not require_clean_shutdown or show_gazebo_gui or debug_gazebo or attach_gazebo:
            raise ValueError('selected sensor observation requires untraced strict native headless capture')
        from panda_manipulation import sensor_runtime
        if sensor_runtime.runtime_file_errors(selected_sensor_runtime):raise ValueError('selected sensor preflight files differ')
    if not math.isfinite(min_obstacle_clearance_m) or min_obstacle_clearance_m < 0.0:
        raise ValueError("minimum obstacle clearance must be finite and nonnegative")
    if (debug_gazebo or attach_gazebo) and (not require_clean_shutdown or show_gazebo_gui):
        raise ValueError('Gazebo shutdown diagnostic requires isolated native headless lifecycle capture')
    if grasp_candidate_policy not in ('legacy', 'shared_palm_v1') or gripper_command_policy not in ('legacy', 'shared_hand_goals_v1'):
        raise ValueError('unsupported shared manipulation policy')
    from panda_manipulation.shared_nominal_geometry import validate_policy as validate_geometry_policy
    validate_geometry_policy(task_geometry_policy)
    if task_geometry_policy != 'legacy' and (grasp_candidate_policy != 'shared_palm_v1'
            or payload_contact_policy != 'shared_payload_contacts_v1'):
        raise ValueError('shared nominal geometry requires guarded shared candidates')
    if grasp_candidate_policy != 'legacy' and (not loaded_path_precheck or grasp_pitch_offset_deg):
        raise ValueError('shared palm candidates require loaded precheck and no extra pitch')
    if gripper_command_policy != 'legacy' and grasp_candidate_policy != 'shared_palm_v1':
        raise ValueError('shared hand goals require shared palm candidates')
    if (gripper_execution_policy not in ('legacy', 'shared_hand_execution_v1','shared_hand_effort_execution_v2') or
            (gripper_execution_policy != 'legacy' and gripper_command_policy != 'shared_hand_goals_v1')):
        raise ValueError('shared hand execution requires the explicit shared goals')
    effective_world_path = (world_path or DEFAULT_WORLD_PATH).resolve()
    if payload_contact_policy not in ('legacy', 'shared_payload_contacts_v1'):
        raise ValueError('unsupported payload contact policy')
    if payload_contact_policy != 'legacy' and (
            gripper_execution_policy not in ('shared_hand_execution_v1','shared_hand_effort_execution_v2') or not require_clean_shutdown
            or not (observe_home_feedback or computation_budget_fault_profile!='none' or probe_arm_cancellation) or observe_attachment_readback or probe_hand_cancellation):
        raise ValueError('shared payload contacts require strict shared execution and their own readback observer')
    if probe_hand_cancellation and gripper_execution_policy != 'shared_hand_execution_v1':
        raise ValueError('cancellation probe requires the shared physical hand mode')
    if probe_arm_cancellation and (arm_action_deadline_policy!='owned_arm_action_deadlines_v1' or probe_hand_cancellation
            or observe_home_feedback or recovery_probe_disturbance or computation_budget_fault_profile!='none'):
        raise ValueError('arm cancellation probe requires owned deadlines, independent stop, and no home/other fault')
    if (payload_recovery_policy not in ('none', 'shared_failed_lift_recovery_v1')
            or payload_recovery_policy != 'none' and payload_contact_policy != 'shared_payload_contacts_v1'
            or recovery_probe_disturbance and payload_recovery_policy == 'none'):
        raise ValueError('failed-lift recovery requires its explicit shared contact protocol')
    from panda_manipulation.shared_recovery import DEFAULT_DISTURBANCE_PROFILE, disturbance_spec
    disturbance_spec(recovery_disturbance_profile)
    if not recovery_probe_disturbance and recovery_disturbance_profile != DEFAULT_DISTURBANCE_PROFILE:
        raise ValueError('a nondefault physical fault profile requires an enabled disturbance')
    trial_environment = isolated_trial_environment(trial)
    trial_environment.pop(QUIESCENCE_ENV, None)
    trial_environment.pop(REQUEST_ENV, None)
    trial_environment.pop(SCHEDULE_ENV, None)
    trial_environment.pop(success_path.ENV, None)
    if use_task_quiescence:
        trial_environment[REQUEST_ENV] = str(log_dir.resolve() / REQUEST_FILENAME)
    if terminal_quiescence_diagnostic:
        trial_environment[QUIESCENCE_ENV] = QUIESCENCE_POLICY
    if reverse_approach_scheduling_diagnostic:
        trial_environment[SCHEDULE_ENV] = SCHEDULE_POLICY
    if registered_success is not None:
        trial_environment[success_path.ENV] = registered_success
    from panda_manipulation.sensor_runtime import WAIT_ENV
    if WAIT_ENV in trial_environment:
        raise ValueError('refusing inherited sensor wait diagnostic binding')
    if native_wait_binding is not None:
        from panda_manipulation.experiment_process import TAG
        from panda_manipulation.sensor_runtime import verify_wait_launch
        if not (selected_sensor_runtime and controller_clock_diagnostic and bounded_hand_installed_inputs
                and perception_mode=='rgbd' and separate_rgbd_bridge and sdk_render_worker_profile=='llvmpipe_workers_8'
                and require_clean_shutdown and not show_gazebo_gui and not show_rviz and controlled_target_snapshot_file
                and enable_held_dispatch and not probe_arm_cancellation):
            raise ValueError('sensor wait observer requires guarded full-load RGB-D capture')
        envelope = json.dumps(native_wait_binding, sort_keys=True)
        observed = verify_wait_launch(effective_world_path, envelope, trial_environment.get(TAG))
        selection = selected_sensor_runtime['selected_sensor']
        if observed['observer']!=selection['library_path'] or observed['observer_sha256']!=selection['sha256']:
            raise ValueError('bound sensor wait observer differs from owned runtime')
        trial_environment[WAIT_ENV] = envelope
    if selected_sensor_runtime is not None:
        trial_environment=sensor_runtime.sensor_environment(trial_environment,selected_sensor_runtime['selected_sensor'])
    if bounded_hand_installed_inputs is not None and controller_clock_diagnostic is None:
        raise ValueError('bounded hand library maps require the frozen controller clock')
    clock_maps = None
    if controller_clock_diagnostic is not None:
        if (selected_sensor_runtime is None or not require_clean_shutdown or debug_gazebo
                or attach_gazebo or show_gazebo_gui or show_rviz or perception_mode != 'rgbd'):
            raise ValueError('controller clock diagnostic requires isolated untraced RGB-D development capture')
        import controller_clock_diagnostic as clock
        def clock_maps(lines):
            observed = clock.observe_maps(controller_clock_diagnostic, lines)
            if bounded_hand_installed_inputs is None:
                return observed
            from panda_manipulation.native_hand_effort_readback import runtime_maps
            return dict(controller_clock=observed, bounded_hand=runtime_maps(lines, bounded_hand_installed_inputs))
    command = [
        "ros2",
        "launch",
        "panda_manipulation",
        "gazebo_pick.launch.py",
        f"gui:={'true' if show_gazebo_gui else 'false'}",
        f"rviz:={'true' if show_rviz else 'false'}",
        f"target_x:={target_x:.6f}",
        f"target_y:={target_y:.6f}",
        f"use_camera_perception:={'true' if perception_mode == 'aruco' else 'false'}",
        f"use_rgbd_target_perception:={'true' if perception_mode == 'rgbd' else 'false'}",
        f"world:={effective_world_path}",
        f"cube_symmetric_placement:={'true' if cube_symmetric_placement else 'false'}",
        f"enable_place_endpoint_precheck:={'true' if place_endpoint_precheck or loaded_path_precheck else 'false'}",
        f"enable_loaded_path_precheck:={'true' if loaded_path_precheck else 'false'}",
        f"grasp_pitch_offset_deg:={grasp_pitch_offset_deg}",
        f"grasp_candidate_min_obstacle_clearance_m:={min_obstacle_clearance_m}",
    ]
    if perception_mode == "rgbd":
        command.extend(
            [
                "grasp_preclose_max_target_drift_m:=0.002",
                # The deeper pad overlap matches the established physical
                # benchmark; the strict pre-close drift gate catches pushes.
                "grasp_height_offset:=0.105",
                "gripper_closed_position:=0.024" if gripper_command_policy != 'legacy' else "gripper_closed_position:=0.022",
                # Keep the markerless baseline inside the conservative
                # controller's repeatable workspace. Obstacle challenges use
                # the farther -0.30 m placement target below.
                "place_y:=-0.080",
                # Transfer only to a high, safe pre-place waypoint, then descend
                # through collision-checked Cartesian stages.
                "use_ompl_for_place:=true",
                f"use_cartesian_pre_place_transfer:={'false' if ompl_pre_place_diagnostic or direct_place_diagnostic else 'true'}",
            ]
        )
    if grasp_candidate_policy != 'legacy':
        command.extend([f'grasp_candidate_policy:={grasp_candidate_policy}', 'scene_profile:=gazebo_world'])
    if direct_place_diagnostic:
        command.append('direct_place_diagnostic:=true')
    if task_geometry_policy != 'legacy':
        command.append(f'task_geometry_policy:={task_geometry_policy}')
    if controlled_target_snapshot_file:
        from panda_manipulation.controlled_target_snapshot import load_snapshot
        snapshot=load_snapshot(controlled_target_snapshot_file)
        if registered_success is not None:
            success_path.require_input(fixed_pad_scene, snapshot)
        if task_geometry_policy=='legacy' or snapshot['body']['world_sha256']!=hashlib.sha256(effective_world_path.read_bytes()).hexdigest():
            raise ValueError('controlled target requires identical-world shared nominal geometry')
        command.append(f'controlled_target_snapshot_file:={controlled_target_snapshot_file}')
    if verify_workcell_fk:
        if start_scene_admission_policy=='none' or not controlled_target_snapshot_file:raise ValueError('FK check requires shared measured admission')
        command.append('verify_workcell_fk:=true')
    if stop_pad_urdf_sha256:
        from panda_manipulation.finger_contact_geometry import require_pad_stop
        require_pad_stop(snapshot if controlled_target_snapshot_file else None,stop_pad_urdf_sha256,
            guarded=(verify_workcell_fk and probe_arm_cancellation and owned_execute_trajectory
                and require_clean_shutdown and not probe_hand_cancellation and finger_contact_profile=='flat_pad_v1'
                and not fixed_pad_scene and separate_rgbd_bridge and controller_clock_diagnostic is not None
                and sdk_render_worker_profile=='llvmpipe_workers_8'
                and gripper_execution_policy=='shared_hand_effort_execution_v2' and hand_release_waveform=='quintic_release_v1'))
        command.append('stop_pad_urdf_sha256:='+stop_pad_urdf_sha256)
    if outside_branch_proposals:
        from panda_manipulation.grasp_selection_bias import OUTSIDE_SCORE
        if grasp_selection_policy!=OUTSIDE_SCORE:raise ValueError('outside branch ranking policy differs')
        if not (verify_workcell_fk and controlled_target_snapshot_file and placement_goal_xy is not None
                and grasp_candidate_policy=='shared_palm_v1' and loaded_path_precheck and require_clean_shutdown):
            raise ValueError('outside proposals require model-bound controlled placement with clean shutdown')
        command.append('outside_branch_proposals:=true')
    if observe_probe_contacts:
        if not (outside_branch_proposals and physical_trace_path):raise ValueError('probe contacts require the outside physical diagnostic')
        command.append('observe_probe_contacts:=true')
    from panda_manipulation.finger_contact_geometry import fixed_pad_scope,pad_source_binding
    fixed_pad_scope(bool(fixed_pad_scene),finger_contact_profile,scene=fixed_pad_scene,
        guarded=(enable_held_dispatch and compact_held_read and batched_held_tail and held_gc_boundary
            and stock_pitch_compensation and require_clean_shutdown and owned_execute_trajectory and not slow_checked_carry
            and not probe_arm_cancellation and sdk_render_worker_profile=='llvmpipe_workers_8'
            and controller_clock_diagnostic is not None and bool(controlled_target_snapshot_file)),
        lift_time=fixed_lift_time_profile,hand=gripper_execution_policy,release=hand_release_waveform,
        binding=pad_source_binding(snapshot) if controlled_target_snapshot_file else None)
    if center_stock_pinch:
        if not outside_branch_proposals or not physical_trace_path or (finger_contact_profile!='stock' and not fixed_pad_scene):
            raise ValueError('stock correction requires model-bound outside branches and independent physical trace')
        command.append('center_stock_pinch:=true')
    if model_palm_clearance:
        if not center_stock_pinch:raise ValueError('model palm clearance requires centered stock geometry')
        command.append('model_palm_clearance:=true')
    if online_outside_connection:
        if not model_palm_clearance:raise ValueError('connected transfer requires palm clearance')
        command.append('online_outside_connection:=true')
    if outside_release_midpoints:
        if not outside_shape_timing:raise ValueError('release midpoint grid requires checked timing')
        command.append('outside_release_midpoints:=true')
    if stock_pitch_compensation:
        if not outside_release_midpoints:raise ValueError('stock pitch requires midpoint profile')
        command.append('stock_pitch_compensation:=true')
    if settled_transfer_handoff:
        if not stock_pitch_compensation:raise ValueError('stationary handoff needs pivot profile')
        command.append('settled_transfer_handoff:=true')
    if require_scene_handoff:
        if not settled_transfer_handoff:raise ValueError('scene handoff needs stationary handoff')
        command.append('require_scene_handoff:=true')
    if bound_transfer_derivatives:
        if not require_scene_handoff:raise ValueError('derivative envelope needs scene handoff')
        command.append('bound_transfer_derivatives:=true')
    if use_scene_origin:
        if not bound_transfer_derivatives or not owned_execute_trajectory:raise ValueError('scene origin requires bounded owned execution')
        command.append('use_scene_origin:=true')
    if fresh_handoff_entry:
        if not use_scene_origin:raise ValueError('fresh entry requires scene-origin verification')
        command.append('fresh_handoff_entry:=true')
    if diagnose_late_held_state:
        if not (use_scene_origin and require_clean_shutdown and controlled_target_snapshot_file):
            raise ValueError('late held-state diagnostic requires guarded controlled capture')
        command.append('diagnose_late_held_state:=true')
    if enable_held_dispatch:
        if not (use_scene_origin and require_clean_shutdown and controlled_target_snapshot_file
                and owned_execute_trajectory and not diagnose_late_held_state):
            raise ValueError('live held dispatch requires the guarded owned controlled capture')
        command.append('enable_held_dispatch:=true')
    if compact_held_read:
        if not enable_held_dispatch:raise ValueError('compact held read requires checked dispatch')
        command.append('compact_held_read:=true')
    if batched_held_tail:
        if not enable_held_dispatch:raise ValueError('independent contact tail requires checked dispatch')
        command.append('batched_held_tail:=true')
    if slow_checked_carry:
        if not (enable_held_dispatch and batched_held_tail and outside_shape_timing
                and gripper_execution_policy=='shared_hand_execution_v1'):
            raise ValueError('slow carry must vary only the checked carry rate')
        command.append('slow_checked_carry:=true')
    if fixed_lift_time_profile!='off':
        if (fixed_lift_time_profile not in ('reference','stretch_6_5') or slow_checked_carry
                or not (enable_held_dispatch and outside_shape_timing and require_clean_shutdown
                        and owned_execute_trajectory and sdk_render_worker_profile=='llvmpipe_workers_8')):
            raise ValueError('fixed lift comparison requires the guarded eight-worker profile')
        command.append(f'fixed_lift_time_profile:={fixed_lift_time_profile}')
    if fixed_pad_scene:
        command.extend(('fixed_pad_diagnostic:=true',f'fixed_pad_scene:={fixed_pad_scene}'))
    if held_gc_boundary:
        if not (enable_held_dispatch and batched_held_tail and compact_held_read and not slow_checked_carry
                and controller_clock_diagnostic is not None
                and gripper_execution_policy in ('shared_hand_execution_v1','shared_hand_effort_execution_v2')):
            raise ValueError('GC scheduling needs the verified clock, stock carry rate and a checked hand policy')
        command.append('held_gc_boundary:=true')
    if separate_rgbd_bridge:
        prefix_stop=(probe_arm_cancellation and sdk_render_worker_profile=='llvmpipe_workers_8'
                     and hand_release_waveform=='quintic_release_v1' and controller_clock_diagnostic
                     and bounded_hand_installed_inputs)
        if not ((held_gc_boundary or prefix_stop) and gripper_execution_policy=='shared_hand_effort_execution_v2'):
            raise ValueError('separate RGB-D bridge is registered for the bounded-effort timing diagnostic')
        command.append('separate_rgbd_bridge:=true')
    if outside_shape_timing:
        if not online_outside_connection:raise ValueError('shape-equivalent timing requires outside connection')
        directory=log_dir.resolve()/'outside_timing';directory.mkdir(exist_ok=False)
        command.extend(['outside_shape_timing:=true',f'outside_timing_directory:={directory}'])
    if start_scene_admission_policy != 'none':
        if start_scene_admission_policy != 'shared_start_scene_admission_v1' or not controlled_target_snapshot_file:
            raise ValueError('initial admission requires explicit controlled RGB-D input')
        command.append(f'start_scene_admission_policy:={start_scene_admission_policy}')
    if physical_trace_path:
        command.append(f'physical_trace_path:={physical_trace_path}')
    if grasp_selection_policy!='none':
        from panda_manipulation.grasp_selection_bias import validate_policy
        validate_policy(grasp_selection_policy)
        if not controlled_target_snapshot_file or start_scene_admission_policy=='none':
            raise ValueError('grasp selection bias requires controlled admission')
        command.append(f'grasp_selection_policy:={grasp_selection_policy}')
    if computation_budget_policy!='none':
        from panda_manipulation.computation_budget import POLICY
        if computation_budget_policy!=POLICY or arm_timing_policy=='none':
            raise ValueError('shared computation budget requires shared final arm timing')
        command.append(f'computation_budget_policy:={computation_budget_policy}')
    if numeric_limits_policy!='none':
        from panda_manipulation.shared_numeric_limits import POLICY
        if numeric_limits_policy!=POLICY or computation_budget_policy=='none' or timeout_s!=240.:
            raise ValueError('numeric limits require cumulative budget and explicit 240 s outer deadline')
        command.append(f'numeric_limits_policy:={numeric_limits_policy}')
    if pregrasp_probe_policy!='none':
        from panda_manipulation.shared_numeric_limits import PREGRASP_PROBE_POLICY
        if pregrasp_probe_policy!=PREGRASP_PROBE_POLICY or numeric_limits_policy=='none':
            raise ValueError('pre-grasp probe requires shared numeric limits')
        command.append(f'pregrasp_probe_policy:={pregrasp_probe_policy}')
    if arm_action_deadline_policy!='none':
        from panda_manipulation.arm_action_deadlines import POLICY
        if arm_action_deadline_policy!=POLICY or numeric_limits_policy=='none':
            raise ValueError('owned arm action deadlines require shared numeric limits')
        command.append(f'arm_action_deadline_policy:={arm_action_deadline_policy}')
    if loaded_transfer_watch_policy!='none':
        from panda_manipulation.loaded_transfer_watch import POLICY
        if loaded_transfer_watch_policy!=POLICY or arm_action_deadline_policy=='none':
            raise ValueError('loaded transfer watch requires an owned arm action')
        command.append(f'loaded_transfer_watch_policy:={loaded_transfer_watch_policy}')
    if probe_arm_cancellation:command.append('arm_motion_cancel_probe:=true')
    if owned_execute_trajectory:
        if not require_clean_shutdown:raise ValueError('owned execution capability requires isolated lifecycle capture')
        command.append('owned_execute_trajectory:=true')
    if command_clearance_policy!='none':
        from panda_manipulation.command_clearance import validate_policy
        validate_policy(command_clearance_policy)
        if not owned_execute_trajectory or arm_action_deadline_policy=='none':raise ValueError('command distances require guarded owned arm execution')
        command.append(f'command_clearance_policy:={command_clearance_policy}')
    if computation_budget_fault_profile!='none':
        from panda_manipulation.computation_budget_fault import PROFILE
        if computation_budget_fault_profile!=PROFILE or computation_budget_policy=='none' or recovery_probe_disturbance:
            raise ValueError('pre-command budget fault requires shared allowance and no physical disturbance')
        command.append(f'computation_budget_fault_profile:={computation_budget_fault_profile}')
    if arm_timing_policy!='none':
        from panda_manipulation.shared_arm_timing import validate_policy
        validate_policy(arm_timing_policy)
        if not controlled_target_snapshot_file or start_scene_admission_policy=='none':
            raise ValueError('shared timing requires controlled initial admission')
        command.append(f'arm_timing_policy:={arm_timing_policy}')
    if gripper_command_policy != 'legacy':
        command.append(f'gripper_command_policy:={gripper_command_policy}')
    if gripper_execution_policy != 'legacy':
        command.append(f'gripper_execution_policy:={gripper_execution_policy}')
    if hand_release_waveform!='linear':
        if hand_release_waveform!='quintic_release_v1' or gripper_execution_policy!='shared_hand_effort_execution_v2':
            raise ValueError('unsupported release waveform for this hand policy')
        command.append(f'hand_release_waveform:={hand_release_waveform}')
    if payload_contact_policy != 'legacy':
        command.append(f'payload_contact_policy:={payload_contact_policy}')
    if payload_recovery_policy != 'none':
        command.append(f'payload_recovery_policy:={payload_recovery_policy}')
    if recovery_probe_disturbance:
        command.append('recovery_probe_disturbance:=true')
        command.append(f'recovery_disturbance_profile:={recovery_disturbance_profile}')
    if probe_hand_cancellation:
        command.append('shared_hand_cancel_probe:=true')
    if planner_id is not None:
        command.append(f"planner_ids_csv:={planner_id}")
    if grasp_height_offset is not None:
        command.append(f"grasp_height_offset:={grasp_height_offset}")
    if scenario is not None:
        obstacle_pose = scenario.obstacle_pose_xyz
        obstacle_size = scenario.obstacle_size_xyz
        command.extend(
            [
                f"obstacle_x:={obstacle_pose[0]:.6f}",
                f"obstacle_y:={obstacle_pose[1]:.6f}",
                f"obstacle_z:={obstacle_pose[2]:.6f}",
                f"obstacle_size_x:={obstacle_size[0]:.6f}",
                f"obstacle_size_y:={obstacle_size[1]:.6f}",
                f"obstacle_size_z:={obstacle_size[2]:.6f}",
                "diagnose_direct_path:=true",
                "require_direct_path_blocked:=true",
                f"static_environment_world:={effective_world_path}",
                f"pre_place_candidate_height_step_m:={pre_place_height_step}",
                "enable_grasp_candidate_prevalidation:=true",
                "ompl_velocity_scaling_factor:=0.05",
                "payload_transfer_velocity_scaling_factor:=0.03",
                "place_descent_velocity_scaling_factor:=0.01",
                "place_descent_recovery_velocity_scaling_factor:=0.02",
                "place_descent_stage_count:=6",
                "grasp_preclose_max_target_drift_m:=0.005",
                "use_ompl_for_place:=true",
                "use_cartesian_pre_place_transfer:=false",
                "pre_grasp_orientation_tolerance:=0.10",
                # Keep the challenge placement goal outside every obstacle's
                # footprint so the benchmark measures planning, not an invalid goal.
                "place_x:=0.50",
                "place_y:=-0.30",
            ]
        )
    if (place_endpoint_precheck or loaded_path_precheck) and scenario is None:
        command.append("enable_grasp_candidate_prevalidation:=true")
    if (grasp_candidate_prevalidation or min_obstacle_clearance_m > 0.0) and scenario is None:
        command.append("enable_grasp_candidate_prevalidation:=true")
    if diagnose_execution_descent:
        command.append("diagnose_execution_descent:=true")
    if observe_attachment_readback:
        command.append("observe_attachment_readback:=true")
    if observe_home_feedback:
        command.append("observe_home_feedback:=true")
    if require_clean_shutdown:
        command.insert(2, '--noninteractive')
        command.extend(["gazebo_server_backend:=native", "move_group_lifecycle_fix:=true"])
    if owned_attachment_calibration_policy!='auto':
        command.append(f'owned_attachment_calibration_policy:={owned_attachment_calibration_policy}')
    if payload_settling_policy!='none':command.append(f'payload_settling_policy:={payload_settling_policy}')
    if settling_disturbance_profile!='none':command.append(f'settling_disturbance_profile:={settling_disturbance_profile}')
    if loaded_placement_margin_policy!='none':command.append(f'loaded_placement_margin_policy:={loaded_placement_margin_policy}')
    if open_reverse_branch_policy!='none':
        from panda_manipulation.open_reverse_branch import POLICY
        if open_reverse_branch_policy!=POLICY:raise ValueError('unknown planned-open reverse seed policy')
        command.append(f'open_reverse_branch_policy:={open_reverse_branch_policy}')
    if loaded_reverse_branch_policy!='none':
        from panda_manipulation.private_loaded_reverse import POLICY
        if loaded_reverse_branch_policy!=POLICY:raise ValueError('unknown private loaded reverse policy')
        command.append(f'loaded_reverse_branch_policy:={loaded_reverse_branch_policy}')
    if use_nominal_placement_ik_seed:
        if loaded_reverse_branch_policy!='private_loaded_reverse_seed_v1':
            raise ValueError('nominal placement IK seed requires explicit private loaded diagnostics')
        command.append('use_nominal_placement_ik_seed:=true')
    if use_pre_place_first_ik_seed:
        if loaded_reverse_branch_policy!='private_loaded_reverse_seed_v1':
            raise ValueError('pre-place-first IK seed requires explicit private loaded diagnostics')
        command.append('use_pre_place_first_ik_seed:=true')
    if constrain_loaded_transfer_orientation:
        if loaded_reverse_branch_policy!='private_loaded_reverse_seed_v1' or arm_timing_policy=='none':
            raise ValueError('loaded orientation requires private loaded diagnostics and shared retiming')
        command.append('constrain_loaded_transfer_orientation:=true')
    if loaded_transfer_tilt_profile!='nominal':
        from panda_manipulation.loaded_transfer_orientation import validate_profile
        validate_profile(loaded_transfer_tilt_profile,enabled=constrain_loaded_transfer_orientation,
                         watch_policy=loaded_transfer_watch_policy,selection_policy=grasp_selection_policy)
        command.append(f'loaded_transfer_tilt_profile:={loaded_transfer_tilt_profile}')
    if loaded_start_alignment_policy!='none':
        from panda_manipulation.loaded_start_alignment import validate_policy
        validate_policy(loaded_start_alignment_policy,tilt_profile=loaded_transfer_tilt_profile,
                        watch_policy=loaded_transfer_watch_policy)
        command.append(f'loaded_start_alignment_policy:={loaded_start_alignment_policy}')
    if loaded_hold_probe_policy!='none':
        from panda_manipulation.loaded_hold_probe import validate_policy
        validate_policy(loaded_hold_probe_policy,loaded_transfer_watch_policy)
        if not observe_carry_contacts:raise ValueError('stationary hold diagnostic requires passive contact capture')
        command.append(f'loaded_hold_probe_policy:={loaded_hold_probe_policy}')
    carry_prefix_fixture=None
    if carry_prefix_fixture_file or carry_prefix_fixture_sha256:
        from panda_manipulation.carry_prefix_admission import load_fixture
        if not carry_prefix_fixture_file or loaded_hold_probe_policy=='none':
            raise ValueError('carry prefix fixture requires stationary hold')
        carry_prefix_fixture=load_fixture(carry_prefix_fixture_file,carry_prefix_fixture_sha256)
        command.extend([f'carry_prefix_fixture_file:={carry_prefix_fixture_file}',
                        f'carry_prefix_fixture_sha256:={carry_prefix_fixture_sha256}'])
    if enable_carry_prefix_join:
        if not carry_prefix_fixture_file:raise ValueError('watched prefix join requires a frozen fixture')
        command.append('enable_carry_prefix_join:=true')
    if carry_prefix_execution_role!='none':
        from panda_manipulation.carry_prefix_execution import validate_role
        validate_role(carry_prefix_execution_role,carry_prefix_fixture,enable_carry_prefix_join)
        command.append(f'carry_prefix_execution_role:={carry_prefix_execution_role}')
    if loaded_transfer_pose_clock!='receipt':
        from panda_manipulation.loaded_transfer_watch import POLICY as WATCH,clock_contract,gazebo_world_binding
        if loaded_transfer_watch_policy!=WATCH or start_scene_admission_policy=='none':
            raise ValueError('acquisition pose clock requires watched Gazebo transfer and start scene admission')
        clock_contract(loaded_transfer_pose_clock,gazebo_world_binding(effective_world_path))
        command.append(f'loaded_transfer_pose_clock:={loaded_transfer_pose_clock}')
    if finger_contact_profile!='stock':
        from panda_manipulation.finger_contact_geometry import require_experiment
        from panda_manipulation.post_lift_refresh import POLICY as REFRESH_POLICY
        require_experiment(finger_contact_profile,
            frozen_path=carry_prefix_fixture is not None,controlled=bool(controlled_target_snapshot_file),
            stamped_hold=bool(fixed_pad_scene) or loaded_transfer_pose_clock=='acquisition' and loaded_hold_probe_policy!='none',
            calibrated_refresh=enable_calibrated_suffix and post_lift_refresh_policy==REFRESH_POLICY,
            owned_stop=bool(stop_pad_urdf_sha256))
        command.append(f'finger_contact_profile:={finger_contact_profile}')
    if enable_flat_transfer_duration_screen:
        if finger_contact_profile!='flat_pad_v1' or not constrain_loaded_transfer_orientation or carry_prefix_fixture is not None:
            raise ValueError('duration screen requires flat-pad constrained carry without a frozen path')
        command.append('enable_flat_transfer_duration_screen:=true')
    if enable_flat_transfer_time_stretch:
        if enable_calibrated_suffix or not enable_flat_transfer_duration_screen:
            from panda_manipulation.loaded_transfer_duration import validate_calibrated_stretch_scope
            validate_calibrated_stretch_scope(calibrated=enable_calibrated_suffix,
                low_attitude=enable_low_attitude_transfer,watch=loaded_transfer_watch_policy,
                clock=loaded_transfer_pose_clock,clearance=command_clearance_policy,
                fixed_prefix=bool(grip_compare_prefix_json),legacy_duration_screen=enable_flat_transfer_duration_screen)
        command.append('enable_flat_transfer_time_stretch:=true')
    if select_projection_reference:
        if any((enable_first_pass_reference,enable_projection_replan,enable_acceleration_repair)) or not (
                enable_flat_transfer_spline_projection and enable_calibrated_suffix and enable_low_attitude_transfer):
            raise ValueError('invalid geometry-selected projection scope')
        command.append('select_projection_reference:=true')
    if enable_first_pass_reference:
        if enable_projection_replan or enable_acceleration_repair or not (enable_flat_transfer_spline_projection and enable_calibrated_suffix and enable_low_attitude_transfer):
            raise ValueError('invalid first-pass projection scope')
        command.append('enable_first_pass_reference:=true')
    if enable_acceleration_repair:
        if enable_projection_replan or not (enable_flat_transfer_spline_projection and enable_calibrated_suffix and enable_low_attitude_transfer):
            raise ValueError('invalid isolated acceleration repair scope')
        command.append('enable_acceleration_repair:=true')
    if enable_projection_replan:
        if not (enable_flat_transfer_spline_projection and enable_calibrated_suffix and enable_low_attitude_transfer):
            raise ValueError('projection retry requires calibrated projected carry')
        command.append('enable_projection_replan:=true')
    if enable_flat_transfer_spline_projection:
        if enable_flat_transfer_time_stretch or not (enable_velocity_limited_descent or enable_calibrated_suffix):
            raise ValueError('spline projection requires measured descent without uniform stretch')
        if enable_calibrated_suffix:
            from panda_manipulation.loaded_transfer_duration import validate_calibrated_stretch_scope
            validate_calibrated_stretch_scope(calibrated=True,low_attitude=enable_low_attitude_transfer,
                watch=loaded_transfer_watch_policy,clock=loaded_transfer_pose_clock,clearance=command_clearance_policy,
                fixed_prefix=bool(grip_compare_prefix_json),legacy_duration_screen=enable_flat_transfer_duration_screen)
        command.append('enable_flat_transfer_spline_projection:=true')
    if transfer_geometric_hint_file or transfer_geometric_hint_sha256:
        from panda_manipulation.loaded_transfer_hint import load
        if not transfer_geometric_hint_file or not enable_flat_transfer_duration_screen:
            raise ValueError('transfer hint requires the guarded flat-pad duration experiment')
        load(transfer_geometric_hint_file,transfer_geometric_hint_sha256)
        command.extend([f'transfer_geometric_hint_file:={transfer_geometric_hint_file}',
                        f'transfer_geometric_hint_sha256:={transfer_geometric_hint_sha256}'])
    if enable_geometric_hint_lift_screen:
        if not transfer_geometric_hint_file:raise ValueError('geometric hint lift screen requires a declared hint')
        command.append('enable_geometric_hint_lift_screen:=true')
    if enable_velocity_limited_descent:
        if not enable_geometric_hint_lift_screen:
            raise ValueError('velocity-limited descent requires guarded geometric hint lift screening')
        command.append('enable_velocity_limited_descent:=true')
    if enable_continuous_loaded_descent:
        from panda_manipulation.grasp_selection_bias import FIRST_COMPLETE
        if enable_velocity_limited_descent or grasp_selection_policy!=FIRST_COMPLETE or not owned_execute_trajectory:
            raise ValueError('continuous loaded descent requires separate guarded first-complete execution')
        command.append('enable_continuous_loaded_descent:=true')
    if enable_transfer_duration_guard:
        if not enable_continuous_loaded_descent:
            raise ValueError('transfer duration guard requires guarded continuous descent')
        command.append('enable_transfer_duration_guard:=true')
    if enable_tilted_grasp_standoff:
        if not enable_continuous_loaded_descent or task_geometry_policy != 'shared_nominal_geometry_v1':
            raise ValueError('tilted grasp standoff requires controlled continuous shared geometry')
        command.append('enable_tilted_grasp_standoff:=true')
    if center_pad_case!='none':
        if center_pad_case not in ('original','centered') or not (select_projection_reference and enable_tilted_grasp_standoff):
            raise ValueError('invalid center pad comparison scope')
        command.append('center_pad_case:='+center_pad_case)
    if stopped_prefix_spec:
        if center_pad_case!='centered':raise ValueError('invalid stopped-prefix admission scope')
        command.append('stopped_prefix_spec_json:='+json.dumps(stopped_prefix_spec,separators=(',',':')))
    if enable_neutral_pre_place:
        if not enable_tilted_grasp_standoff or not enable_transfer_duration_guard:
            raise ValueError('neutral pre-place requires guarded tilted-standoff diagnostics')
        command.append('enable_neutral_pre_place:=true')
    if enable_lazy_pregrasp:
        if not enable_neutral_pre_place:
            raise ValueError('ordered lazy pre-grasp requires guarded neutral pre-place diagnostics')
        command.append('enable_lazy_pregrasp:=true')
    if enable_calibrated_suffix:
        if not enable_lazy_pregrasp:
            raise ValueError('calibrated suffix requires ordered neutral pre-grasp diagnostics')
        command.append('enable_calibrated_suffix:=true')
    if calibrated_bridge_fixture_json:
        if not enable_calibrated_suffix or not enable_flat_transfer_spline_projection:
            raise ValueError('calibrated bridge requires the watched projection route')
        command.append(f'calibrated_bridge_fixture_json:={calibrated_bridge_fixture_json}')
    if enable_low_attitude_transfer:
        if (not enable_calibrated_suffix or not private_sparse_transfer_response or not private_bounded_joint_search
                or constrain_loaded_transfer_orientation or finger_contact_profile!='flat_pad_v1'
                or post_lift_refresh_policy!='python_post_lift_owned_refresh_v1'):
            raise ValueError('low-attitude transfer requires bounded sparse calibrated flat-pad execution')
        command.append('enable_low_attitude_transfer:=true')
    if enable_reachable_pre_place:
        if not (enable_low_attitude_transfer and enable_neutral_pre_place and private_bounded_joint_clearance_screen):
            raise ValueError('reachable pre-place requires guarded neutral IK and bounded world-clearance transfer')
        command.append('enable_reachable_pre_place:=true')
    if enable_release_first_pre_place:
        if enable_reachable_pre_place or not (enable_low_attitude_transfer and enable_neutral_pre_place and private_bounded_joint_clearance_screen):
            raise ValueError('release-first pre-place requires exclusive guarded transfer')
        command.append('enable_release_first_pre_place:=true')
    if private_sparse_transfer_response:
        if (not (constrain_loaded_transfer_orientation or enable_low_attitude_transfer)
                or planner_id not in (None,'RRTConnectkConfigDefault')):
            raise ValueError('private sparse transfer requires constrained loaded RRTConnect diagnostics')
        command.append('private_sparse_transfer_response:=true')
    if private_corridor_sampling:
        if not private_sparse_transfer_response:
            raise ValueError('private corridor sampling requires the sparse transfer diagnostic')
        command.append('private_corridor_sampling:=true')
    if private_bounded_joint_search:
        if not private_sparse_transfer_response or private_corridor_sampling:
            raise ValueError('private bounded joint search requires sparse transfer without corridor sampling')
        command.append('private_bounded_joint_search:=true')
    if private_bounded_joint_clearance_screen:
        if not private_bounded_joint_search or not (enable_flat_transfer_duration_screen or
                center_pad_case in ('original','centered') and select_projection_reference and
                enable_calibrated_suffix and finger_contact_profile=='flat_pad_v1'):
            raise ValueError('private clearance search requires the bounded flat-pad transfer experiment')
        command.append('private_bounded_joint_clearance_screen:=true')
    if private_nominal_timing_retry:
        if not private_bounded_joint_search:raise ValueError('nominal timing retry requires bounded sparse transfer')
        command.append('private_nominal_timing_retry:=true')
    if post_lift_refresh_policy!='none':command.append(f'post_lift_refresh_policy:={post_lift_refresh_policy}')
    if upright_grasp_policy!='none':command.append(f'upright_grasp_policy:={upright_grasp_policy}')
    if upright_ik_prior_json:command.append(f'upright_ik_prior_json:={upright_ik_prior_json}')
    if grip_compare_ik_prior_json:
        if not enable_low_attitude_transfer or not controlled_target_snapshot_file or upright_ik_prior_json:
            raise ValueError('grip comparison seed requires isolated controlled low-attitude planning')
        command.append(f'grip_compare_ik_prior_json:={grip_compare_ik_prior_json}')
    if grip_compare_prefix_json:
        if not grip_compare_ik_prior_json:
            raise ValueError('common transfer prefix requires its grip comparison seed')
        command.append(f'grip_compare_prefix_json:={grip_compare_prefix_json}')
    if grip_compare_seed_only:
        if not grip_compare_prefix_json or not enable_lazy_pregrasp:
            raise ValueError('fixed seed requires the guarded common-prefix comparison')
        command.append('grip_compare_seed_only:=true')
    if enable_scene_ranked_pregrasp:
        if not (enable_lazy_pregrasp and controlled_target_snapshot_file and require_clean_shutdown
                and not grip_compare_ik_prior_json and not upright_ik_prior_json):
            raise ValueError('scene-ranked pre-grasp requires prior-free guarded controlled capture')
        command.append('enable_scene_ranked_pregrasp:=true')
    if endpoint_survey_policy!='none':command.append(f'endpoint_survey_policy:={endpoint_survey_policy}')
    if hand_executor_witness:command.append('hand_executor_witness:=true')
    if held_executor_witness:command.append('held_executor_witness:=true')
    if defer_close_hold_gc:command.append('defer_close_hold_gc:=true')
    if placement_goal_xy is not None:
        if (perception_mode!='rgbd' or grasp_candidate_policy!='shared_palm_v1'
                or task_geometry_policy!='shared_nominal_geometry_v1'):
            raise ValueError('explicit object goal requires RGB-D shared upright geometry/candidates')
        from panda_manipulation.object_placement_goal import admit,launch_arguments
        admit(effective_world_path,REPO_ROOT/'src/panda_manipulation/urdf/panda_gz.urdf.xacro',placement_goal_xy)
        if scenario is not None:
            raise ValueError('explicit placement cannot override a legacy challenge goal')
        command=[item for item in command if not item.startswith(('place_x:=','place_y:='))]
        command.extend(launch_arguments(placement_goal_xy))
    if observe_carry_contacts and (not transfer_rotation_diagnostics or loaded_transfer_watch_policy=='none'):
        raise ValueError('carry contact windows require watched transfer and rotation diagnostics')
    if transfer_diagnostics or transfer_rotation_diagnostics:
        telemetry_dir = Path(tempfile.mkdtemp(
            prefix=f"trial_{trial:03d}_telemetry_", dir=log_dir.resolve()
        ))
        command.extend([
            "enable_transfer_diagnostics:=true",
            f"transfer_diagnostics_csv_path:={telemetry_dir / 'samples.csv'}",
            f"transfer_diagnostics_summary_path:={telemetry_dir / 'summary.json'}",
            f"transfer_diagnostics_label:=benchmark_trial_{trial:03d}",
        ])
        if transfer_diagnostics:
            command.append('diagnose_rejected_descent:=true')
        if transfer_rotation_diagnostics:
            command.append('observe_payload_rotation:=true')
        if observe_carry_contacts:
            command.append('observe_carry_contacts:=true')
        print(f"Telemetry directory: {telemetry_dir}", flush=True)
    started = time.monotonic()
    log_path = log_dir / f"trial_{trial:03d}.log"
    stop_gazebo_world(effective_world_path)
    command=gazebo_diagnostic_command(command,debug_gazebo,attach_gazebo)
    if sdk_render_worker_profile!='stock' and not (
            controller_clock_diagnostic and bounded_hand_installed_inputs and require_clean_shutdown
            and not show_gazebo_gui and not show_rviz):
        raise ValueError('software raster worker probe requires guarded headless SDK diagnostics')
    command=gazebo_worker_command(command,sdk_render_worker_profile)
    if attach_control_bridge:command=control_bridge_witness_command(command)
    clock_scope = ExitStack()
    try:
        if controller_clock_diagnostic is not None:
            trial_environment = clock_scope.enter_context(
                clock.isolated_child_environment(trial_environment, controller_clock_diagnostic))
        process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
            env=trial_environment,
        )
    except BaseException:
        clock_scope.close()
        raise
    physical_validation = None
    perception_validation = None
    attachment_readback = None
    home_feedback = None
    result_complete = False
    terminal_observers_verified = False
    budget_fault_stop = None
    arm_stop = None
    lifecycle = None
    validation_elapsed_s = None
    latest_pipeline_status = None
    latest_pipeline_activity = None
    sensor_observer = (sensor_runtime.SensorRuntimeObserver(selected_sensor_runtime, observe_maps=clock_maps,
                       worker_profile=sdk_render_worker_profile)
                       if selected_sensor_runtime is not None else None)
    selector = selectors.DefaultSelector()
    assert process.stdout is not None
    selector.register(process.stdout, selectors.EVENT_READ)

    try:
        with log_path.open("w", encoding="utf-8") as log_file:
            while time.monotonic() - started < timeout_s:
                events = selector.select(timeout=0.5)
                for key, _ in events:
                    line = key.fileobj.readline()
                    if not line:
                        continue
                    log_file.write(line)
                    log_file.flush()
                    parsed_physical = parse_validation(line)
                    if parsed_physical is not None:
                        physical_validation = parsed_physical
                    parsed_perception = parse_perception_validation(line)
                    if parsed_perception is not None:
                        perception_validation = parsed_perception
                    parsed_attachment = parse_attachment_readback(line)
                    if parsed_attachment is not None:
                        attachment_readback = parsed_attachment
                    parsed_home = parse_home_feedback(line)
                    if parsed_home is not None:
                        home_feedback = parsed_home
                    parsed_budget=parse_budget_fault_stop(line)
                    if parsed_budget is not None:budget_fault_stop=parsed_budget
                    parsed_arm_stop=parse_arm_stop(line)
                    if parsed_arm_stop is not None:arm_stop=parsed_arm_stop
                    if physical_validation is not None and (
                        perception_mode not in ("aruco", "rgbd")
                        or perception_validation is not None
                    ) and (not observe_attachment_readback or attachment_readback is not None) and (
                        not observe_home_feedback or home_feedback is not None) and (
                        computation_budget_fault_profile=='none' or budget_fault_stop is not None) and (
                        not probe_arm_cancellation or arm_stop is not None):
                        validation_elapsed_s = time.monotonic() - started
                        break
                    pipeline_status = parse_pipeline_status(line)
                    if pipeline_status is not None:
                        latest_pipeline_status = pipeline_status
                    activity = parse_pipeline_activity(line)
                    if activity is not None:
                        latest_pipeline_activity = activity
                    process_exit_reason = pipeline_process_exit_reason(line)
                    if process_exit_reason is not None:
                        physical_validation = {
                            "final_state": "FAILED",
                            "pipeline_state": None,
                            "reason": process_exit_reason,
                        }
                        validation_elapsed_s = time.monotonic() - started
                        break
                result_complete = physical_validation is not None and (
                    perception_mode not in ("aruco", "rgbd")
                    or perception_validation is not None
                    or physical_validation.get("final_state") != "SUCCESS"
                ) and (not observe_attachment_readback or attachment_readback is not None) and (
                    not observe_home_feedback or home_feedback is not None) and (
                    computation_budget_fault_profile=='none' or budget_fault_stop is not None) and (
                    not probe_arm_cancellation or arm_stop is not None)
                if sensor_observer is not None:
                    sensor_observer.tick(log_path,process.pid,trial_environment,time.monotonic())
                    if sensor_observer.errors:break
                if result_complete or process.poll() is not None:
                    break
            if registered_success is not None:
                # Late observer messages drained during shutdown cannot authorize a request.
                log_file.write(success_path.OBSERVATIONS_END + "\n")
            if physical_validation is not None and hold_after_result_s > 0.0:
                time.sleep(hold_after_result_s)
            if use_task_quiescence:
                terminal_observers_verified = observers_ready(
                    physical_validation, perception_validation, home_feedback, result_complete=result_complete)
    finally:
        with clock_scope:
            selector.close()
            if require_clean_shutdown:
                from python_execution_lifecycle import finish_launch,acquisition_bridge_configured
                acquisition_expected=acquisition_bridge_configured(dict(
                    loaded_transfer_pose_clock=loaded_transfer_pose_clock,diagnose_late_held_state=diagnose_late_held_state,
                    enable_held_dispatch=enable_held_dispatch))
                lifecycle = (finish_launch(process,trial_environment,log_path,attach_gazebo=True) if attach_gazebo else
                             finish_launch(process,trial_environment,log_path,debug_gazebo=True) if debug_gazebo else
                             finish_launch(process,trial_environment,log_path,attach_bridge=True) if attach_control_bridge else
                             finish_launch(process,trial_environment,log_path,ordered_bridge=True)
                             if ordered_control_bridge else
                             finish_launch(process,trial_environment,log_path,bridge_exit_policy=control_bridge_exit_policy,
                                           acquisition_expected=acquisition_expected,
                                           **(dict(terminal_quiescence_diagnostic=True,
                                                   terminal_observers_verified=terminal_observers_verified)
                                              if use_task_quiescence else {}))
                             if control_bridge_exit_policy is not None else
                             finish_launch(process, trial_environment, log_path))
                for name, data in (("cleanup.json", lifecycle["cleanup"]),
                                   ("shutdown_health.json", lifecycle["shutdown_health"])):
                    (log_dir / name).write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
            else:
                stop_process_group(process)
            stop_gazebo_world(effective_world_path)

    elapsed_s = (
        validation_elapsed_s
        if validation_elapsed_s is not None
        else time.monotonic() - started
    )
    if physical_validation is None:
        if elapsed_s >= timeout_s:
            reason = trial_timeout_reason(
                timeout_s, latest_pipeline_status, latest_pipeline_activity
            )
        else:
            reason = f"launch exited before validation (code={process.returncode})"
        physical_validation = {
            "final_state": "FAILED",
            "pipeline_state": None,
            "reason": reason,
        }
    validation = merge_perception_validation(
        physical_validation,
        perception_validation,
        perception_mode,
    )
    row = validation_to_row(trial, validation, elapsed_s)
    row["planner_id"] = planner_id or "fallback_chain"
    if sensor_observer is not None:
        report=sensor_observer.report()
        if controller_clock_diagnostic is not None:
            try:
                clock.verify_files(controller_clock_diagnostic)
                if bounded_hand_installed_inputs is not None:
                    from panda_manipulation.hand_effort_runtime import TaskEffortRuntime
                    if TaskEffortRuntime.load_inputs() != bounded_hand_installed_inputs:
                        raise ValueError('bounded hand hardware or library files changed during capture')
            except (OSError, ValueError) as error:
                report['errors'].append(str(error))
                report['verified'] = False
        row['selected_sensor_runtime']=report
        (log_dir/'selected_sensor_runtime.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        if not report['verified']:
            row['final_state']='FAILED'
            row['reason']=str(row.get('reason',''))+'; selected SDK sensor: '+'; '.join(report['errors'])
    if observe_attachment_readback:
        row["attachment_readback"] = attachment_readback
    if observe_home_feedback:
        row["home_feedback"] = home_feedback
    if computation_budget_fault_profile!='none':row['computation_budget_fault_stop']=budget_fault_stop
    if probe_arm_cancellation:row['independent_arm_stop']=arm_stop
    if require_clean_shutdown:
        row["lifecycle"] = lifecycle
    if scenario is not None:
        row.update(
            {
                "scenario_name": scenario.name,
                "obstacle_x": scenario.obstacle_pose_xyz[0],
                "obstacle_y": scenario.obstacle_pose_xyz[1],
                "obstacle_z": scenario.obstacle_pose_xyz[2],
                "obstacle_size_x": scenario.obstacle_size_xyz[0],
                "obstacle_size_y": scenario.obstacle_size_xyz[1],
                "obstacle_size_z": scenario.obstacle_size_xyz[2],
            }
        )
    return row


SOURCE_SUFFIXES = {
    ".cfg", ".cmake", ".cc", ".cpp", ".h", ".hh", ".hpp", ".json", ".py", ".rviz", ".sdf",
    ".urdf", ".xacro", ".xml", ".yaml", ".yml", ".msg", ".srv",
}


def benchmark_source_manifest():
    """Fingerprint executable benchmark inputs without recording machine paths."""
    candidates = {Path(__file__).resolve()}
    for package_root in PACKAGE_ROOTS:
        if not package_root.is_dir():
            continue
        candidates.update(
            path.resolve()
            for path in package_root.rglob("*")
            if path.is_file()
            and (
                path.suffix.lower() in SOURCE_SUFFIXES
                or path.name == "CMakeLists.txt"
            )
            and "__pycache__" not in path.parts
        )
    entries = {}
    combined = hashlib.sha256()
    for path in sorted(candidates, key=lambda value: value.as_posix()):
        try:
            relative = path.relative_to(REPO_ROOT).as_posix()
        except ValueError:
            relative = path.name
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        entries[relative] = digest
    for relative, digest in sorted(entries.items()):
        combined.update(relative.encode("utf-8") + b"\0" + digest.encode("ascii") + b"\n")
    return {"schema_version": 1, "sha256": combined.hexdigest(), "files": entries}


def guard_checkpoint_config(args):
    """Bind a checkpoint to its invocation before reading or overwriting rows."""
    excluded = {"csv", "markdown", "svg", "log_dir", "resume"}
    source = benchmark_source_manifest()
    config = {"schema_version": 2, "source_sha256": source["sha256"], "arguments": {
        key: value for key, value in vars(args).items() if key not in excluded
    }}
    checkpoint = Path(args.csv)
    manifest = checkpoint.with_suffix(checkpoint.suffix + ".config.json")
    source_path = checkpoint.with_suffix(checkpoint.suffix + ".source.json")
    if checkpoint.exists():
        if not args.resume:
            raise ValueError("CSV already exists; use a new output path or --resume")
        if not manifest.exists():
            raise ValueError("resume configuration is missing; keep legacy results and use a new output path")
        if not source_path.exists():
            raise ValueError("resume source manifest is missing; keep legacy results and use a new output path")
        previous = json.loads(manifest.read_text(encoding="utf-8"))
        saved_source = json.loads(source_path.read_text(encoding="utf-8"))
        if saved_source.get("sha256") != previous.get("source_sha256"):
            raise ValueError("resume source manifest does not match its configuration")
        if previous != config:
            raise ValueError("resume configuration differs; use a new output path")
    else:
        manifest.parent.mkdir(parents=True, exist_ok=True)
        source_path.write_text(
            json.dumps(source, indent=2, sort_keys=True, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        manifest.write_text(json.dumps(config, indent=2, sort_keys=True, allow_nan=False) + "\n",
                            encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Benchmark Gazebo physical pick-and-place in fresh worlds."
    )
    parser.add_argument(
        "--trials",
        type=int,
        default=5,
        help="number of scenarios per planner (planner suite multiplies this by 3)",
    )
    parser.add_argument("--timeout-s", type=float, default=120.0)
    parser.add_argument("--cooldown-s", type=float, default=3.0)
    parser.add_argument(
        "--rviz",
        action="store_true",
        help="show RViz during each trial",
    )
    parser.add_argument(
        "--gazebo-gui",
        action="store_true",
        help="show Gazebo Sim during each trial",
    )
    parser.add_argument(
        "--hold-after-result-s",
        type=float,
        default=0.0,
        help="keep visualization processes alive for this many seconds after validation",
    )
    parser.add_argument(
        "--csv",
        default="artifacts/runs/gazebo_physics_benchmark/results.csv",
    )
    parser.add_argument(
        "--markdown",
        default="artifacts/runs/gazebo_physics_benchmark/report.md",
    )
    parser.add_argument(
        "--svg",
        default=None,
        help="planner comparison chart path (defaults to the Markdown path with .svg)",
    )
    parser.add_argument(
        "--log-dir",
        default="artifacts/runs/gazebo_physics_benchmark/logs",
    )
    parser.add_argument(
        "--resume",
        action="store_true",
        help="continue a compatible matrix from the existing CSV checkpoint",
    )
    parser.add_argument(
        "--transfer-diagnostics",
        action="store_true",
        help="record joint/contact telemetry in a unique per-trial log subdirectory",
    )
    scene_group = parser.add_mutually_exclusive_group()
    parser.add_argument("--cube-symmetric-placement", action="store_true",
                        help="allow cube-equivalent placement yaw (not for oriented parts)")
    parser.add_argument("--place-endpoint-precheck", action="store_true",
                        help="screen nominal loaded placement endpoints before any grasp motion")
    parser.add_argument("--loaded-path-precheck", action="store_true",
                        help="screen lift, loaded transfer, descent, released-object retreat and home")
    parser.add_argument(
        "--grasp-candidate-prevalidation",
        action="store_true",
        help="rank equivalent grasp orientations before execution and retain score telemetry",
    )
    parser.add_argument("--grasp-height-offset", type=float, default=None,
                        help="explicit experimental palm-to-object-center distance in meters")
    parser.add_argument("--grasp-pitch-offset-deg", type=float, default=0.0,
                        help="experimental closing-axis pitch; requires --loaded-path-precheck")
    parser.add_argument("--min-obstacle-clearance-m", type=float, default=0.0,
                        help="reject grasp candidates below this measured obstacle clearance")
    parser.add_argument("--pre-place-height-step", type=float, default=0.0,
                        help="experimental static challenge height diversity in meters (default disabled)")
    scene_group.add_argument("--randomize-target", action="store_true")
    scene_group.add_argument(
        "--challenge-obstacles",
        action="store_true",
        help="run deterministic layouts whose direct Cartesian path must be blocked",
    )
    parser.add_argument(
        "--challenge-scenario",
        choices=[scenario.name for scenario in CHALLENGE_SCENARIOS],
        help="repeat one challenge layout (requires --challenge-obstacles)",
    )
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--target-x-min", type=float, default=0.48)
    parser.add_argument("--target-x-max", type=float, default=0.56)
    parser.add_argument("--target-y-min", type=float, default=-0.06)
    parser.add_argument("--target-y-max", type=float, default=0.06)
    perception_group = parser.add_mutually_exclusive_group()
    perception_group.add_argument(
        "--camera-perception",
        action="store_true",
        help="drive each pick from the Gazebo RGB camera and ArUco estimate",
    )
    perception_group.add_argument(
        "--rgbd-perception",
        action="store_true",
        help="drive each pick from markerless RGB segmentation fused with depth points",
    )
    perception_group.add_argument(
        "--perception-suite",
        action="store_true",
        help="run synthetic, ArUco and markerless RGB-D perception trials",
    )
    planner_group = parser.add_mutually_exclusive_group()
    planner_group.add_argument("--planner-id", choices=PLANNER_SUITE)
    planner_group.add_argument("--planner-suite", action="store_true")
    args = parser.parse_args()

    if args.trials < 1:
        parser.error("--trials must be at least 1")
    if not math.isfinite(args.grasp_pitch_offset_deg) or abs(args.grasp_pitch_offset_deg) > 20:
        parser.error("--grasp-pitch-offset-deg must be finite and within +/-20 degrees")
    if args.grasp_pitch_offset_deg and not args.loaded_path_precheck:
        parser.error("--grasp-pitch-offset-deg requires --loaded-path-precheck")
    if args.grasp_height_offset is not None and (
        not math.isfinite(args.grasp_height_offset) or args.grasp_height_offset <= 0
    ):
        parser.error("--grasp-height-offset must be finite and positive")
    if (not math.isfinite(args.min_obstacle_clearance_m)
            or args.min_obstacle_clearance_m < 0.0):
        parser.error("--min-obstacle-clearance-m must be finite and nonnegative")
    if args.hold_after_result_s < 0.0:
        parser.error("--hold-after-result-s must not be negative")
    if shutil.which("ros2") is None:
        parser.error("ros2 was not found; source ROS2 and the workspace first")
    if args.target_x_min > args.target_x_max:
        parser.error("--target-x-min must not exceed --target-x-max")
    if args.target_y_min > args.target_y_max:
        parser.error("--target-y-min must not exceed --target-y-max")
    if not math.isfinite(args.pre_place_height_step) or args.pre_place_height_step < 0:
        parser.error("--pre-place-height-step must be finite and nonnegative")
    if args.pre_place_height_step and not args.challenge_obstacles:
        parser.error("--pre-place-height-step requires --challenge-obstacles")
    if args.challenge_scenario and not args.challenge_obstacles:
        parser.error("--challenge-scenario requires --challenge-obstacles")

    try:
        guard_checkpoint_config(args)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    Path(args.csv).parent.mkdir(parents=True, exist_ok=True)
    Path(args.markdown).parent.mkdir(parents=True, exist_ok=True)
    if args.svg:
        Path(args.svg).parent.mkdir(parents=True, exist_ok=True)
    log_dir = Path(args.log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    source_world = PACKAGE_ROOT / "worlds" / "panda_table.sdf"
    rng = random.Random(args.seed)
    if args.challenge_obstacles:
        challenge_pool = (
            [
                scenario
                for scenario in CHALLENGE_SCENARIOS
                if scenario.name == args.challenge_scenario
            ]
            if args.challenge_scenario
            else CHALLENGE_SCENARIOS
        )
        scenarios = [
            challenge_pool[index % len(challenge_pool)]
            for index in range(args.trials)
        ]
    else:
        scenarios = [
            ChallengeScenario(
                f"{'random' if args.randomize_target else 'baseline'}_{index + 1:03d}",
                rng.uniform(args.target_x_min, args.target_x_max)
                if args.randomize_target
                else 0.52,
                rng.uniform(args.target_y_min, args.target_y_max)
                if args.randomize_target
                else 0.0,
                (0.42, 0.30, 0.09),
                (0.12, 0.12, 0.18),
            )
            for index in range(args.trials)
        ]
    planners = PLANNER_SUITE if args.planner_suite else [args.planner_id]
    perception_modes = (
        ["synthetic", "aruco", "rgbd"]
        if args.perception_suite
        else ["rgbd"]
        if args.rgbd_perception
        else ["aruco"]
        if args.camera_perception
        else ["synthetic"]
    )
    total_runs = len(perception_modes) * len(planners) * len(scenarios)
    rows = (
        reclassify_infrastructure_failures(
            read_report_rows(args.csv),
            args.log_dir,
        )
        if args.resume and Path(args.csv).exists()
        else []
    )
    if len(rows) > total_runs:
        parser.error(
            f"resume CSV contains {len(rows)} rows, but this matrix has "
            f"only {total_runs} trials"
        )
    for completed_index, row in enumerate(rows):
        mode_block_size = len(planners) * len(scenarios)
        mode_index = completed_index // mode_block_size
        index_in_mode = completed_index % mode_block_size
        planner_index = index_in_mode // len(scenarios)
        scenario_index = completed_index % len(scenarios)
        expected_mode = perception_modes[mode_index]
        expected_planner = planners[planner_index] or "fallback_chain"
        expected_scenario = scenarios[scenario_index].name
        if (
            str(row.get("perception_mode") or "synthetic") != expected_mode
            or row.get("planner_id") != expected_planner
            or row.get("scenario_name") != expected_scenario
        ):
            parser.error(
                "resume CSV does not match the requested matrix at trial "
                f"{completed_index + 1}: expected perception={expected_mode}, "
                f"planner={expected_planner}, "
                f"scenario={expected_scenario}"
            )
    print(
        f"Benchmark matrix: {len(scenarios)} scenario(s) x "
        f"{len(planners)} planner(s) x {len(perception_modes)} perception "
        f"mode(s) = {total_runs} trial(s).",
        flush=True,
    )
    if rows:
        print(
            f"Resuming from {args.csv}: {len(rows)}/{total_runs} trial(s) "
            "already completed.",
            flush=True,
        )
    run_index = 0
    for perception_mode in perception_modes:
        for planner_id in planners:
            planner_label = planner_id or "fallback_chain"
            planner_slug = planner_label.replace("ConfigDefault", "").replace("k", "_")
            for scenario_index, scenario in enumerate(scenarios, start=1):
                run_index += 1
                if run_index <= len(rows):
                    continue
                target_x = scenario.target_x
                target_y = scenario.target_y
                world_path = None
                if args.randomize_target or args.challenge_obstacles:
                    world_path = (
                        log_dir
                        / "worlds"
                        / perception_mode
                        / f"{planner_slug}_scenario_{scenario_index:03d}.sdf"
                    )
                    write_trial_world(
                        source_world,
                        world_path,
                        target_x,
                        target_y,
                        scenario.obstacle_pose_xyz
                        if args.challenge_obstacles
                        else None,
                        scenario.obstacle_size_xyz
                        if args.challenge_obstacles
                        else None,
                    )
                print(
                    f"[{run_index}/{total_runs}] perception={perception_mode}, "
                    f"planner={planner_label}, "
                    f"scenario={scenario_index}:{scenario.name}, "
                    f"target=({target_x:.3f}, {target_y:.3f})...",
                    flush=True,
                )
                row = run_trial(
                    run_index,
                    args.timeout_s,
                    log_dir,
                    target_x,
                    target_y,
                    world_path,
                    planner_id,
                    scenario if args.challenge_obstacles else None,
                    args.rviz,
                    args.gazebo_gui,
                    args.hold_after_result_s,
                    perception_mode,
                    args.transfer_diagnostics,
                    args.pre_place_height_step,
                    args.cube_symmetric_placement,
                    args.place_endpoint_precheck,
                    args.loaded_path_precheck,
                    args.grasp_height_offset,
                    args.grasp_pitch_offset_deg,
                    args.grasp_candidate_prevalidation,
                    args.min_obstacle_clearance_m,
                )
                row["scenario_index"] = scenario_index
                row["scenario_name"] = scenario.name
                row["perception_mode"] = perception_mode
                rows.append(row)
                print(
                    f"[{run_index}/{total_runs}] {row['final_state']}: "
                    f"{row['reason']} ({row['elapsed_s']:.1f}s)",
                    flush=True,
                )
                partial_summary = write_reports(rows, args.csv, args.markdown)
                svg_path = args.svg or str(
                    Path(args.markdown).with_suffix(".svg")
                )
                write_svg_report(partial_summary, svg_path)
                if run_index < total_runs:
                    time.sleep(args.cooldown_s)

    summary = write_reports(rows, args.csv, args.markdown)
    svg_path = args.svg or str(Path(args.markdown).with_suffix(".svg"))
    write_svg_report(summary, svg_path)
    print(
        f"Completed {summary['total']} trials: {summary['successes']} physical "
        f"successes ({summary['success_rate']:.1%})."
    )
    print(f"Reports: {args.csv}, {args.markdown}, {svg_path}; logs: {log_dir}")
    return 0 if summary["failures"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
