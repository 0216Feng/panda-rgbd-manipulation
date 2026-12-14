"""Explicit runtime contract for the guarded full Python pick task."""

from . import computation_budget, regression_scene, reverse_approach_schedule, terminal_quiescence
from .finger_contact_geometry import pad_source_binding, qualified_pad_scene
from .rgbd_bridge_partition import ORDERED_SPLIT_EXIT_POLICIES, exit_runtime


FIELD = 'qualified_python_success_path'
POLICY = 'flat_pad_forward_inventory_and_success_exit_v1'
DESCENT_CLOCK_POLICY = 'ordinary_stationary_single_clock_confirmation_v1'
OPTION = '--qualified-python-success-path'
ENV = 'PANDA_QUALIFIED_PYTHON_SUCCESS_PATH'
OBSERVATIONS_END = 'PANDA_QUALIFIED_PYTHON_OBSERVATIONS_END ' + POLICY


def contract():
    return dict(policy=POLICY, scheduler=reverse_approach_schedule.POLICY,
                terminal_exit=terminal_quiescence.POLICY, backend='python', scope='full_pick_only',
                ordinary_descent_clock_confirmation=DESCENT_CLOCK_POLICY,
                computation_budget_policy=computation_budget.POLICY,
                computation_budget_limit_s=computation_budget.LIMIT_S)


def require_policy(value):
    if value is not None and value != POLICY:
        raise ValueError('unknown qualified Python success-path policy')
    return value


def runtime_policy(runtime):
    if FIELD not in runtime:
        return None
    if (runtime[FIELD] != contract() or regression_scene.pacing_profile(runtime) != regression_scene.PACED_055
            or (exit_runtime(runtime) or {}).get('policy') not in ORDERED_SPLIT_EXIT_POLICIES):
        raise ValueError('qualified Python success path requires its exact contract, paced world and ordered split-bridge exit')
    return POLICY


def bind_runtime(runtime, policy):
    if require_policy(policy) is not None:
        runtime = dict(runtime, **{FIELD: contract()})
        runtime_policy(runtime)
    return runtime


def task_args(runtime, backend):
    policy = runtime_policy(runtime)
    return [OPTION, policy] if backend == 'python' and policy is not None else []


def require_input(scene, snapshot):
    if not qualified_pad_scene(scene, pad_source_binding(snapshot)):
        raise ValueError('qualified Python success path requires a sealed full-pick RGB-D slot, not moving stop')


def schedule_receipt(task):
    """Complete schedule proof is required before any manipulation can occur."""
    receipt = task.get(FIELD)
    if not isinstance(receipt, dict) or set(receipt) != {'policy', 'schedule'} or receipt['policy'] != POLICY:
        raise ValueError('qualified Python success-path task receipt differs')
    schedule = receipt['schedule']
    motion_or_success = (task.get('final_state') != 'FAILED' or task.get('selected_grasp_candidate_id')
                         or task.get('gripper_command_history')
                         or any(row.get('transport_attempted') for row in task.get('arm_action_deadline_events', [])))
    if schedule is not None:
        try:
            verified = reverse_approach_schedule.verify_report(task, schedule)
        except (ValueError, KeyError, TypeError, AttributeError):
            if not reverse_approach_schedule.in_progress(task, schedule):
                raise
        else:
            if motion_or_success:
                from .grasp_selection_bias import OUTSIDE_SCORE, python_readback_errors
                if (not task.get('selected_grasp_candidate_id') or not task.get('grasp_selection_audit')
                        or python_readback_errors(task, OUTSIDE_SCORE)):
                    raise ValueError('qualified command lacks the original ranking and checked suffix')
                from .authoritative_candidate_clearance import verify_selected_receipts
                verify_selected_receipts(task)
            return verified
    if motion_or_success:
        raise ValueError('motion or success without complete qualified candidate scheduling evidence')
    return None
