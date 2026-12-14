"""Bind a read-only spline verdict to the exact prepared loaded command."""
from copy import deepcopy
from math import isfinite

from .carry_time_law import time_ns
from .command_clearance import metric_errors, response_report
from .execution_scene_readback import snapshot_errors
from .loaded_transfer_duration import rejection_reasons
from .shared_arm_timing import trajectory_digest
from .shared_payload_contact import phase_errors

POLICY = 'flat_loaded_transfer_spline_guard_v1'
SERVICE = '/verify_transfer_spline'
PASS_REASON = 'transfer spline limits and sampled scene verified; not executed'


def request_for(trajectory, constraints):
    from panda_manipulation_cpp.srv import RetimeArmTrajectory
    if not constraints.orientation_constraints:
        raise ValueError('transfer spline audit requires the original attitude constraints')
    return RetimeArmTrajectory.Request(arm_timing_policy=POLICY, phase='ATTACHED_TRANSFER',
        command_clearance_policy='phase_world_clearance_v1', trajectory=deepcopy(trajectory),
        path_constraints=deepcopy(constraints))


def response_evidence(request, response, expected_scope):
    """Reject unrelated, retimed, or incomplete replies instead of authorizing motion."""
    from .payload_contact_session import scene_snapshot
    if not response.valid:
        raise ValueError(response.reason or 'transfer spline service rejected the command')
    expected_samples = 2 * len(request.trajectory.joint_trajectory.points) - 1
    if (request.arm_timing_policy != POLICY or request.phase != 'ATTACHED_TRANSFER'
            or request.command_clearance_policy != 'phase_world_clearance_v1'
            or not request.path_constraints.orientation_constraints or response.arm_timing_policy != POLICY
            or response.timing_phase != request.phase or response.reason != PASS_REASON or response.timing_applied
            or not response.path_constraints_checked or response.validated_samples != expected_samples
            or not 0 < expected_samples <= 4096 or not isfinite(response.wall_time_s)
            or not 0. <= response.wall_time_s <= 6.15):
        raise ValueError('transfer spline response does not attest to the guarded command')
    command_sha = trajectory_digest(request.trajectory)
    if trajectory_digest(response.trajectory) != command_sha:
        raise ValueError('transfer spline service changed the exact command')
    actual_scope = scene_snapshot(response.source_scope)
    clearance = response_report(response)
    clearance['sampling_rule'] = 'transfer_spline_knots_and_midpoints_v1'
    duration = time_ns(request.trajectory.joint_trajectory.points[-1])
    errors = (snapshot_errors(expected_scope, actual_scope) + phase_errors(actual_scope, request.phase)
              + metric_errors(clearance, expected_samples))
    if not errors:
        errors += rejection_reasons(duration, clearance['minimum_world_clearance_m'])
    if errors:
        raise ValueError('; '.join(errors))
    return dict(policy=POLICY, phase=request.phase, command_sha256=command_sha, duration_ns=duration,
                validated_samples=expected_samples, clearance=clearance, wall_time_s=response.wall_time_s,
                retimed=False, sampled_scene_only=True)
