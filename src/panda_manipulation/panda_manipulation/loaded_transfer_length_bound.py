"""Necessary Euclidean path-length bound for private joint-goal transfer."""

from math import isfinite, sqrt


POLICY = 'loaded_transfer_goal_interval_bound_v1'
FIELD = 'transfer_length_bound_rejection'
GOAL_TOLERANCE_RAD = .002
ROUNDING_GUARD_RAD = 1e-9


def witness(names, positions, target, limit):
    from .private_loaded_reverse import ARM, FINGERS

    if (len(names) != 9 or set(names) != set(ARM + FINGERS) or len(positions) != 9 or len(target) != 7
            or any(type(v) not in (int, float) or not isfinite(v) for v in [*positions, *target, limit])
            or limit <= 0):
        raise ValueError('invalid private transfer length-bound inputs')
    values = dict(zip(names, positions))
    start = [values[name] for name in ARM]
    # Every admissible endpoint lies in the joint tolerance box.
    distance = sqrt(sum(max(0., q - GOAL_TOLERANCE_RAD - p, p - (q + GOAL_TOLERANCE_RAD)) ** 2
                        for p, q in zip(start, target)))
    return dict(policy=POLICY, joint_names=ARM[:], start_positions=start, goal_positions=list(target),
                goal_tolerance_rad=GOAL_TOLERANCE_RAD, lower_bound_rad=distance, path_limit_rad=limit)


def request_witness(request, state, target, limit):
    from .private_loaded_reverse import ARM

    if len(request.goal_constraints) != 1:
        raise ValueError('private transfer bound requires one joint goal')
    goal = request.goal_constraints[0]
    joints = goal.joint_constraints
    if (request.group_name != 'panda_arm' or goal.position_constraints or goal.orientation_constraints
            or goal.visibility_constraints or [j.joint_name for j in joints] != ARM
            or [j.position for j in joints] != list(target)
            or any(j.tolerance_above != GOAL_TOLERANCE_RAD or j.tolerance_below != GOAL_TOLERANCE_RAD for j in joints)
            or request.start_state.joint_state != state.joint_state):
        raise ValueError('private transfer request differs from the bound joint goal')
    return witness(list(state.joint_state.name), list(state.joint_state.position), target, limit)


def exceeds(value):
    return value['lower_bound_rad'] > value['path_limit_rad'] + ROUNDING_GUARD_RAD


def valid_rejection(checks, limit, binding):
    from .private_loaded_reverse import ARM

    try:
        names, positions, branch = binding
        report, = checks
        if (report['stage'] != 'transfer' or report['success'] is not False or report['executed'] is not False
                or report['nominal_payload_attached'] is not True or branch['reverse_valid'] is not True
                or branch['pre_grasp_joint_names'] != ARM or any(key in report for key in (
                    'private_prediction_sequence', 'moveit_error_code', 'joint_path_length_rad', 'quality_rejection'))):
            return False
        expected = witness(names, positions, branch['pre_grasp_joint_positions'], limit)
        return report[FIELD] == expected and exceeds(expected)
    except (ValueError, KeyError, TypeError, OverflowError):
        return False


def verify_readback(task, probes, measured, executions):
    """Bind skips to their owning nominal or measured probe, including failed attempts."""
    def check(probe, attempt, outcome):
        checks = attempt['checks']
        seed = attempt['seed_index']
        if type(seed) is not int or not 0 <= seed < len(probe['reports']):
            raise ValueError('private transfer bound seed index invalid')
        branch = probe['reports'][seed]
        binding = (probe['initial_joint_names'], probe['initial_joint_positions'], branch)
        if (branch['seed_index'] != seed or probe['completed'] is not True or attempt[outcome] is not False
                or not valid_rejection(checks, task['place_transfer_max_joint_path_length'], binding)):
            raise ValueError('private transfer bound is not a proven owned rejection')

    rows = list(task.get('grasp_candidate_prevalidation_results', []))
    rows += [attempt['forward'] for audit in task.get('open_reverse_branch_audits', []) for attempt in audit['attempts']
             if attempt.get('forward') is not None]
    for row in rows:
        for aggregate in row.get('loaded_path_checks', []):
            if aggregate['stage'] != 'private_reverse_place_branch':
                continue
            for attempt in aggregate.get('attempts', []):
                if not any(FIELD in report for report in attempt['checks']):
                    continue
                index = aggregate['probe_audit_index']
                if type(index) is not int or not 0 <= index < len(probes):
                    raise ValueError('private transfer bound nominal probe index invalid')
                probe = probes[index]
                if (probe['scope'] != 'nominal_precheck' or probe['candidate_id'] != row['candidate_id']
                        or aggregate['seed_checks'] != probe['reports'] or attempt['executed'] is not False):
                    raise ValueError('private transfer bound nominal owner differs')
                check(probe, attempt, 'success')
    for execution in executions:
        for attempt in execution['branches']:
            if not any(FIELD in report for report in attempt['checks']):
                continue
            if len(measured) != 1 or attempt['transfer_commanded'] is not False:
                raise ValueError('private transfer bound measured owner differs')
            check(measured[0], attempt, 'passed')
