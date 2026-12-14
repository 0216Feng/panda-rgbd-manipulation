"""Home is an IK seed only; the transfer starts at the same loaded lift state."""
from copy import deepcopy
from math import isfinite

from .home_feedback import HOME
from .loaded_transfer_length_bound import GOAL_TOLERANCE_RAD
from .preclose_approach import ARM, FINGERS
from .release_first_pre_place import POLICY as RELEASE_FIRST

FIELD = 'neutral_pre_place_ik'
TIGHT_GOAL_TOLERANCE_RAD = .0005
LIFT_SEED = 'measured_lift_pre_place_retry_v1'
REACHABLE = 'nominal_reachable_pre_place_v1'
REACHABLE_SERVICE = '/evaluate_reachable_pre_place_ik'
REACHABLE_PROOF = 'bounded pre-place IK validated; not executed'


def _joints(names, positions):
    if (len(names) != 9 or set(names) != set(ARM + FINGERS) or len(positions) != 9
            or any(type(v) not in (int, float) or not isfinite(v) for v in positions)):
        raise ValueError('neutral pre-place requires nine finite Panda joints')
    return dict(zip(names, positions))


def probe(trial, *, lift_seed=False, release_seed=None):
    from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
    from .computation_budget import BudgetExceeded
    from .payload_prediction import call_prediction, prediction_request
    from .private_loaded_reverse import loaded_state

    node = trial.node
    reachable = not trial.calibrated_suffix and getattr(node,'enable_reachable_pre_place',False)
    report = trial.record('transfer')
    proof = report[FIELD] = dict(goal=deepcopy(trial.pre_place), success=False,
                                goal_tolerance_rad=TIGHT_GOAL_TOLERANCE_RAD)
    try:
        initial, payload = loaded_state(trial.state)
        seed = deepcopy(trial.state)
        if lift_seed:
            if not trial.calibrated_suffix or not node.enable_low_attitude_transfer:
                raise ValueError('lift IK seed requires a calibrated low-attitude preview')
            proof['seed_policy'] = LIFT_SEED
        elif release_seed is not None:
            if trial.calibrated_suffix or reachable:raise ValueError('conflicting release-first route')
            evidence,values=release_seed
            seed.joint_state.position=[values[k] for k in seed.joint_state.name]
            proof.update(seed_policy=RELEASE_FIRST,release_first=evidence)
        elif reachable:
            proof['seed_policy'] = REACHABLE
        else:
            seed_values = dict(zip(ARM, HOME))
            seed.joint_state.position = [seed_values.get(n, initial[n]) for n in seed.joint_state.name]
        query = prediction_request(node, seed, payload, 'ATTACHED_DESCENT', EvaluatePayloadPrediction.Request.IK)
        target = node.to_pose_stamped(trial.pre_place)
        query.header = target.header
        query.waypoints = [target.pose]
        proof['lift_joint_names'] = list(trial.state.joint_state.name)
        proof['lift_joint_positions'] = list(trial.state.joint_state.position)
        node.computation_budget.check()
    except (KeyError, ValueError, TypeError, AttributeError, BudgetExceeded) as error:
        node.finish_failed('neutral pre-place seed admission: ' + str(error))
        return

    def received(reply):
        try:
            joints = reply.solution.joint_state
            values = _joints(list(joints.name), list(joints.position))
            if any(values[n] != initial[n] for n in FINGERS) or reply.fraction != 1.:
                raise ValueError('neutral pre-place IK changed fingers or returned an incomplete goal')
            proof.update(success=True, joint_goal=[values[n] for n in ARM])
            node.private_prediction_events[proof['private_prediction_sequence'] - 1]['neutral_ik_solution'] = dict(
                name=list(joints.name), position=list(joints.position))
        except (KeyError, ValueError, TypeError, AttributeError, IndexError) as error:
            node.finish_failed('neutral pre-place seed reply: ' + str(error))
            return
        trial.checks.pop()
        trial.plan('transfer', trial.pre_place, trial.descent, node.place_transfer_max_joint_path_length,
                   joint_target=proof['joint_goal'], neutral_pre_place=proof)

    options = {'calibrated_suffix': True} if trial.calibrated_suffix else {}
    if reachable:
        options['reachable_pre_place'] = True
    call_prediction(node, query, proof, received, lambda reason: trial.reject(report, reason), **options)


def verified(report, events, *, calibrated=False):
    """Bind the selected posture to the actual IK and unchanged loaded transfer request."""
    from .open_reverse_branch import geometric_rejection
    from .calibrated_suffix import SERVICE
    from .low_attitude_transfer import SERVICE as ATTITUDE_SERVICE
    try:
        proof = report[FIELD]
        sequence = proof['private_prediction_sequence']
        if (report['stage'] != 'transfer' or report['executed'] is not False
                or report['nominal_payload_attached'] is not True
                or type(sequence) is not int or not 1 <= sequence <= len(events)):
            return False
        event = events[sequence - 1]
        request = event['request']
        goal = proof['goal']
        names = request['start_state']['joint_state']['name']
        seed = _joints(names, request['start_state']['joint_state']['position'])
        lift = _joints(proof['lift_joint_names'], proof['lift_joint_positions'])
        policy = proof.get('seed_policy')
        if (policy not in (None, LIFT_SEED, REACHABLE, RELEASE_FIRST) or policy == LIFT_SEED and not calibrated
                or policy == REACHABLE and calibrated
                or (event.get('service') == REACHABLE_SERVICE) != (policy == REACHABLE)
                or policy == REACHABLE and proof['success'] and event.get('service_reason') != REACHABLE_PROOF):
            return False
        expected_arm = [lift[n] for n in ARM] if policy in (LIFT_SEED, REACHABLE) else HOME
        if policy==RELEASE_FIRST:
            from .release_first_pre_place import confirmed
            if calibrated or event.get('service') or not confirmed(proof,events,event):return False
            expected_arm=[seed[n] for n in ARM]
        source = 'ATTACHED_TRANSFER' if calibrated else 'APPROACH_WORLD'
        if (event['sequence'] != sequence or event['executed'] is not False
                or event['mode'] != request['mode'] or event['mode'] != 0
                or event['phase'] != 'ATTACHED_DESCENT' or request['phase'] != event['phase']
                or event['source_phase'] != source or request['source_phase'] != source
                or (event.get('service') == SERVICE) != calibrated
                or [seed[n] for n in ARM] != expected_arm or any(seed[n] != lift[n] for n in FINGERS)
                or goal['frame_id'] != 'panda_link0' or request['header']['frame_id'] != goal['frame_id']
                or request['waypoints'] != [dict(position=goal['position'], orientation=goal['orientation'])]):
            return False
        if proof['success'] is False:
            return (report['success'] is False and 'private_prediction_sequence' not in report
                    and geometric_rejection(events, proof, 0, 'ATTACHED_DESCENT'))
        plan_seq = report['private_prediction_sequence']
        tolerance = proof.get('goal_tolerance_rad', GOAL_TOLERANCE_RAD)
        if 'goal_tolerance_rad' in proof and tolerance != TIGHT_GOAL_TOLERANCE_RAD:
            return False
        solved = event['neutral_ik_solution']
        result = _joints(solved['name'], solved['position'])
        if (proof['success'] is not True or event['errors'] or event['source_validation_errors']
                or event['fraction'] != 1. or event['source_acquisition_report']['valid'] is not True
                or proof['joint_goal'] != [result[n] for n in ARM]
                or any(result[n] != lift[n] for n in FINGERS)
                or type(plan_seq) is not int or not sequence < plan_seq <= len(events)):
            return False
        transfer = events[plan_seq - 1]
        plan = transfer['request']
        joint = plan['start_state']['joint_state']
        constraint, = plan['motion_plan_request']['goal_constraints']
        goals = constraint['joint_constraints']
        return (transfer['sequence'] == plan_seq and transfer['executed'] is False
                and transfer['mode'] == plan['mode'] == 2 and transfer['phase'] == plan['phase'] == 'ATTACHED_TRANSFER'
                and transfer['source_phase'] == plan['source_phase'] == source
                and (transfer.get('service') == SERVICE or
                     transfer.get('service') == ATTITUDE_SERVICE and source == 'ATTACHED_TRANSFER') == calibrated
                and transfer['source_expected'] == event['source_expected'] and plan['payload'] == request['payload']
                and _joints(joint['name'],joint['position']) == lift
                and plan['motion_plan_request']['start_state']['joint_state'] == joint
                and not constraint['position_constraints'] and not constraint['orientation_constraints']
                and not constraint['visibility_constraints']
                and [g['joint_name'] for g in goals] == list(ARM)
                and [g['position'] for g in goals] == proof['joint_goal']
                and all(g['tolerance_above'] == g['tolerance_below'] == tolerance for g in goals))
    except (KeyError, ValueError, TypeError, AttributeError, IndexError):
        return False


def readback_errors(task, enabled):
    from .shared_grasp_candidates import object_frame_candidates

    try:
        if task.get('enable_neutral_pre_place', False) is not enabled:
            raise ValueError('requested and effective option differs')
        if enabled and (task['enable_tilted_grasp_standoff'] is not True
                        or task['enable_continuous_loaded_descent'] is not True):
            raise ValueError('guarded tilted candidate route missing')
        tilted = {identifier for identifier, _, pitch, _ in object_frame_candidates() if abs(pitch) == 20.}
        rows = list(task.get('grasp_candidate_prevalidation_results', []))
        rows.extend(a['forward'] for search in task.get('open_reverse_branch_audits', [])
                    for a in search['attempts'] if a.get('forward') is not None)
        for row in rows:
            for check in row.get('loaded_path_checks') or []:
                expected = enabled and check['stage'] == 'transfer' and (
                    row.get('candidate_id') in tilted or task.get('enable_low_attitude_transfer') is True)
                if (FIELD in check) != expected:
                    raise ValueError('neutral transfer proof missing or unrequested')
                if expected and ((check[FIELD].get('seed_policy') == REACHABLE) != task.get('enable_reachable_pre_place',False)):
                    raise ValueError('nominal pre-place seed policy differs from request')
                if expected and ((check[FIELD].get('seed_policy')==RELEASE_FIRST)!=task.get('enable_release_first_pre_place',False)):
                    raise ValueError('release-first seed policy differs from request')
                if expected and check[FIELD].get('seed_policy')==RELEASE_FIRST and (
                        check[FIELD]['release_first']['required_margin']!=task['grasp_candidate_prevalidation_min_joint_limit_margin']):
                    raise ValueError('release-first joint limit margin differs')
                if expected and not verified(check, task['private_prediction_events']):
                    raise ValueError('neutral transfer did not bind the live IK response and original lift state')
        return []
    except (KeyError, ValueError, TypeError, AttributeError, IndexError) as error:
        return ['neutral pre-place: ' + str(error)]
