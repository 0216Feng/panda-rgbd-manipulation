"""Evidence for ordered, one-candidate-at-a-time first-complete screening."""
from copy import deepcopy

from .execution_scene_readback import snapshot_errors
from .shared_payload_contact import phase_errors

POLICY = 'ordered_lazy_pregrasp_v1'
PRIOR_POLICY = 'fixed_seed_candidate_pregrasp_v1'
READY_SEQUENCE = 'pregrasp_ready_scene_sequence'


def inventory_ids():
    from .shared_grasp_candidates import object_frame_candidates
    return [row[0] for row in object_frame_candidates()]


def prior_selection(prior, candidate):
    from .grip_compare_prior import choose
    choose(prior, candidate)
    identifier = candidate['candidate_id']
    return dict(policy=PRIOR_POLICY, prior_id=prior['prior_id'], candidate_id=identifier,
                grasp_pose=deepcopy(candidate['grasp_pose']),
                not_probed=[name for name in inventory_ids() if name != identifier])


def restrict_to_prior(queue, prior):
    if [candidate['candidate_id'] for _, candidate in queue] != inventory_ids():
        raise ValueError('fixed seed requires the full unmodified shared candidate inventory')
    selected, = [entry for entry in queue if entry[1]['candidate_id'] == prior['body']['candidate_id']]
    return [selected], prior_selection(prior, selected[1])


def probe_inventory(task):
    receipt = task.get('grip_compare_candidate_admission')
    restricted = task.get('grip_compare_seed_only', False)
    ranked = task.get('enable_scene_ranked_pregrasp', False)
    ranking = task.get('scene_pregrasp_ranking')
    if type(ranked) is not bool or not ranked and ranking is not None or ranked and restricted:
        raise ValueError('unexpected scene ranking evidence')
    if ranked:
        if (task.get('enable_lazy_pregrasp') is not True or task.get('grip_compare_ik_prior') is not None
                or task.get('grip_compare_prefix') is not None or receipt is not None):
            raise ValueError('scene ranking requires prior-free ordered pre-grasp')
        if ranking is None:
            if (task.get('final_state') != 'FAILED' or task.get('numeric_planning_calls')
                    or task.get('grasp_candidate_prevalidation_results') or task.get('first_complete_suffix_stop')
                    or task.get('gripper_command_history')
                    or any(e.get('controller_commanded') for e in task.get('arm_timing_events', []))):
                raise ValueError('scene-ranked work lacks its live ranking')
            return []
        from .scene_ranked_pregrasp import replay
        return replay(task, ranking)
    if type(restricted) is not bool or not restricted and receipt is not None:
        raise ValueError('unexpected fixed seed candidate evidence')
    if not restricted:
        return inventory_ids()
    if (task.get('enable_lazy_pregrasp') is not True or not task.get('grip_compare_ik_prior')
            or task.get('grip_compare_prefix') is None):
        raise ValueError('fixed seed requires ordered execution with its comparison fixtures')
    if receipt is None:
        if (task.get('final_state') != 'FAILED' or task.get('numeric_planning_calls')
                or task.get('grasp_candidate_prevalidation_results') or task.get('first_complete_suffix_stop')
                or task.get('gripper_command_history')
                or any(e.get('controller_commanded') for e in task.get('arm_timing_events', []))):
            raise ValueError('fixed seed work lacks its live candidate admission')
        return []
    candidate = dict(candidate_id=receipt['candidate_id'], grasp_pose=receipt['grasp_pose'])
    if receipt != prior_selection(task['grip_compare_ik_prior'], candidate):
        raise ValueError('fixed seed candidate admission evidence differs')
    if any(a['candidate']['grasp_pose'] != receipt['grasp_pose']
           or a['candidate']['candidate_id'] != receipt['candidate_id']
           for a in task.get('open_reverse_branch_audits', [])):
        raise ValueError('fixed seed candidate differs from the reverse-branch audit')
    return [candidate['candidate_id']]


def _ready(event, sequence):
    if (event['sequence'] != sequence or event['phase'] != 'READY_WORLD'
            or event['apply_acknowledged'] is not True or event['errors']
            or phase_errors(event['observed'], 'READY_WORLD')
            or snapshot_errors(event['expected'], event['observed'])):
        raise ValueError('pre-grasp probe lacks its acknowledged READY_WORLD scene')


def ready_sequence(session):
    if session is None or session.busy or session.phase != 'READY_WORLD' or not session.events:
        raise ValueError('pre-grasp probe requires a settled READY_WORLD scene')
    event = session.events[-1]
    sequence = len(session.events)
    _ready(event, sequence)
    if session.expected != event['expected']:
        raise ValueError('pre-grasp probe scene ownership differs')
    return sequence


def readback_errors(task, enabled):
    from .grasp_selection_bias import NOT_EVALUATED
    try:
        ids = probe_inventory(task)
        if task.get('enable_lazy_pregrasp', False) is not enabled:
            raise ValueError('requested and effective options differ')
        calls = task.get('numeric_planning_calls', [])
        stop = task.get('first_complete_suffix_stop') or {}
        if not enabled:
            if stop.get('policy') == POLICY or any(READY_SEQUENCE in call for call in calls):
                raise ValueError('unexpected ordered lazy pre-grasp records')
            return []
        if task['enable_neutral_pre_place'] is not True:
            raise ValueError('guarded neutral pre-place is required')
        probes = [call for call in calls if 'pregrasp_probe' in call]
        if len(probes) > len(ids) or [c['pregrasp_probe'] for c in probes] != [
                dict(round=1, candidate_id=identifier) for identifier in ids[:len(probes)]]:
            raise ValueError('pre-grasp requests are not an ordered prefix')
        rows = task['grasp_candidate_prevalidation_results']
        if [r['candidate_id'] for r in rows] != ids[:len(rows)]:
            raise ValueError('candidate results do not preserve inventory order')
        attempted = [r for r in rows if r.get('evaluation') != NOT_EVALUATED]
        if (len(attempted) > len(probes) or rows[:len(attempted)] != attempted
                or any(READY_SEQUENCE in c and 'pregrasp_probe' not in c for c in calls)):
            raise ValueError('candidate probes and terminal records disagree')
        scenes = task['payload_contact_events']
        predictions = task['private_prediction_events']
        ready = []
        for c in probes:
            sequence = c[READY_SEQUENCE]
            if type(sequence) is not int or not 1 <= sequence <= len(scenes):
                raise ValueError('pre-grasp scene sequence invalid')
            _ready(scenes[sequence - 1], sequence)
            ready.append(sequence)
        if ready != sorted(ready):
            raise ValueError('pre-grasp scene order reversed')
        for i, row in enumerate(attempted):
            check = row.get('preclose_approach_check')
            if check is None:
                continue
            sequence = check['private_prediction_sequence']
            if type(sequence) is not int or not 1 <= sequence <= len(predictions):
                raise ValueError('preclose sequence invalid')
            event = predictions[sequence - 1]
            owner = event['source_scene_event_sequence']
            if (type(owner) is not int or not ready[i] < owner <= len(scenes)
                    or i+1 < len(ready) and owner >= ready[i+1]
                    or event['source_phase'] != 'APPROACH_WORLD' or scenes[owner-1]['phase'] != 'APPROACH_WORLD'
                    or event['source_expected'] != scenes[owner-1]['expected']):
                raise ValueError('candidate suffix did not precede the next READY_WORLD probe')
        if stop:
            selected = stop['completed_index']
            if (stop['policy'] != POLICY or type(selected) is not int or not 0 <= selected < len(ids)
                    or stop['inventory'] != ids or len(probes) != len(attempted) or len(probes) != selected+1
                    or stop['candidate_id'] != ids[selected] or stop['not_evaluated'] != ids[selected+1:]
                    or len(rows) != len(ids) or any(r.get('feasible') is not False
                        or r.get('evaluation') != NOT_EVALUATED or 'preclose_approach_check' in r
                        for r in rows[selected+1:])):
                raise ValueError('ordered stop or unprobed tail evidence differs')
        elif len(rows) != len(attempted) or task.get('final_state') == 'SUCCESS':
            raise ValueError('unprobed candidate labels lack an accepted stop')
        return []
    except (KeyError, ValueError, TypeError, AttributeError, IndexError) as error:
        return ['ordered lazy pre-grasp: '+str(error)]
