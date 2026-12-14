"""One explicit post-lift owned calibration; no physical pose or controller writer."""
from copy import deepcopy
from math import dist, radians, sin, sqrt
import time

from .attachment_calibration import FULL_POSE_POLICY, proposal_errors, rotation_distance, xyz
from .computation_budget import BudgetExceeded
from .execution_scene_readback import snapshot_errors

POLICY = 'python_post_lift_owned_refresh_v1'
BOX = [.05, .05, .08]
RADIUS = sqrt(sum((value/2.)**2 for value in BOX))
SPEC = dict(policy=POLICY,maximum_refreshes=1,minimum_measured_lift_m=.05,
    box_dimensions_m=BOX,corner_radius_m=RADIUS,
    reference_translation_envelope_m=.002,reference_rotation_envelope_rad=radians(1.),
    maximum_corner_displacement_m=.002+2.*RADIUS*sin(radians(1.)/2.),
    original_budget_s=40.,physical_object_written=False,controller_commanded=False,
    desired_object_goal_changed=False,measured_full_suffix_required=True)


def spec_matches(value):
    return (isinstance(value,dict) and value==SPEC
        and all(type(value.get(key)) is type(expected) for key,expected in SPEC.items()))


def correction_measurement(prior, current):
    errors = proposal_errors(prior)+proposal_errors(current)
    if errors:
        raise ValueError('; '.join(errors))
    if (prior['policy']!=FULL_POSE_POLICY or current['policy']!=FULL_POSE_POLICY
            or prior['reference']!=current['reference']
            or prior['nominal_object_pose']!=current['nominal_object_pose']
            or prior['measured_object_in_hand_pose']!=current['nominal_object_in_hand_pose']):
        raise ValueError('post-lift refresh changed its original reference or model chain')
    old, new = prior['observation'], current['observation']
    if (new['observed_monotonic_s']<=old['observed_monotonic_s']
            or new['sample']['sequence']<=old['sample']['sequence']
            or new['sample']['received_monotonic_s']<=old['sample']['received_monotonic_s']):
        raise ValueError('post-lift refresh needs a newer physical observation')
    probe = current['probe']
    if (probe['minimum_lift_m']!=SPEC['minimum_measured_lift_m']
            or probe['initial_z']!=current['reference']['sample']['pose']['position']['z']):
        raise ValueError('post-lift refresh lacks the original-reference full lift')
    translation = dist(xyz(prior['measured_object_in_hand_pose']),xyz(current['measured_object_in_hand_pose']))
    angle = rotation_distance(prior['measured_object_in_hand_pose'],current['measured_object_in_hand_pose'])
    surface = translation+2.*RADIUS*sin(angle/2.)
    return dict(translation_m=translation,rotation_rad=angle,corner_displacement_bound_m=surface,
        maximum_corner_displacement_m=SPEC['maximum_corner_displacement_m'],
        admitted=translation<=SPEC['reference_translation_envelope_m'] and surface<=SPEC['maximum_corner_displacement_m'])


def correction(prior,current):
    value=correction_measurement(prior,current)
    if not value['admitted']:
        raise ValueError('post-lift correction exceeds the original combined corner-motion envelope')
    return value


def selected_calibration(events, policy='none', audits=()):
    calibrations = [event for event in events if 'calibration' in event]
    if policy=='none':
        if audits or len(calibrations)!=1:
            raise ValueError('private execution requires one acknowledged calibration without refresh')
    elif policy==POLICY:
        if len(audits)!=1 or len(calibrations)!=2 or audits[0].get('completed') is not True:
            raise ValueError('post-lift refresh requires exactly one completed extra calibration')
        audit = audits[0]
        if (audit['policy']!=POLICY or not spec_matches(audit['spec']) or audit['model_written'] is not True
                or audit.get('errors')!=[] or audit.get('model_write_requested') is not True
                or any(type(audit[key]) is not int or audit[key]<1
                    for key in ('initial_calibration_sequence','update_calibration_sequence'))
                or audit['initial_calibration_sequence']!=calibrations[0]['sequence']
                or audit['update_calibration_sequence']!=calibrations[1]['sequence']
                or audit['correction']!=correction(calibrations[0]['calibration'],calibrations[1]['calibration'])
                or audit['proposal']!=calibrations[1]['calibration']):
            raise ValueError('post-lift refresh model/transaction provenance differs')
    else:
        raise ValueError('unknown post-lift refresh policy')
    if any(event['phase']!='ATTACHED_LIFT' or event.get('apply_acknowledged') is not True
           or event.get('errors')!=[] or event['calibration']['policy']!=FULL_POSE_POLICY for event in calibrations):
        raise ValueError('owned calibration acknowledgement/phase differs')
    return calibrations[-1]['calibration']


def start(node, complete):
    from .attachment_calibration import observe, proposal, scene_with_pose
    from .payload_settling import observe as observe_settling, measurement_bridge
    if not node.active:return
    events = node.post_lift_refresh_events
    if events:
        node.finish_failed('post-lift refresh cannot restart');return
    audit = dict(policy=POLICY,spec=deepcopy(SPEC),completed=False,model_written=None,model_write_requested=False,errors=[])
    events.append(audit)

    def failed(reason):
        audit['errors'].append(str(reason))
        if node.active:node.finish_failed('post-lift refresh: '+str(reason))

    try:
        if (getattr(node,'post_lift_refresh_policy','none')!=POLICY
                or node.owned_attachment_calibration_policy!=FULL_POSE_POLICY
                or node.calibration_sampling_policy!='shared_measured_fk_sampling_v2'
                or node.payload_settling_policy!='shared_payload_settling_reset_v2'
                or (node.loaded_reverse_branch_policy!='private_loaded_reverse_seed_v1'
                    and getattr(node,'enable_calibrated_suffix',False) is not True)
                or not node.execute_trajectories or node.visualize_only_execution
                or node.payload_place_compensation_applied or node.loaded_reverse_execution_audits):
            raise ValueError('refresh requires the unplanned private loaded execution boundary')
        session = node.payload_contact_session
        if session.phase!='ATTACHED_LIFT' or session.busy:
            raise ValueError('refresh requires stationary attached-lift ownership')
        prior = selected_calibration(session.events)
        if node.owned_attachment_calibration_reference!=prior['reference']:
            raise ValueError('original calibration reference changed')
        old_model = deepcopy(node.candidate['object_in_hand_pose'])
        nominal = deepcopy(node.candidate['object_pose'])
        place = deepcopy(node.candidate['place_pose'])
        if old_model!=prior['measured_object_in_hand_pose'] or nominal!=prior['nominal_object_pose']:
            raise ValueError('candidate changed the acknowledged initial calibration')
        before = deepcopy(session.expected)
        if snapshot_errors(scene_with_pose(before,old_model),before):
            raise ValueError('current owner does not contain the acknowledged model')
        body = before['robot_state']['attached_collision_objects'][0]['object']
        if len(body['primitives'])!=1 or body['primitives'][0]['type']!=1 or body['primitives'][0]['dimensions']!=BOX:
            raise ValueError('corner envelope requires the original Panda target box')
        commands = [(i,event) for i,event in enumerate(node.arm_timing_events) if event.get('controller_commanded')]
        lift_index,lift = commands[-1]
        if (lift['step']!='cartesian_lift' or lift.get('executed') is not True or lift.get('error_code')!=1
                or lift['phase']!='ATTACHED_LIFT' or lift.get('errors')!=[]
                or snapshot_errors(before,lift['source_observed'])):
            raise ValueError('refresh requires the successfully executed unchanged-source main lift')
        steps = [i for i,step in enumerate(node.steps) if step['step']=='cartesian_lift' and step['success'] is True]
        if len(steps)!=1:raise ValueError('main lift completion is missing or repeated')
        remaining = node.computation_budget.admit('post_lift_owned_refresh')
        audit.update(initial_calibration_sequence=next(e['sequence'] for e in session.events if 'calibration' in e),
            source_event_sequence=session.events[-1]['sequence'],source_expected=before,
            old_model=old_model,nominal_object_pose=nominal,original_place_pose=place,original_reference=deepcopy(prior['reference']),
            lift_timing_index=lift_index,lift_step_index=steps[0],remaining_original_budget_s=remaining,
            budget_admitted_at=node.computation_budget.events[-1]['monotonic_s'])
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,StopIteration,BudgetExceeded) as error:
        failed(error);return

    def require_source():
        node.computation_budget.check()
        if (session.phase!='ATTACHED_LIFT' or session.busy
                or session.events[-1]['sequence']!=audit['source_event_sequence']
                or snapshot_errors(before,session.expected)
                or node.candidate['object_in_hand_pose']!=old_model or node.candidate['object_pose']!=nominal
                or node.candidate['place_pose']!=place or node.payload_place_compensation_applied
                or node.loaded_reverse_execution_audits
                or node.owned_attachment_calibration_reference!=prior['reference']):
            raise ValueError('owner/candidate/reference changed during post-lift observation')

    def settled(event):
        if not node.active:return
        try:
            require_source()
            audit['settling_event_index']=len(node.payload_settling_events)-1
            audit['settling']=deepcopy(event)
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
            failed(error);return
        observe(node,'panda_link0',proposed,failed)

    def proposed(observation):
        if not node.active:return
        audit['observation']=deepcopy(observation)
        try:
            require_source()
            if observation['observed_monotonic_s']<audit['budget_admitted_at']:
                raise ValueError('refresh observation predates admission')
            measurement_bridge(audit['settling'],observation['sample'],observation['feedback'],observation['observed_monotonic_s'])
            initial = prior['reference']['sample']['pose']['position']['z']
            current = observation['sample']['pose']['position']['z']
            probe = dict(initial_z=initial,current_z=current,delta_m=current-initial,
                minimum_lift_m=SPEC['minimum_measured_lift_m'])
            value = proposal(nominal,old_model,prior['reference'],observation,probe,policy=FULL_POSE_POLICY)
            audit['proposal']=deepcopy(value)
            audit['correction_measurement']=correction_measurement(prior,value)
            audit['correction']=correction(prior,value)
            audit['model_write_requested']=True
            session.calibrate_attachment(value,committed,
                lambda success,failure:observe(node,'panda_link0',success,failure))
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
            failed(error)

    def committed():
        if not node.active:return
        try:
            node.computation_budget.check()
            value = audit['proposal'];event = session.events[-1]
            if (node.candidate['object_in_hand_pose']!=old_model or node.candidate['object_pose']!=nominal
                    or node.candidate['place_pose']!=place or node.payload_place_compensation_applied
                    or node.loaded_reverse_execution_audits or session.phase!='ATTACHED_LIFT' or session.busy
                    or node.owned_attachment_calibration_reference!=prior['reference']
                    or event['sequence']!=audit['source_event_sequence']+1 or event.get('calibration')!=value
                    or event.get('apply_acknowledged') is not True or event.get('errors')!=[]
                    or snapshot_errors(scene_with_pose(before,value['measured_object_in_hand_pose']),session.expected)):
                raise ValueError('refresh commit lost its owned model/source binding')
            audit.update(completed=True,model_written=True,update_calibration_sequence=event['sequence'])
            node.candidate['object_in_hand_pose']=deepcopy(value['measured_object_in_hand_pose'])
            node.publish_active_candidate()
            node.record_step('post_lift_owned_refresh',True,'one owned model update; complete measured suffix still required')
            complete()
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
            failed(error)

    observe_settling(node,settled,failed)


def readback_errors(task):
    try:
        policy = task.get('post_lift_refresh_policy','none')
        audits = task.get('post_lift_refresh_events',[])
        if policy=='none':
            if audits:raise ValueError('unrequested post-lift model activity')
            return []
        if policy!=POLICY or not spec_matches(task.get('post_lift_refresh_spec')) or len(audits)>1:
            raise ValueError('post-lift policy or one-shot bound differs')
        required=dict(loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',
            owned_attachment_calibration_policy=FULL_POSE_POLICY,calibration_sampling_policy='shared_measured_fk_sampling_v2',
            payload_settling_policy='shared_payload_settling_reset_v2',execute_trajectories=True,
            visualize_only_execution=False,use_ompl_for_place=True,use_cartesian_pre_place_transfer=False)
        if task.get('enable_calibrated_suffix') is True:
            required.update(loaded_reverse_branch_policy='none',use_cartesian_pre_place_transfer=True,
                            enable_lazy_pregrasp=True,enable_continuous_loaded_descent=True)
        if any(type(task.get(key)) is not type(value) or task.get(key)!=value for key,value in required.items()):
            raise ValueError('refresh execution/calibration route differs')
        for audit in audits:
            if audit['policy']!=POLICY or not spec_matches(audit['spec']):
                raise ValueError('post-lift audit contract differs')
            if 'correction_measurement' in audit:
                initial=task['payload_contact_events'][audit['initial_calibration_sequence']-1]['calibration']
                measured=correction_measurement(initial,audit['proposal'])
                if measured!=audit['correction_measurement'] or not measured['admitted'] and (
                        audit.get('model_write_requested') is not False or audit['completed']):
                    raise ValueError('rejected corner correction was changed or applied')
            if audit['completed']:
                from .attachment_calibration import event_errors
                from .payload_settling import measurement_bridge
                from .shared_numeric_limits import balance_at
                selected_calibration(task['payload_contact_events'],policy,audits)
                if any(type(audit[key]) is not int or audit[key]<0 for key in
                        ('lift_timing_index','lift_step_index','settling_event_index')):
                    raise ValueError('refresh observation indices are invalid')
                first = task['payload_contact_events'][audit['initial_calibration_sequence']-1]
                updated = task['payload_contact_events'][audit['update_calibration_sequence']-1]
                if (updated['sequence']!=audit['source_event_sequence']+1 or event_errors(updated,audit['source_expected'])
                        or first['calibration']['reference']!=audit['original_reference']
                        or audit['old_model']!=first['calibration']['measured_object_in_hand_pose']
                        or audit['settling']!=task['payload_settling_events'][audit['settling_event_index']]):
                    raise ValueError('post-lift transaction/reference/settling differs')
                if not (0<audit['remaining_original_budget_s']<=40.
                        and audit['budget_admitted_at']<=audit['settling']['started_monotonic_s']
                        <=audit['settling']['completed_monotonic_s']<=updated['started_monotonic_s']):
                    raise ValueError('refresh budget/observation/transaction ordering differs')
                lift = task['arm_timing_events'][audit['lift_timing_index']]
                step = task['steps'][audit['lift_step_index']]
                if (lift['step']!='cartesian_lift' or lift['executed'] is not True or lift['controller_commanded'] is not True
                        or lift.get('errors')!=[]
                        or lift['error_code']!=1 or step['step']!='cartesian_lift' or step['success'] is not True
                        or snapshot_errors(audit['source_expected'],lift['source_observed'])):
                    raise ValueError('refresh lacks its executed main lift')
                value = updated['calibration'];observation = value['observation']
                measurement_bridge(audit['settling'],observation['sample'],observation['feedback'],observation['observed_monotonic_s'])
                if abs(balance_at(task['computation_budget'],audit['budget_admitted_at'])-audit['remaining_original_budget_s'])>1e-8:
                    raise ValueError('post-lift original budget was reset or unbound')
                spent=balance_at(task['computation_budget'],audit['budget_admitted_at'])-balance_at(
                    task['computation_budget'],updated['completed_monotonic_s'])
                if abs(spent-(updated['completed_monotonic_s']-audit['budget_admitted_at']))>1e-8:
                    raise ValueError('post-lift observation/model update was excluded from the original budget')
        if task.get('final_state')=='SUCCESS' and (len(audits)!=1 or not audits[0]['completed']):
            raise ValueError('successful refreshed task lacks the one completed update')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,StopIteration,OverflowError) as error:
        return ['post-lift refresh evidence: '+str(error)]
