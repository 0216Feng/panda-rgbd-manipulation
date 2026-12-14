"""Source acquisition evidence, separate from IK/path feasibility."""
from math import isfinite

from .execution_scene_readback import snapshot_errors
from .shared_payload_contact import phase_errors

POLICY = 'authoritative_scene_snapshot_v1'
SPEC = dict(policy=POLICY, service='/get_planning_scene', components=1023,
            source_wall_budget_s=2.0, prediction_wall_budget_s=6.0,
            full_scene_required=True, cache_fallback=False, global_scene_modified=False)
TRANSFER_CAPACITY_STAGE = 'path_validation_capacity'
TRANSFER_CAPACITY_REASON = 'private transfer path validation sample capacity exceeded'
RETURNED_FAILURE_STAGES = {'start_state', 'ik', 'cartesian', 'planning', 'path_validation', TRANSFER_CAPACITY_STAGE,
                           'release_start_clearance'}


def reachable_seed_failure(service,mode,source,phase,reason,fraction):
    from .neutral_pre_place import REACHABLE_SERVICE
    prefix='bounded pre-place contact: '
    pair=reason[len(prefix):].split('/') if isinstance(reason,str) and reason.startswith(prefix) else []
    return (service==REACHABLE_SERVICE and type(mode) is int and mode==0 and source=='APPROACH_WORLD'
            and phase=='ATTACHED_DESCENT' and fraction==0.
            and (reason=='bounded pre-place pose unreachable' or len(pair)>=2 and all(pair)))


def acquisition_errors(value, *, seed_refused=False):
    try:
        if (value['source_acquisition'] != POLICY or value['source_snapshot_received'] is not True
                or value['source_is_diff'] is not False
                or type(value['source_components']) is not int or value['source_components'] != SPEC['components']):
            raise ValueError('full authoritative scene was not acquired')
        elapsed = value['source_acquisition_wall_s']
        if type(elapsed) not in (int, float) or not isfinite(elapsed) or not 0 <= elapsed <= 2:
            raise ValueError('source acquisition exceeded its wall budget')
        budget = value['planning_budget_s']
        if type(budget) not in (int, float) or not isfinite(budget) or not 0 <= budget <= 5:
            raise ValueError('planning budget is unbounded or nonfinite')
        stage = value['failure_stage']
        if (value['valid'] is True and stage != '' or
                value['valid'] is False and stage not in RETURNED_FAILURE_STAGES
                and not (seed_refused and stage=='pre_place_seed') or
                type(value['valid']) is not bool):
            raise ValueError('server rejected source/request or returned an invalid failure stage')
        return []
    except (ValueError, KeyError, TypeError, AttributeError):
        return ['authoritative scene acquisition or server provenance invalid']


def transfer_capacity_errors(audit, *, mode, phase, source_phase, fraction, wall_s, reason):
    if audit.get('failure_stage') != TRANSFER_CAPACITY_STAGE:
        return []
    if (type(mode) is int and mode == 2 and phase == 'ATTACHED_TRANSFER'
            and source_phase in ('APPROACH_WORLD', 'ATTACHED_TRANSFER') and audit.get('valid') is False
            and type(fraction) in (int,float) and fraction == 1. and reason == TRANSFER_CAPACITY_REASON
            and type(audit.get('planning_budget_s')) in (int,float) and 0 < audit['planning_budget_s'] <= 5.
            and type(wall_s) in (int,float) and 0 <= wall_s < SPEC['prediction_wall_budget_s']):
        return []
    return ['invalid private transfer sample-cap evidence']


def readback_errors(result):
    if result.get('private_prediction_source_policy') != POLICY:
        return ['private prediction source evidence: policy missing or differs']
    events = result.get('private_prediction_events')
    scene_events = result.get('payload_contact_events', [])
    if not isinstance(events, list) or not 1 <= len(events) <= 256:
        return ['private prediction source evidence: bounded source observations missing']
    errors = []
    for index, event in enumerate(events):
        try:
            owner = event['source_scene_event_sequence']
            if (type(owner) is not int or not 1 <= owner <= len(scene_events)
                    or event['sequence'] != index+1 or type(event['sequence']) is not int
                    or event['executed'] is not False):
                raise ValueError('source observation ownership or request ordering differs')
            phase = scene_events[owner-1]
            if (phase['sequence'] != owner or phase['phase'] != event['source_phase']
                    or phase['apply_acknowledged'] is not True or phase['errors'] != []
                    or event['source_expected'] != phase['expected']):
                raise ValueError('source observation is not bound to acknowledged phase evidence')
            seed_refused=reachable_seed_failure(event.get('service'),event['mode'],event['source_phase'],event['phase'],
                event['errors'][0] if len(event.get('errors',[]))==1 else None,event['fraction']) if (
                    event['source_acquisition_report'].get('failure_stage')=='pre_place_seed') else False
            if seed_refused and (result.get('enable_reachable_pre_place') is not True or
                    event['request']['source_phase']!=event['source_phase'] or event['request']['phase']!=event['phase']):
                raise ValueError('pre-place seed scope differs from nominal request')
            found = (acquisition_errors(event['source_acquisition_report'],seed_refused=seed_refused)
                     + snapshot_errors(event['source_expected'], event['source'])
                     + phase_errors(event['source'], event['source_phase']))
            audit, request = event['source_acquisition_report'], event['request']
            mode, budget, elapsed = event['mode'], audit['planning_budget_s'], event['wall_time_s']
            if audit['failure_stage']==TRANSFER_CAPACITY_STAGE:
                returned=event['errors']
                found+=transfer_capacity_errors(audit,mode=mode,phase=request['phase'],source_phase=request['source_phase'],
                    fraction=event['fraction'],wall_s=elapsed,reason=returned[0] if len(returned)==1 else None)
                if request['phase']!=event['phase'] or request['source_phase']!=event['source_phase']:
                    raise ValueError('sample-cap request scope differs from its captured phase')
            if (type(mode) is not int or mode not in (0, 1, 2) or request['mode'] != mode
                    or type(elapsed) not in (int, float) or not isfinite(elapsed)
                    or not audit['source_acquisition_wall_s'] <= elapsed <= 6.15
                    or mode != 2 and budget != 0
                    or mode == 2 and (budget > request['motion_plan_request']['allowed_planning_time']
                                     or audit['valid'] and budget <= 0)):
                raise ValueError('source/planning wall budgets or request binding differ')
            if found or event['source_validation_errors'] != found:
                raise ValueError('; '.join(found or ['source validation labels differ']))
            if 'cartesian_diagnostics' in event:
                from .prediction_diagnostics import errors as diagnostic_errors
                diagnostics=diagnostic_errors(event['cartesian_diagnostics'],mode)
                if diagnostics or event.get('diagnostic_validation_errors')!=diagnostics:
                    raise ValueError('; '.join(diagnostics or ['Cartesian diagnostic validation labels differ']))
            if 'palm_goal_clearance' in event:
                from .loaded_placement_margin import observation_errors
                clearance=observation_errors(event['palm_goal_clearance'],request.get('measure_palm_goal_clearance',False),
                    audit['valid'],mode,event['phase'])
                if clearance or event.get('goal_clearance_validation_errors')!=clearance:
                    raise ValueError('; '.join(clearance or ['goal clearance validation labels differ']))
            from .nominal_release_clearance import STAGE, errors as release_errors
            from .calibrated_suffix import SERVICE
            if (STAGE in event or 'measure_release_start_clearance' in request
                    or 'release_start_validation_errors' in event or audit['failure_stage'] == STAGE):
                release_source = ('ATTACHED_TRANSFER' if event.get('service') == SERVICE else 'APPROACH_WORLD')
                required = ((result.get('enable_continuous_loaded_descent') is True or result.get('model_palm_clearance') is True) and mode == 2
                            and event['source_phase'] == release_source and event['phase'] == 'RELEASED_CLEARANCE')
                if request.get('measure_release_start_clearance', False) is not required:
                    raise ValueError('nominal release start clearance request does not match the guarded route')
                found = release_errors(event)
                if found or event.get('release_start_validation_errors') != found:
                    raise ValueError('; '.join(found or ['release start clearance validation labels differ']))
            if 'ik_diagnostics' in event:
                from .prediction_ik_diagnostics import errors as ik_errors
                diagnostics = ik_errors(event['ik_diagnostics'], mode, audit)
                if diagnostics or event.get('ik_diagnostic_validation_errors') != diagnostics:
                    raise ValueError('; '.join(diagnostics or ['IK diagnostic validation labels differ']))
            if 'ik_consistency' in event:
                from .ik_consistency import errors as consistency_errors
                if request.get('ik_joint7_consistency_rad',0.) and 'ik_diagnostics' not in event:
                    raise ValueError('positive consistency requires separate IK callback observation')
                consistency=consistency_errors(event['ik_consistency'],request,audit,
                    event.get('ik_diagnostics',{}).get('available',False),model=result.get('wrist_seed_model'))
                if consistency or event.get('ik_consistency_validation_errors')!=consistency:
                    raise ValueError('; '.join(consistency or ['IK consistency validation labels differ']))
        except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
            errors.append(f'private prediction source evidence {index+1}: {error}')
    return errors
