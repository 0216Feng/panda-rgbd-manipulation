"""Strict independent projection of explicitly refreshed, unapplied transactions."""
from copy import deepcopy
from math import dist,isfinite,radians
import yaml
from .attachment_calibration import rotation_distance
from .execution_scene_readback import snapshot_errors
from .shared_numeric_limits import balance_at

POLICY='native_unapplied_suffix_refresh_v1'


def project(result):
    from .native_payload_calibration import measurement_errors,_held_feedback,MOTIONS
    if result.get('native_calibration_refresh_policy')!=POLICY:raise ValueError('unknown native refresh policy')
    count=result.get('native_calibration_refresh_count')
    if type(count) is not int or not 0<=count<=1:raise ValueError('refresh bound differs')
    events=result['execution_events']
    rejected=[(i,e) for i,e in enumerate(events) if e.get('event')=='native_calibration_stability_rejected']
    refreshes=[(i,e) for i,e in enumerate(events) if e.get('event')=='native_calibration_refresh']
    if count!=len(refreshes) or len(rejected)!=count:raise ValueError('refresh/rejection coverage differs')
    projected=deepcopy(result)
    if not count:return projected,[]
    ri,rejection=rejected[0];fi,refresh=refreshes[0]
    if (fi!=ri+1 or rejection['checkpoint']!='after_suffix_plan' or rejection['verified'] is not False
            or refresh['policy']!=POLICY or type(refresh['attempt']) is not int or refresh['attempt']!=1
            or refresh['checkpoint']!='after_suffix_plan' or refresh['model_applied'] is not False
            or refresh['controller_commanded'] is not False or refresh['suffix_discarded'] is not True):
        raise ValueError('refresh was not uniquely bound to an unapplied rejected suffix')
    if any(e.get('event')=='execution_scene_readback' and e.get('stage')=='calibrated attachment'
           and e.get('checkpoint')=='after_apply' for e in events[:fi]):
        raise ValueError('refresh after live model application')
    prior=refresh['prior_measurement'];current=result['native_payload_calibration']
    if (current['reference']!=prior['reference']
            or current['reference_captured_monotonic_s']!=prior['reference_captured_monotonic_s']
            or current['nominal_object_world']!=prior['nominal_object_world']):
        raise ValueError('refresh rewrote the original grasp reference')
    errors=measurement_errors(prior)
    if errors:raise ValueError('; '.join(errors))
    if rejection['reference']!=prior['sample'] or rejection['reference_feedback']!=prior['feedback']:
        raise ValueError('rejected calibration reference changed')
    if (rejection.get('diagnostic_policy')!='native_calibration_stability_observation_v1'
            or rejection.get('stage')!='calibrated attachment'
            or type(rejection.get('reference_sequence')) is not int
            or rejection['reference_sequence']!=prior['sample']['sequence']):
        raise ValueError('rejected observation identity differs')
    sample=rejection['sample'];at=rejection['observed_monotonic_s']
    _held_feedback(rejection['feedback'])
    if (sample['pose']['frame_id']!='world' or type(sample['sequence']) is not int
            or sample['sequence']<prior['sample']['sequence'] or not 0<=at-sample['received_monotonic_s']<=.15
            or at<prior['sampled_monotonic_s'] or rejection['maximum_translation_delta_m']!=.002
            or rejection['maximum_orientation_delta_rad']!=radians(1.)
            or rejection['reason']!='calibration payload moved or rotated during the transaction'):
        raise ValueError('rejected observation bounds/freshness differ')
    translation=dist([prior['sample']['pose']['position'][k] for k in 'xyz'],[sample['pose']['position'][k] for k in 'xyz'])
    angle=rotation_distance(prior['sample']['pose'],sample['pose'])
    if (any(type(rejection[k]) not in (int,float) or not isfinite(rejection[k]) for k in ('translation_delta_m','orientation_delta_rad'))
            or abs(translation-rejection['translation_delta_m'])>1e-9 or abs(angle-rejection['orientation_delta_rad'])>1e-9
            or not (translation>.002 or angle>radians(1.))):raise ValueError('no replayable geometric rejection')
    subsequent=[e['feedback'] for e in events[fi+1:] if e.get('event')=='native_calibration_stability']
    for feedback in (rejection['feedback'],current['feedback'],*subsequent):
        _held_feedback(feedback)
        if any(abs(a-b)>(.001 if i<7 else .0001) for i,(a,b) in enumerate(zip(feedback['positions'],prior['feedback']['positions']))):
            raise ValueError('robot changed across refresh')
    if (snapshot_errors(yaml.safe_load(prior['source_yaml']),yaml.safe_load(current['source_yaml']))
            or current['sample']['sequence']<=sample['sequence']
            or current['sample']['received_monotonic_s']<=sample['received_monotonic_s']
            or current['sampled_monotonic_s']<refresh['at']):raise ValueError('refresh did not acquire a new unchanged-source measurement')
    admitted=refresh['budget_admitted_at'];remaining=refresh['remaining_budget_s']
    if (any(type(v) not in (int,float) or not isfinite(v) for v in (admitted,remaining,refresh['at']))
            or not at<=admitted<=refresh['at']<=current['sampled_monotonic_s'] or not 0<remaining<=40
            or abs(balance_at(result['computation_budget'],admitted)-remaining)>1e-8):
        raise ValueError('refresh budget was reset, excluded or unbound')
    if (refresh['prior_suffix_motion_names']!=MOTIONS or refresh['prior_suffix_metrics']['completed'] is not True
            or type(refresh['prior_suffix_samples']) is not int or refresh['prior_suffix_samples']<=0
            or not 0<refresh['prior_suffix_planning_s']<=refresh['prior_suffix_planning_budget_s']<=40):
        raise ValueError('discarded suffix audit/budget evidence missing')
    metrics=refresh['prior_suffix_metrics']
    if (any(type(metrics[k]) not in (int,float) or not isfinite(metrics[k]) for k in ('planned_lift_m','place_error_m','tilt_rad','home_error_rad'))
            or metrics['planned_lift_m']<.079 or not 0<=metrics['place_error_m']<=.005
            or not 0<=metrics['tilt_rad']<=.001 or not 0<=metrics['home_error_rad']<=.001
            or type(metrics['direct_transfer_sample_count']) is not int or metrics['direct_transfer_sample_count']<=0):
        raise ValueError('discarded suffix quality or coverage differs')
    if not 0<result['native_suffix_planning_budget_s']<=remaining:
        raise ValueError('new suffix budget exceeds original remaining allowance')
    geometry=refresh['prior_suffix_geometry']
    if [e['stage'] for e in geometry]!=['lift object','lower object','retreat']:raise ValueError('discarded suffix geometry incomplete')
    for row,expected in zip(geometry,(.09,.12,.12)):
        if row['checkpoint']!='planned' or row['requested_m']!=expected or abs(row['travel_m']-expected)>.001:
            raise ValueError('discarded suffix geometry differs')
    accepted=next((i for i,e in enumerate(events[fi+1:],fi+1) if e.get('event')=='native_calibration_stability'),None)
    if accepted is None or any(e.get('event')=='controller_command' for e in events[ri+1:accepted]):
        raise ValueError('suffix commanded before refreshed confirmation')
    projected['execution_events']=[e for i,e in enumerate(projected['execution_events']) if i not in (ri,fi)]
    return projected,[prior]
