"""Explicit nominal candidate screening; calibrated execution still needs collision checks."""
from math import isfinite

POLICY='hand_payload_goal_margin_5mm_v1'
SCOPE='hand_link_and_attached_payload_world_endpoint_v1'
SPEC=dict(policy=POLICY,scope=SCOPE,minimum_margin_m=.005,changes_to_object_goal=False,
          changes_to_world_or_acm=False,calibrated_revalidation_required=True,
          full_calibration_range_robustness_guaranteed=False)


def observation(response):
    return dict(available=response.palm_goal_clearance_available,distance_m=response.palm_goal_clearance_m,
        scope=response.palm_goal_clearance_scope,robot_body=response.palm_goal_clearance_robot_body,
        world_object=response.palm_goal_clearance_world_object)


def observation_errors(value,requested,valid,mode,phase):
    try:
        if type(requested) is not bool or type(valid) is not bool or type(value['available']) is not bool:
            raise ValueError('goal-clearance boolean fields differ')
        distance=value['distance_m']
        if type(distance) not in (int,float) or not isfinite(distance):
            raise ValueError('goal clearance is nonfinite or nonnumeric')
        if not value['available']:
            if distance!=0. or value['scope'] or value['robot_body'] or value['world_object'] or requested and valid:
                raise ValueError('goal clearance is missing or invented')
        elif (not requested or mode!=1 or phase!='ATTACHED_DESCENT' or value['scope']!=SCOPE or distance< -1e-9
              or value['robot_body'] not in ('panda_hand','target_cube') or not isinstance(value['world_object'],str)
              or not value['world_object']):
            raise ValueError('goal clearance scope, pair or value differs')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['private goal clearance: '+str(error)]


def required(node,stage):
    return getattr(node,'loaded_placement_margin_policy','none')==POLICY and stage.startswith('descent_')


def grade(value):
    return dict(policy=POLICY,required_margin_m=SPEC['minimum_margin_m'],measurement=value,
                passed=value['distance_m']>=SPEC['minimum_margin_m'])


def readback_errors(task):
    if task.get('loaded_placement_margin_policy','none')=='none':return []
    try:
        if task['loaded_placement_margin_policy']!=POLICY or task['loaded_placement_margin_spec']!=SPEC:
            raise ValueError('loaded-placement margin contract differs')
        events=task['private_prediction_events'];results=task['grasp_candidate_prevalidation_results']
        selected=[r for r in results if r['candidate_id']==task['selected_grasp_candidate_id']]
        if task.get('final_state')=='SUCCESS' and (len(selected)!=1 or not selected[0]['loaded_path_valid']):
            raise ValueError('selected margin-screened loaded candidate missing')
        for result in results:
            reports=[c for c in result.get('loaded_path_checks',[]) if 'loaded_goal_margin' in c]
            for report in reports:
                sequence=report['private_prediction_sequence'];event=events[sequence-1]
                measured=event['palm_goal_clearance'];found=report['loaded_goal_margin']
                if (type(sequence) is not int or not 1<=sequence<=len(events) or event['sequence']!=sequence
                        or found!=grade(measured) or event['request']['measure_palm_goal_clearance'] is not True
                        or observation_errors(measured,event['request']['measure_palm_goal_clearance'],
                            event['source_acquisition_report']['valid'],event['mode'],event['phase'])):
                    raise ValueError('loaded goal margin is not bound to its private observation')
                if not found['passed'] and (report['success'] or result.get('loaded_path_valid')):
                    raise ValueError('insufficient margin was promoted to an eligible candidate')
            if result in selected and task.get('final_state')=='SUCCESS':
                count=task['place_descent_stage_count']
                if (type(count) is not int or not 1<=count<=256 or len(reports)!=count
                        or [r['stage'] for r in reports]!=[f'descent_{i}' for i in range(1,count+1)]
                        or any(not r['loaded_goal_margin']['passed'] for r in reports)):
                    raise ValueError('selected loaded descent margin coverage incomplete')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['loaded-placement margin evidence: '+str(error)]
