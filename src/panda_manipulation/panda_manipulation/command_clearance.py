"""Finite effective-ACM active-arm/world distances, not self or continuous clearance."""
from math import isfinite
from sys import float_info
from .shared_arm_timing import PHASE_SCALES
POLICY='phase_world_clearance_v1'
SCOPE='active_arm_world_effective_phase_acm'


def validate_policy(value):
    if value not in ('none',POLICY):raise ValueError('unknown command clearance policy')
    return value


def response_report(response):
    return dict(policy=response.command_clearance_policy,scope=SCOPE,sampling_rule='python_joint_distance_0.02',minimum_world_clearance_m=response.minimum_world_clearance_m,
        sample_index=response.clearance_sample_index,samples=response.clearance_samples,
        robot_body=response.clearance_robot_body,world_object=response.clearance_world_object,wall_time_s=response.clearance_wall_time_s)


def metric_errors(value,expected_samples=None):
    try:
        if value['policy']!=POLICY or value['scope']!=SCOPE or value['sampling_rule'] not in (
                'native_joint_step_0.01','python_joint_distance_0.02','transfer_spline_knots_and_midpoints_v1'):
            raise ValueError('distance policy/scope differs')
        for key in ('minimum_world_clearance_m','wall_time_s'):
            if type(value[key]) not in (int,float) or not isfinite(value[key]):raise ValueError('distance evidence nonfinite')
        if value['minimum_world_clearance_m']==float_info.max or value['minimum_world_clearance_m'] < -1e-9 or not 0<=value['wall_time_s']<=6.:
            raise ValueError('signed penetration or wall allowance exceeded')
        if (type(value['samples']) is not int or not 1<=value['samples']<=4096 or type(value['sample_index']) is not int
                or not 0<=value['sample_index']<value['samples']
                or expected_samples is not None and value['samples']!=expected_samples):raise ValueError('distance sample coverage differs')
        if any(type(value[k]) is not str or not value[k] for k in ('robot_body','world_object')):raise ValueError('closest named pair missing')
        return []
    except (KeyError,ValueError,TypeError,AttributeError) as error:return ['command world clearance: '+str(error)]


def readback_errors(result,native=False):
    if result.get('command_clearance_policy','none')=='none':return []
    try:
        if result['command_clearance_policy']!=POLICY:raise ValueError('actual policy differs')
        if native:
            events=result['command_clearance_events'];actual=[e for e in result['controller_client_history'] if e['slot']=='arm']
            commanded=[e for e in events if e['controller_commanded']]
            if [e['stage'] for e in commanded]!=[e['stage'] for e in actual]:raise ValueError('native actual arm dispatch coverage differs')
            if result['final_state']=='SUCCESS' and len(commanded)!=len(events):raise ValueError('successful task has uncommanded distance records')
            for i,event in enumerate(events):
                if type(event['sequence']) is not int or event['sequence']!=i+1 or event['phase'] not in PHASE_SCALES:raise ValueError('native distance identity differs')
                if event['sampling_rule']!='native_joint_step_0.01':raise ValueError('native distance sampling rule differs')
                if metric_errors(event):raise ValueError('; '.join(metric_errors(event)))
        else:
            events=[e for e in result['arm_timing_events'] if e.get('controller_commanded')]
            for event in events:
                if 'frozen_spline_guard' in event:
                    from .calibrated_bridge_probe import validate_tail_guard, verify_record
                    validate_tail_guard(event)
                    verify_record(result,result['calibrated_suffix_audit'])
                    continue
                if (event['phase'] not in PHASE_SCALES or event['clearance']['sampling_rule']!='python_joint_distance_0.02'
                        or metric_errors(event['clearance'],event['validated_samples'])):
                    raise ValueError('Python actual command distance coverage differs')
        if result['final_state']=='SUCCESS' and not events:raise ValueError('successful task has no measured distances')
        return []
    except (KeyError,ValueError,TypeError,AttributeError,IndexError) as error:return ['command distance readback: '+str(error)]
