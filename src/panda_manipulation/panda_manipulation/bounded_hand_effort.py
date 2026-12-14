"""Command-only effort overlay for JTC; not measured force or a task controller."""
from copy import deepcopy
from math import ceil,isfinite

from .shared_hand_execution import JOINTS,command as position_command,audit_samples as legacy_audit_samples

POLICY='bounded_hand_effort_3n_v2'
SPEC=dict(policy=POLICY,feedforward_close_n=-3.,feedforward_open_n=0.,
    pid_output_min_n=-17.,pid_output_max_n=17.,total_effort_limit_n=20.,
    controller_version='4.39.0',pid_library_version='4.10.0',command_interface='effort',interpolation_method='splines',positions_changed=True,
    target_positions_changed=False,timings_changed=True,first_time_s=0.,last_time_s=2.,motion_duration_s=2.,
    tolerances_changed=False,contact_force_measured=False,initialization_changed=True,
    initialization_policy='explicit_controller_reference_at_zero',interpolate_from_desired_state=False,
    measured_feedback_admission_required=True,maximum_reference_feedback_delta_m=.004,
    runtime_admission_required=True,controller_hold_readback_required=True)
REFERENCE_AUDIT_POLICY='hand_reference_feedback_envelope_v1'
LINEAR_RELEASE='linear'
QUINTIC_RELEASE='quintic_release_v1'
RELEASE_WAVEFORMS=(LINEAR_RELEASE,QUINTIC_RELEASE)


def finite(value):return type(value) in (int,float) and isfinite(value)


def command(start,target,previous_feedforward,*,previous_reference,quintic_release=False):
    if not finite(previous_feedforward) or previous_feedforward not in (0.,-3.):
        raise ValueError('previous feedforward must be an acknowledged zero or -3 N command')
    position_command(start,target)
    goal=position_command(previous_reference,target)
    if any(abs(actual-reference)>.004 for actual,reference in zip(start,previous_reference)):
        raise ValueError('previous reference differs from measured endpoint tolerance')
    goal['points'][0]['time_from_start_s']=0.
    goal['points'][1]['time_from_start_s']=2.
    goal['points'][0]['effort']=[float(previous_feedforward)]*2
    goal['points'][1]['effort']=[-3. if target==.024 else 0.]*2
    if quintic_release:
        if target!=.035 or previous_feedforward!=-3.:
            raise ValueError('quintic release requires the acknowledged closed hold')
        for point in goal['points']:
            point.update(velocities=[0.,0.],accelerations=[0.,0.])
    return goal


def controller_requirements(*,reserved):
    result=dict(joints=JOINTS[:],command_interfaces=['effort'],state_interfaces=['position','velocity'],
        interpolation_method='splines',open_loop_control=False,interpolate_from_desired_state=False)
    cap=17. if reserved else 20.
    for joint in JOINTS:
        for key,value in dict(p=1200.,i=0.,d=4.,u_clamp_min=-cap,u_clamp_max=cap,ff_velocity_scale=0.,
                error_deadband=0.,antiwindup_strategy='legacy').items():
            result[f'gains.{joint}.{key}']=value
    return result


def controller_errors(observed,*,reserved):
    if not isinstance(observed,dict):return ['controller parameters missing']
    errors=[]
    for key,expected in controller_requirements(reserved=reserved).items():
        actual=observed.get(key)
        if isinstance(expected,list):
            valid=isinstance(actual,list) and actual==expected and all(type(v) is str for v in actual)
        elif type(expected) is str:valid=type(actual) is str and actual==expected
        elif type(expected) is bool:valid=type(actual) is bool and actual==expected
        else:valid=finite(actual) and actual==expected
        if not valid:errors.append('hand effort controller parameter differs: '+key)
    return errors


def reservation_updates(original):
    errors=controller_errors(original,reserved=False)
    if errors:raise ValueError('; '.join(errors))
    return {f'gains.{joint}.{key}':value for joint in JOINTS
            for key,value in dict(u_clamp_min=-17.,u_clamp_max=17.).items()}


def reserved_yaml(original):
    """Deterministic separate configuration, never an edit of the base YAML."""
    result=deepcopy(original)
    try:
        hand=result['panda_hand_controller']['ros__parameters']
        observed={key:hand[key] for key in ('joints','command_interfaces','state_interfaces')}
        for key,default in dict(interpolation_method='splines',open_loop_control=False,
                interpolate_from_desired_state=False).items():
            observed[key]=hand.get(key,default)
        for joint in JOINTS:
            gains=hand['gains'][joint]
            for key in ('p','i','d','u_clamp_min','u_clamp_max'):
                observed[f'gains.{joint}.{key}']=gains[key]
            observed[f'gains.{joint}.ff_velocity_scale']=gains.get('ff_velocity_scale',0.)
            observed[f'gains.{joint}.error_deadband']=gains.get('error_deadband',0.)
            observed[f'gains.{joint}.antiwindup_strategy']=gains.get('antiwindup_strategy','legacy')
        updates=reservation_updates(observed)
        for name,value in updates.items():
            _,joint,key=name.split('.')
            hand['gains'][joint][key]=value
        return result
    except (KeyError,TypeError,AttributeError) as error:
        raise ValueError('base hand controller configuration malformed') from error


def output_within_contract(pid_output,feedforward):
    return (finite(pid_output) and finite(feedforward) and -17.<=pid_output<=17.
        and -3.<=feedforward<=0. and abs(pid_output+feedforward)<=20.)


def audit_reference_samples(measured,previous_reference,target):
    legacy_audit_samples(measured,target)
    command(measured[-2:],target,0.,previous_reference=previous_reference)
    result=[measured[:]]
    for endpoint in (previous_reference,[target,target]):
        start=result[-1][-2:]
        intervals=max(1,ceil(max(abs(a-b) for a,b in zip(start,endpoint))/.001))
        for index in range(1,intervals+1):
            fingers=(endpoint[:] if index==intervals else
                [a+(b-a)*index/intervals for a,b in zip(start,endpoint)])
            result.append(measured[:7]+fingers)
    return result
