from copy import deepcopy
from sys import float_info
from types import SimpleNamespace as NS
import pytest
from panda_manipulation.command_clearance import POLICY,SCOPE,validate_policy,response_report,metric_errors,readback_errors


def metric(native=False):
    return dict(policy=POLICY,scope=SCOPE,sampling_rule='native_joint_step_0.01' if native else 'python_joint_distance_0.02',
        minimum_world_clearance_m=.003,sample_index=2,samples=10,robot_body='panda_link5',world_object='table',wall_time_s=.01)


@pytest.mark.parametrize('native',[False,True])
def test_actual_command_coverage_requires_finite_scoped_metric(native):
    value=metric(native);result=dict(command_clearance_policy=POLICY,final_state='SUCCESS')
    if native:result.update(command_clearance_events=[dict(value,sequence=1,stage='move to pick',phase='READY_WORLD',controller_commanded=True)],
                            controller_client_history=[dict(slot='arm',stage='move to pick')])
    else:result.update(arm_timing_events=[dict(phase='READY_WORLD',controller_commanded=True,validated_samples=10,clearance=value)])
    assert not readback_errors(result,native)
    if native:result['controller_client_history'].append(dict(slot='arm',stage='return home'))
    else:result['arm_timing_events'][0]['validated_samples']=11
    assert readback_errors(result,native)


@pytest.mark.parametrize('field,value',[('minimum_world_clearance_m',float('nan')),('minimum_world_clearance_m',float('inf')),
    ('minimum_world_clearance_m',float_info.max),('minimum_world_clearance_m',-.001),('samples',0),('samples',True),
    ('sample_index',10),('sample_index',True),('robot_body',''),('world_object',''),('wall_time_s',6.01),('policy','none'),
    ('scope','self_collision'),('sampling_rule','unknown')])
def test_missing_nonfinite_or_out_of_scope_distance_is_not_a_pass(field,value):
    data=metric();data[field]=value;assert metric_errors(data)


def test_response_fields_are_actual_wire_values_and_legacy_default_is_unchanged():
    response=NS(command_clearance_policy=POLICY,minimum_world_clearance_m=.003,clearance_sample_index=2,clearance_samples=10,
        clearance_robot_body='panda_link5',clearance_world_object='table',clearance_wall_time_s=.01)
    assert response_report(response)==metric() and not metric_errors(response_report(response),10)
    assert readback_errors({})==[] and validate_policy('none')=='none'
    with pytest.raises(ValueError):validate_policy('anything')


def test_native_success_cannot_hide_unsent_metric_or_changed_sampling_rule():
    event=dict(metric(True),sequence=1,stage='move to pick',phase='READY_WORLD',controller_commanded=True)
    data=dict(command_clearance_policy=POLICY,final_state='SUCCESS',command_clearance_events=[event],
        controller_client_history=[dict(slot='arm',stage='move to pick')])
    extra=deepcopy(event);extra.update(sequence=2,controller_commanded=False);data['command_clearance_events'].append(extra)
    assert readback_errors(data,True)


def test_frozen_guard_cannot_exempt_an_unrelated_command_from_clearance():
    data=dict(command_clearance_policy=POLICY,final_state='FAILED',
        calibrated_suffix_audit=dict(preview_passed=False,checks=[],bridge_probe=dict(state='REFUSED')),
        arm_timing_events=[dict(phase='READY_WORLD',step='unrelated',controller_commanded=True,
                                frozen_spline_guard=dict(clearance={}))])
    assert readback_errors(data)
