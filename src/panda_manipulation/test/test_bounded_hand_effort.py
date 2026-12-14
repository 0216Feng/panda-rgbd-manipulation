from copy import deepcopy
import json
from pathlib import Path

import pytest
import yaml

from panda_manipulation import bounded_hand_effort as effort,shared_hand_execution as legacy


def test_cpp_effort_spec_matches_python_without_changing_legacy():
    path=Path(__file__).resolve().parents[2]/'panda_manipulation_cpp/include/panda_manipulation_cpp/bounded_hand_effort.hpp'
    text=path.read_text();start=text.index('return R"(')+len('return R"(')
    assert json.loads(text[start:text.index(')";',start)])==effort.SPEC
    assert all(p['effort']==[] for p in legacy.command([.035,.034],.024)['points'])


@pytest.mark.parametrize('target,previous,final',[(.024,0.,-3.),(.024,-3.,-3.),(.035,-3.,0.),(.035,0.,0.)])
def test_effort_changes_only_explicit_waveform_and_preserves_measured_start(target,previous,final):
    start=[.035,.034];before=start[:];goal=effort.command(start,target,previous,previous_reference=start[:])
    assert goal['points'][0]['effort']==[previous]*2 and goal['points'][-1]['effort']==[final]*2
    for point in goal['points']:point['effort']=[]
    assert [point['time_from_start_s'] for point in goal['points']]==[0.,2.]
    goal['points'][0]['time_from_start_s']=.1;goal['points'][1]['time_from_start_s']=2.1
    assert goal==legacy.command(start,target) and start==before


@pytest.mark.parametrize('value',[None,True,False,'-3',3.,-2.,-.001,-3.00001,float('nan'),float('inf')])
def test_unknown_or_unacknowledged_feedforward_is_rejected(value):
    with pytest.raises(ValueError):effort.command([.035,.035],.024,value,previous_reference=[.035,.035])


def test_quintic_release_adds_only_zero_endpoint_derivatives():
    ref=[.024,.024]
    expected=effort.command(ref,.035,-3.,previous_reference=ref)
    actual=effort.command(ref,.035,-3.,previous_reference=ref,quintic_release=True)
    for point in actual['points']:
        assert point.pop('velocities')==point.pop('accelerations')==[0.,0.]
        point.update(velocities=[],accelerations=[])
    assert actual==expected
    for target,previous in ((.024,-3.),(.035,0.)):
        with pytest.raises(ValueError,match='acknowledged closed hold'):
            effort.command(ref,target,previous,previous_reference=ref,quintic_release=True)


@pytest.mark.parametrize('start,target',[([],.024),([.035],.024),([.041,.035],.024),
    ([float('nan'),.035],.024),([.035,.035],.022),([.035,.035],True)])
def test_effort_overlay_cannot_bypass_original_position_admission(start,target):
    with pytest.raises(ValueError):effort.command(start,target,0.,previous_reference=start)


def test_reservation_changes_only_four_clamps_without_controller_reference_mode_changes():
    before=effort.controller_requirements(reserved=False);original=deepcopy(before)
    updates=effort.reservation_updates(before)
    assert len(updates)==4 and before==original
    after=dict(before,**updates)
    assert effort.controller_errors(after,reserved=True)==[]
    assert effort.controller_errors(before,reserved=True)
    assert {name for name in before if before[name]!=after[name]}==set(updates)


def test_reserved_profile_preserves_closed_loop_measured_controller_mode():
    assert effort.controller_requirements(reserved=False)['interpolate_from_desired_state'] is False
    selected=effort.controller_requirements(reserved=True)
    assert selected['interpolate_from_desired_state'] is False and selected['open_loop_control'] is False
    selected['interpolate_from_desired_state']=True
    assert effort.controller_errors(selected,reserved=True)


@pytest.mark.parametrize('key,value',[('interpolation_method','none'),('open_loop_control',True),
    ('interpolate_from_desired_state',True),('open_loop_control',0),('interpolate_from_desired_state',0)])
def test_explicit_spline_and_closed_loop_feedback_are_required(key,value):
    observed=effort.controller_requirements(reserved=False);observed[key]=value
    assert effort.controller_errors(observed,reserved=False)


@pytest.mark.parametrize('field',list(effort.controller_requirements(reserved=False)))
def test_controller_identity_interfaces_pid_and_clamp_mismatches_refuse_reservation(field):
    before=effort.controller_requirements(reserved=False)
    before[field]=['unknown'] if isinstance(before[field],list) else float('nan')
    with pytest.raises(ValueError):effort.reservation_updates(before)


def test_separate_reserved_yaml_keeps_arm_and_original_controller_file_unchanged():
    path=Path(__file__).resolve().parents[1]/'config/gazebo_controllers.yaml'
    raw=path.read_bytes();original=yaml.safe_load(raw);before=deepcopy(original)
    selected=effort.reserved_yaml(original)
    assert original==before and path.read_bytes()==raw
    assert selected['controller_manager']==original['controller_manager']
    assert selected['panda_arm_controller']==original['panda_arm_controller']
    for joint in legacy.JOINTS:
        gains=selected['panda_hand_controller']['ros__parameters']['gains'][joint]
        assert gains['u_clamp_min']==-17. and gains['u_clamp_max']==17.
        gains['u_clamp_min']=-20.;gains['u_clamp_max']=20.
    assert selected==original


def test_reference_continuity_is_bounded_by_actual_measured_endpoint_admission():
    goal=effort.command([.025,.025],.035,-3.,previous_reference=[.024,.024])
    assert goal['points'][0]['positions']==[.024,.024] and goal['points'][0]['time_from_start_s']==0.
    with pytest.raises(ValueError):effort.command([.035,.035],.024,0.,previous_reference=[.024,.024])
    with pytest.raises(ValueError):effort.command([.035,.035],.024,0.,previous_reference=[])


@pytest.mark.parametrize('pid',[-17.,0.,17.])
@pytest.mark.parametrize('ff',[-3.,-1.5,0.])
def test_declared_pid_and_feedforward_sum_stays_inside_original_twenty_newton_limit(pid,ff):
    assert effort.output_within_contract(pid,ff) and abs(pid+ff)<=20.


@pytest.mark.parametrize('pid,ff',[(-20.,-3.),(17.00001,0.),(0.,.001),(0.,-3.001),
    (float('nan'),0.),(0.,float('inf')),(True,0.),(0.,False)])
def test_invalid_or_unreserved_effort_is_not_accepted_as_bounded(pid,ff):
    assert not effort.output_within_contract(pid,ff)


@pytest.mark.parametrize('fingers,reference,target',[([.025,.026],[.024,.024],.035),
    ([.034,.035],[.035,.035],.024),([.024,.024],[.024,.024],.024)])
def test_reference_envelope_covers_measured_reference_and_target_without_moving_arm(fingers,reference,target):
    measured=[0.,-.785,0.,-2.356,0.,1.571,.785]+fingers
    before=deepcopy((measured,reference))
    samples=effort.audit_reference_samples(measured,reference,target)
    assert samples[0]==measured and samples[-1]==measured[:7]+[target,target]
    assert measured[:7]+reference in samples
    assert all(point[:7]==measured[:7] for point in samples)
    assert all(max(abs(a-b) for a,b in zip(left,right))<=.001+1e-12 for left,right in zip(samples,samples[1:]))
    assert (measured,reference)==before


def test_reference_audit_policy_is_explicit_and_not_a_collision_or_execution_claim():
    path=Path(__file__).resolve().parents[2]/'panda_manipulation_cpp/include/panda_manipulation_cpp/bounded_hand_effort.hpp'
    assert 'return "'+effort.REFERENCE_AUDIT_POLICY+'";' in path.read_text()


@pytest.mark.parametrize('measured,reference,target',[([0.]*8,[.024,.024],.035),
    ([0.]*7+[.035,.035],[.024,.024],.035),([float('nan')]+[0.]*6+[.025,.025],[.024,.024],.035),
    ([0.]*7+[.025,.025],[.024],.035),([0.]*7+[.025,.025],[.024,.024],.030)])
def test_reference_envelope_cannot_bypass_original_data_or_endpoint_limits(measured,reference,target):
    with pytest.raises(ValueError):effort.audit_reference_samples(measured,reference,target)
