from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import hand_effort_observation as observe
from panda_manipulation.bounded_hand_effort import JOINTS


def message(stamp=10000000000,target=.024,feedback=.0215,output=0.):
    return NS(header=NS(stamp=NS(sec=stamp//1000000000,nanosec=stamp%1000000000)),joint_names=JOINTS[:],
        reference=NS(positions=[target]*2,velocities=[0.]*2,effort=[]),
        feedback=NS(positions=[feedback]*2,velocities=[0.]*2),
        error=NS(positions=[target-feedback]*2,velocities=[0.]*2),output=NS(effort=[output]*2))


def records(target=.024):
    feedback=.0215 if target==.024 else .035
    return [observe.sample(message(10000000000+i*100000000,target,feedback),10001000000+i*100000000,.001,20.+i*.1)
            for i in range(11)]


def grade(rows,target,ff,**kwargs):
    return observe.hold_errors(rows,target,ff,terminal_ros_ns=kwargs.get('terminal_ros_ns',9000000000),
        terminal_monotonic_s=kwargs.get('terminal_monotonic_s',19.))


@pytest.mark.parametrize('error,output,expected',[(.0025,0.,-3.),(-.001,-4.2,-3.),(.04,14.,-3.),(-.04,-20.,-3.),(0.,0.,0.)])
def test_reconstruction_uses_observed_output_and_saturated_configured_pid_not_reference_effort(error,output,expected):
    row=observe.reconstruct([error]*2,[0.]*2,[output]*2)
    assert row['reconstructed_feedforward_n']==pytest.approx([expected]*2)


@pytest.mark.parametrize('errors,velocity,output',[([],[],[]),([True,0.],[0.,0.],[0.,0.]),
    ([float('nan'),0.],[0.,0.],[0.,0.]),([0.,0.],[0.,0.],[-4.,0.]),
    ([0.,0.],[0.,0.],[21.,0.]),([1e308,0.],[0.,0.],[0.,0.])])
def test_missing_nonfinite_unbounded_or_incompatible_command_evidence_fails(errors,velocity,output):
    with pytest.raises(ValueError):observe.reconstruct(errors,velocity,output)


@pytest.mark.parametrize('target',[.024,.035])
def test_strict_one_second_post_success_hold_and_release_are_distinct_from_contact_force(target):
    rows=records(target)
    assert grade(rows,target,-3. if target==.024 else 0.)==[]
    assert all(row['contact_force_measured'] is False and row['reference_effort_available'] is False for row in rows)


@pytest.mark.parametrize('damage',['order','reference_effort','missing','nonfinite','error','future','stale','receipt','position','velocity'])
def test_raw_controller_snapshot_refuses_unexpected_or_invalid_telemetry(damage):
    raw=message();now=10001000000;receipt=.001
    if damage=='order':raw.joint_names.reverse()
    elif damage=='reference_effort':raw.reference.effort=[-3.]*2
    elif damage=='missing':raw.output.effort=[]
    elif damage=='nonfinite':raw.output.effort[0]=float('nan')
    elif damage=='error':raw.error.positions[0]+=.001
    elif damage=='future':now=9999999999
    elif damage=='stale':now=11000000000
    elif damage=='receipt':receipt=.6
    elif damage=='position':raw.feedback.positions[0]=.05;raw.error.positions[0]=.024-.05
    else:raw.feedback.velocities[0]=.3;raw.error.velocities[0]=-.3
    with pytest.raises(ValueError):observe.sample(raw,now,receipt,20.)


@pytest.mark.parametrize('damage',['few','short','duplicate','reorder','gap','derived','raw_pid','scope','clock','receipt',
    'position','moving','reference','error','output','effort'])
def test_independent_hold_replay_refuses_tampering_or_incomplete_hold(damage):
    rows=records();row=rows[5]
    if damage=='few':rows=rows[:9]
    elif damage=='short':rows=rows[:10]
    elif damage=='duplicate':rows[5]=deepcopy(rows[4])
    elif damage=='reorder':rows[4],rows[5]=rows[5],rows[4]
    elif damage=='gap':row['observed_monotonic_s']+=.051
    elif damage=='derived':row['reconstructed_feedforward_n']=[0.,0.]
    elif damage=='raw_pid':row['raw_pid_n']=[0.,0.]
    elif damage=='scope':row['contact_force_measured']=True
    elif damage=='clock':row['observed_ros_ns']+=1000000000
    elif damage=='receipt':row['receipt_age_s']=.6
    elif damage=='position':row['feedback_positions_m'][0]=.015
    elif damage=='moving':row['feedback_velocities_m_s'][0]=.003
    elif damage=='reference':row['reference_positions_m'][0]=.025
    elif damage=='error':row['error_positions_m'][0]=0.
    elif damage=='output':row['commanded_output_effort_n'][0]=21.
    else:rows=records(.035)
    assert grade(rows,.024,-3.)


@pytest.mark.parametrize('clocks',[dict(terminal_ros_ns=10500000000),dict(terminal_monotonic_s=20.5),
    dict(terminal_ros_ns=True),dict(terminal_monotonic_s=float('nan')),dict(terminal_monotonic_s=19.9995)])
def test_hold_cannot_reuse_samples_before_a_later_or_unknown_action_terminal(clocks):
    assert grade(records(),.024,-3.,**clocks)


def test_open_hold_does_not_accept_boolean_effort_or_boolean_reconstruction():
    rows=records(.035)
    assert grade(rows,.035,False)
    rows[0]['reconstructed_feedforward_n']=[False,False]
    assert grade(rows,.035,0.)


def test_delivery_span_keeps_absent_clocks_and_clock_steps_separate():
    first, second = ({'snapshot': row} for row in records()[:2])
    a, b = first['snapshot'], second['snapshot']
    wall = 1_790_000_000_000_000_000
    info = dict(source_timestamp=wall-20_000_000, received_timestamp=0,
                publication_sequence_number=40, reception_sequence_number=(1 << 64)-1,
                publisher_gid=b'publisher')
    first['delivery'] = observe.delivery_record(info, a['observed_monotonic_s']-a['receipt_age_s'], wall)
    second['delivery'] = observe.delivery_record(
        dict(info, source_timestamp=wall+70_000_000, publication_sequence_number=43),
        b['observed_monotonic_s']-b['receipt_age_s'], wall+100_000_000)
    span = observe.delivery_span(first,second)
    assert span['publication_gap_s'] == pytest.approx(.09)
    assert span['publication_sequence_gap'] == 3 and span['same_publisher_verified']
    assert span['middleware_receipt_gap_s'] is None and span['reception_sequence_gap'] is None
    second['delivery']['callback_wall_ns'] += 100_000_000
    assert observe.delivery_span(first,second)['publication_gap_s'] is None
    second['delivery']['callback_monotonic_s'] += .01
    with pytest.raises(ValueError, match='sampled callback'):
        observe.delivery_span(first,second)
