from copy import deepcopy

import pytest

from diagnostics.audit_contact_publication_gap import replay
from panda_manipulation.held_state_window import ContactContinuityError,SCHEMA,TOUCH
from panda_manipulation.finger_contact_geometry import FLAT,collision_names
from panda_manipulation.postplan_hold import TARGET


def capture(*,publication_delta=51671461):
    contact='1'*32
    pose='2'*32
    step='cartesian_place_descent_stage_4_of_6'
    base=dict(publisher=contact,valid_stamp=True,complete=True,pairs=[list(pair) for pair in TOUCH])
    before=dict(base,sequence=100,stamp_ns=7000000000,received_ros_ns=7000000000,
                source_time_ns=4000000000,wall_ns=1005000000)
    after=dict(base,sequence=101,stamp_ns=7001000000,received_ros_ns=7001000000,
               source_time_ns=4000000000+publication_delta,wall_ns=1056681111)
    prior_pose=dict(before,publisher=pose,sequence=30,wall_ns=999000000,source_time_ns=3999000000)
    next_pose=dict(after,publisher=pose,sequence=31,wall_ns=1058000000,source_time_ns=4057000000)
    raw=dict(schema=SCHEMA,read_ns=1060000000,contact_dropped_until_ns=0,pose_dropped_until_ns=0,
             contacts=[before,after],poses=[prior_pose,next_pose])
    evidence=dict(began_ns=1000000000,read_ns=1062000000,
                  ros_ns=7002000000,stable_joint_ns=6999000000,source_frame='panda_table',
                  expected_publishers=dict(contact=contact,pose=pose))
    refusal=ContactContinuityError('monotonic_receipt',before,after)
    hold=dict(status='REFUSED',commands=0,contact_refusal=refusal.witness,
              reason=str(refusal),raw=raw,evidence=evidence,phase='ATTACHED_DESCENT')
    return dict(final_state='FAILED',pipeline_result=dict(final_state='FAILED',
        arm_action_deadline_events=[],failure_reason='late held dispatch refused: '+str(refusal),
        arm_timing_events=[dict(step=step,controller_commanded=False,late_held_dispatch=hold)]))


def test_replayed_gap_can_already_exist_at_publication():
    report=replay(capture())
    assert report['publication_gap_already_over_limit']
    assert report['receipt_minus_publication_delta_ns']==9650
    assert report['clocks']['simulation_delta_ns']==1000000
    assert report['related_pose']['observations_inside_gap']==0
    assert report['bracket_contacts_bilateral']
    assert report['interval_contact_state']=='unobserved' and report['upstream_cause']=='not_identified'


def test_reader_delay_does_not_become_a_publisher_gap():
    report=replay(capture(publication_delta=1000000))
    assert not report['publication_gap_already_over_limit']


def test_bracket_uses_exact_qualified_pad_names_instead_of_stock_mesh_names():
    result=capture();task=result['pipeline_result']
    task.update(fixed_pad_diagnostic=True,finger_contact_profile=FLAT,fixed_pad_scene='fixed.nominal.01',
                enable_held_dispatch=True,batched_held_tail=True,compact_held_read=True,stock_pitch_compensation=True,
                held_gc_boundary=True,gripper_execution_policy='shared_hand_effort_execution_v2',
                hand_effort_runtime={'release_waveform':'quintic_release_v1'})
    hold=task['arm_timing_events'][0]['late_held_dispatch']
    hold['evidence']['contact_profile']=FLAT
    for row in hold['raw']['contacts']:row['pairs']=[[TARGET,name] for name in collision_names(FLAT)]
    assert replay(result)['bracket_contacts_bilateral']


@pytest.mark.parametrize('fault',('changed','commanded','transport'))
def test_rejects_disagreement_with_original_decision(fault):
    result=deepcopy(capture())
    task=result['pipeline_result']
    event=task['arm_timing_events'][0]
    if fault=='changed':
        event['late_held_dispatch']['contact_refusal']['receipt_delta_ns']+=1
    elif fault=='commanded':
        event['controller_commanded']=True
    else:
        task['arm_action_deadline_events'].append(dict(stage=event['step'],transport_attempted=True))
    with pytest.raises(ValueError):replay(result)
