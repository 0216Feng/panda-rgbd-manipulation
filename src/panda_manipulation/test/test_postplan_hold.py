from copy import deepcopy
import pytest
from panda_manipulation.postplan_hold import hold_errors, CONTACT_REFUSAL, TARGET, FINGERS
from panda_manipulation.start_scene_admission import NAMES


def fixture():
    pose=dict(frame_id='world',position=dict(x=.54,y=.1,z=.79),orientation=dict(x=0.,y=0.,z=0.,w=1.))
    q=[0.]*7+[.0251,.0251]
    fb=dict(joint_names=NAMES,positions=q,velocities=[0.]*9,header_age_s=.001,receipt_age_s=.001)
    def row(i):
        return dict(stamp_ns=10**9+i*11000000,received=1+i*.011,checked=1.001+i*.011,contact_received=1.+i*.011,
            left=True,right=True,last_contact_loss=.5,
            contact_pairs=['target_cube::target_link::collision|panda::panda_'+side+'finger::panda_'+side+'finger_collision'
                           for side in ['left','right']],feedback=deepcopy(fb),
            object=dict(sequence=i+2,received_monotonic_s=1+i*.011,pose=deepcopy(pose)))
    samples=[row(i) for i in range(3)]
    samples[0]['feedback']['velocities'][7]=-.004469
    return dict(postplan_hold_record=dict(policy='postplan_contact_hold_v1',started=1.,completed=1.025,samples=samples,
        accepted=True,reason='',commands=0),native_payload_calibration=dict(sample=dict(sequence=1,received_monotonic_s=.9,pose=pose),
        sampled_monotonic_s=.9,feedback=fb),final_state='SUCCESS',native_payload_calibration_applied=True,
        execution_events=[dict(event='native_calibration_stability',checkpoint='after_suffix_plan',
        feedback=deepcopy(samples[-1]['feedback']),observed_monotonic_s=1.026)])


def test_final_feedback_binds_two_new_stationary_samples():
    t=fixture()
    assert not hold_errors(t)
    for damage in ['velocity','duplicate','drift','lost','pair','foreign','pose','future','deadline','terminal']:
        v=deepcopy(t);rec=v['postplan_hold_record'];mid=rec['samples'][1];last=rec['samples'][-1]
        if damage=='velocity':mid['feedback']['velocities'][7]=.003
        if damage=='duplicate':last['stamp_ns']=mid['stamp_ns']
        if damage=='drift':mid['feedback']['positions'][8]+=.0002
        if damage=='lost':last['last_contact_loss']=1.02
        if damage=='pair':last['contact_pairs'].pop()
        if damage=='foreign':last['contact_pairs'].append('target_cube::target_link::collision|table')
        if damage=='pose':last['object']['pose']['position']['x']+=.003
        if damage=='future':last['received']=1.1
        if damage=='deadline':rec['completed']=1.151
        if damage=='terminal':v['execution_events'][0]['feedback']['positions'][0]=.2
        assert hold_errors(v),damage


def refusal(pairs,left,right,foreign):
    t=fixture()
    t.update(final_state='FAILED',native_payload_calibration_applied=False,reason=CONTACT_REFUSAL,execution_events=[])
    rec=t['postplan_hold_record']
    row=rec['samples'][-1]
    row['last_contact_loss']=1.020
    rec.update(contact_witness_schema=1,reason=CONTACT_REFUSAL,accepted=False,refusal_contact_frame=dict(
        sequence=15,stamp_sec=29,stamp_nanosec=12,received=row['last_contact_loss'],pairs=pairs,
        contact_count=len(pairs),pairs_complete=True,left=left,right=right,foreign=foreign))
    return t


@pytest.mark.parametrize(('pairs','left','right','foreign'),[
    ([],False,False,False), ([[TARGET,FINGERS[1]]],False,True,False),
    ([[FINGERS[0],TARGET]],True,False,False),
    ([[TARGET,FINGERS[0]],[TARGET,FINGERS[1]],[TARGET,'table']],True,True,True),
    ([['table','base']],False,False,True)])
def test_readback_uses_loss_callback_not_recovered_bilateral_sample(pairs,left,right,foreign):
    t=refusal(pairs,left,right,foreign)
    assert not hold_errors(t,require_witness=True)
    assert t['final_state']=='FAILED'
    f=t['postplan_hold_record']['refusal_contact_frame']
    for k,v in dict(received=1.019,pairs_complete=False,left=not left,sequence=0,
                    contact_count=len(pairs)+1,stamp_nanosec=10**9).items():
        old=f[k];f[k]=v
        assert hold_errors(t,require_witness=True),k
        f[k]=old


def test_live_witness_cannot_be_downgraded_or_fabricated():
    t=fixture()
    assert not hold_errors(t) and hold_errors(t,require_witness=True)
    t['postplan_hold_record'].update(contact_witness_schema=1,refusal_contact_frame=None)
    assert not hold_errors(t,require_witness=True)
    t=refusal([[TARGET,FINGERS[0]],[TARGET,FINGERS[1]]],True,True,False)
    assert hold_errors(t,require_witness=True)


def test_native_fixed_pad_hold_binds_contact_pairs_and_original_pose_limits():
    from math import radians,sin,cos
    from panda_manipulation.finger_contact_geometry import FIXED_PAD_SCENE,FLAT,collision_names

    task=fixture()
    task.update(fixed_pad_diagnostic=True,fixed_pad_scene=FIXED_PAD_SCENE,finger_contact_profile=FLAT,
        native_postplan_hold=True,native_center_stock_pinch=True,stock_pitch_compensation=True,native_release_midpoints=True,
        gripper_execution_policy='shared_hand_effort_execution_v2',
        native_bounded_hand_runtime=dict(release_waveform='quintic_release_v1'))
    rec=task['postplan_hold_record']
    rec.update(contact_witness_schema=1,refusal_contact_frame=None)
    assert hold_errors(task,require_witness=True)
    for row in rec['samples']:
        row['contact_pairs']=[f'{TARGET}|{name}' for name in collision_names(FLAT)]
    assert not hold_errors(task,require_witness=True)
    mixed=deepcopy(task)
    mixed['postplan_hold_record']['samples'][-1]['contact_pairs'].append(f'{TARGET}|{FINGERS[0]}')
    assert hold_errors(mixed,require_witness=True)
    angle=radians(1.001)/2.
    rec['samples'][-1]['object']['pose']['orientation'].update(y=sin(angle),w=cos(angle))
    assert hold_errors(task,require_witness=True)
