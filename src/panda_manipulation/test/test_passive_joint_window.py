import pytest
from panda_manipulation.passive_joint_window import Capture,evaluate,FIRST,SECOND,NS as SEC,WINDOW,TARGET,FINGERS


def fixture():
    cap=Capture()
    for i in range(-2,34):
        at=SEC+i*5_000_000
        row=dict(wall=at,ros=at,stamp=at,seq=10+i,gid='01')
        cap.joints.append(dict(row,q=[0.]*9,v=[0.]*7+[.0023 if i==0 else .0001,0.]))
        if i%2==0:cap.contacts.append(dict(row,seq=20+i//2,pairs=[[TARGET,n] for n in FINGERS]))
    task=dict(arm_action_deadline_events=[dict(stage=FIRST,outcome='SUCCESS',transport_attempted=True,completed_monotonic_s=.99)],
        gripper_command_history=[dict(stage=n) for n in ('gripper_open','gripper_closed')],
        gripper_execution_results=[dict(stage=n,success=True,completed_monotonic_s=.5) for n in ('gripper_open','gripper_closed')],
        final_state='FAILED',failure_reason='shared arm timing: initial joints are moving',arm_timing_events=[dict(step=SECOND,
            passive_refusal_monotonic_ns=SEC,joint_refusal=dict(reason='moving_joint',joint='panda_finger_joint1',
                stamp_ns=SEC,velocity=.0023),executed=False,controller_commanded=False)])
    return cap,task


def test_verified_refusal_and_uncommanded_secondary_are_distinct():
    c,t=fixture();w=c.select(t)
    assert w['anchor']=='actual_refusal'
    result=evaluate(w)
    assert result['observation']=='stream_verified' and result['stable_after_ms']==15. and result['bilateral_at_all_samples']
    t['arm_action_deadline_events'].append(dict(stage=SECOND,transport_attempted=True,sent_monotonic_s=1.2))
    assert not c.select(t)['anchor']
    t.update(final_state='SUCCESS',failure_reason=None)
    t['arm_timing_events']=[dict(step=SECOND,executed=True,controller_commanded=True)]
    assert c.select(t)['anchor']=='uncommanded_predispatch_transient'
    for row in c.joints:row['v']=[0.]*9
    assert c.select(t)['anchor']=='uncommanded_reference' and c.select(t)['idle']['anchors']==0
    t['arm_action_deadline_events'][-1]['sent_monotonic_s']=1.14
    assert not c.select(t)['anchor']


@pytest.mark.parametrize('fault',['seq','gid','gap','names','overflow','end','axis'])
def test_incomplete_evidence_cannot_confirm_settling(fault):
    c,t=fixture();w=c.select(t)
    if fault=='seq':del w['joints'][7]
    if fault=='gid':w['contacts'][2]['gid']='99'
    if fault=='gap':w['contacts'][2]['stamp']+=30_000_000
    if fault=='names':w['contacts'][2]['pairs']=[['']]
    if fault=='overflow':w['invalid_capture']=True
    if fault=='end':w['contacts']=w['contacts'][:-2]
    if fault=='axis':w['joints'][0]['v']=[]
    assert evaluate(w)['observation']=='insufficient'


def test_last_bilateral_frame_does_not_erase_loss_and_missing_sequences_are_not_proof():
    c,t=fixture();w=c.select(t);w['contacts'][3]['pairs']=[]
    assert evaluate(w)['bilateral_at_all_samples'] is False
    for row in w['contacts']:row['seq']=None
    assert evaluate(w)['observation']=='sampled_only'
    for row in w['joints']:row['v'][-1]=.003
    assert evaluate(w)['stable_after_ms'] is None


def test_malformed_messages_are_timestamped_and_only_invalidate_their_own_interval():
    c,t=fixture()
    c.add('joint',None,None,SEC+3*WINDOW,SEC+3*WINDOW)
    assert c.counts['joint']['invalid']==1 and c.counts['joint']['first_error']['wall']==SEC+3*WINDOW
    assert evaluate(c.select(t))['observation']=='stream_verified'
    c.contacts[4]=dict(wall=c.contacts[4]['wall'],error='invalid contact')
    assert evaluate(c.select(t))['observation']=='insufficient'


def test_ros_callback_keeps_new_valid_data_after_startup_error():
    from sensor_msgs.msg import JointState
    from ros_gz_interfaces.msg import Contacts,Contact
    from panda_manipulation.start_scene_admission import NAMES
    c=Capture();js=JointState()
    info=dict(publication_sequence_number=10,publisher_gid=bytes([1]*16))
    c.add('joint',js,info,SEC,SEC)
    js.name=list(reversed(NAMES));js.position=[.01]*9;js.velocity=[.003]+[0.]*8
    js.header.stamp.sec=1;c.add('joint',js,info,SEC+1,SEC)
    assert c.counts['joint']['invalid']==1 and c.joints[-1]['v'][-1]==.003
    contact=Contact();contact.collision1.name=TARGET;contact.collision2.name=FINGERS[0]
    msg=Contacts();msg.header.stamp.sec=1;msg.contacts=[contact]
    c.add('contact',msg,info,SEC,SEC)
    assert c.contacts[0]['pairs']==[[TARGET,FINGERS[0]]] and c.contacts[0]['seq']==10
