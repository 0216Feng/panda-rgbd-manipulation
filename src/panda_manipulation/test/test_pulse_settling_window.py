import pytest
from panda_manipulation.passive_joint_window import NS,TARGET,FINGERS
from panda_manipulation.pulse_settling_window import score
from panda_manipulation.settling_disturbance import HAND_PROFILE


def example():
    raw=dict(policy='hand_pulse_passive_v1',start_ns=600_000_000,counts={k:dict(overflow_ns=None) for k in ('joint','contact')},
             joints=[],contacts=[],poses=[])
    for i in range(-15,34):
        at=NS+i*5_000_000;row=dict(wall=at,ros=at,stamp=at,seq=50+i,gid='0123')
        raw['joints'].append(dict(row,q=[0.]*9,v=[0.]*7+[.003 if i<4 else 0.,0.]))
        if i%2==0:raw['contacts'].append(dict(row,seq=50+i//2,pairs=[[TARGET,n] for n in FINGERS]))
        if i%4==0:raw['poses'].append(dict(wall=at,xyz=[.5,0.,.8+i*1e-6],xyzw=[0.,0.,0.,1.]))
    task=dict(arm_action_deadline_events=[dict(sent_monotonic_s=.2,completed_monotonic_s=.4,transport_attempted=True)],
              gripper_command_history=[dict(stage='gripper_closed',registered_monotonic_ns=100_000_000)],
              gripper_execution_results=[dict(stage='gripper_closed',completed_monotonic_s=.2)])
    events=[dict(state=s,monotonic_s=t,controller_commanded=False,trigger=dict(started_monotonic_s=.6))
            for s,t in [('ARMED',.62),('APPLIED',.95),('CLEARED',1.)]]
    return raw,task,dict(profile=HAND_PROFILE,injection_verified=True,injection_errors=[],events=events)


def test_scores_clear_not_apply_and_requires_speed_evidence():
    raw,t,p=example();out=score(raw,t,p)
    assert out['observation']=='stream_verified' and out['post_clear_exceedances']==4
    assert out['stable_after_ms']==30. and out['bilateral_at_all_samples'] and out['pose']['samples']==8
    for j in raw['joints']:j['v']=[0.]*9
    assert not score(raw,t,p)['measured_finger_excursion']


@pytest.mark.parametrize('fault',['clock','overlap','clear','missing_pose','contact_gap','cap'])
def test_absent_or_inconsistent_evidence_cannot_pass(fault):
    raw,t,p=example()
    if fault=='clock':p['events'][0]['trigger']['started_monotonic_s']=.601
    if fault=='overlap':t['gripper_execution_results'][0]['completed_monotonic_s']=1.02
    if fault=='clear':p['events'][-1]['state']='APPLIED'
    if fault=='missing_pose':raw['poses']=[]
    if fault=='contact_gap':del raw['contacts'][12]
    if fault=='cap':raw['counts']['joint']['overflow_ns']=NS
    assert score(raw,t,p)['observation']=='insufficient'
