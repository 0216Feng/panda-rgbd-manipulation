from types import SimpleNamespace as NS

import pytest

from panda_manipulation.geometry import pose_from_dict
from panda_manipulation.lift_load_witness import SPEC, align, classify, forces, pose, publication_order
from panda_manipulation.postplan_hold import FINGERS, TARGET


def point(x,y,z):
    return NS(x=x,y=y,z=z)


def contact(a,b,force1,force2):
    return NS(collision1=NS(name=a),collision2=NS(name=b),positions=[point(.2,.3,.4)],wrenches=[NS(
        body_1_wrench=NS(force=point(*force1)),body_2_wrench=NS(force=point(*force2)),
        body_1_name=NS(data='first'),body_2_name=NS(data='second'),header=NS(frame_id=''))])


def test_force_selects_target_side_but_does_not_invent_a_frame():
    a=contact(TARGET,FINGERS[0],[3.,4.,0.],[0.,0.,0.])
    b=contact(FINGERS[1],TARGET,[0.,0.,0.],[0.,0.,7.])
    result=forces(NS(contacts=[a,b]))
    assert result['bilateral'] and result['left']['point_force_magnitude_n']==5.
    assert result['right']['point_force_magnitude_n']==7. and result['wrench_frames']==['']
    assert result['target_body_names']==['first','second']
    a.wrenches=[]
    assert forces(NS(contacts=[a,b]))['left'] is None
    assert not forces(NS(contacts=[a,b,contact(TARGET,'table',[1.,1.,1.],[0.,0.,0.])]))['bilateral']


def test_load_witness_does_not_upgrade_mesh_contacts_to_pad_contacts():
    from panda_manipulation.finger_contact_geometry import FLAT, collision_names

    names=collision_names(FLAT)
    packets=[contact(TARGET,name,[3.,4.,0.],[0.,0.,0.]) for name in names]
    assert forces(NS(contacts=packets),contact_profile=FLAT)['bilateral']
    assert not forces(NS(contacts=packets))['bilateral']
    packets.append(contact(TARGET,FINGERS[0],[3.,4.,0.],[0.,0.,0.]))
    assert not forces(NS(contacts=packets),contact_profile=FLAT)['bilateral']


def test_alignment_requires_a_measured_joint_bracket_and_tight_contact_stamp():
    tm=1_000_000_000
    j1=dict(stamp_ns=tm,q=[0.]*9,v=[0.]*9)
    j2=dict(stamp_ns=tm+10_000_000,q=[.01]*9,v=[.1]*9)
    source=pose([.2,0.,.55,0.,0.,0.,1.],'world')
    observations=[dict(stamp_ns=tm+s,pose=source) for s in (5_000_000,10_000_001)]
    contact=dict(stamp_ns=tm+6_000_000,force={'bilateral':True})
    fk=NS(pose=lambda q:[q[0],0.,0.,0.,0.,0.,1.])
    base=pose_from_dict(pose([0.,0.,0.,0.,0.,0.,1.],'world'))
    ref=pose([.195,0.,.55,0.,0.,0.,1.],'panda_hand')
    r,=align([j1,j2],[contact],observations,fk,base,ref)
    assert r['joint_before_ns']==tm and r['contact_ns']-r['stamp_ns']==1_000_000
    assert r['finger_position_m']==pytest.approx([.005,.005])
    contact['stamp_ns'] += SPEC['max_contact_offset_ns']
    assert not align([j1,j2],[contact],observations,fk,base,ref)


def test_system_epoch_regression_is_reported_without_reordering_simulation_samples():
    a=dict(seq=4,stamp_ns=100,publish_ns=1_000_000_000,wall_ns=90)
    b=dict(seq=5,stamp_ns=101,publish_ns=440_000_000,wall_ns=91)
    assert publication_order([[a,b],[],[],[]])==[
        dict(channel=0,receipt_ns=91,simulation_ns=101,source_system_delta_ns=-560_000_000)]
    with pytest.raises(ValueError,match='simulation acquisition'):
        publication_order([[a,dict(b,stamp_ns=100)],[],[],[]])


def test_offline_quarantine_records_both_same_stamp_sequences_without_weakening_default():
    a=dict(seq=4,stamp_ns=100,publish_ns=900,wall_ns=600)
    b=dict(seq=5,stamp_ns=100,publish_ns=901,wall_ns=601)
    duplicates=[]
    assert publication_order([[a,b],[],[],[],[]],equal_channels=(0,4),duplicates=duplicates)==[]
    assert duplicates==[dict(channel=0,stamp_ns=100,first_sequence=4,second_sequence=5)]
    with pytest.raises(ValueError,match='simulation acquisition'):
        publication_order([[a,dict(b,seq=4)],[],[],[],[]],equal_channels=(0,4),duplicates=[])


def test_offline_pose_join_abstains_if_joint_bracket_has_conflicting_time():
    tm=1_000_000_000
    a=dict(stamp_ns=tm,q=[0.]*9,v=[0.]*9)
    b=dict(stamp_ns=tm+4_000_000,q=[0.]*9,v=[0.]*9)
    obj=pose([.2,0.,.55,0.,0.,0.,1.],'world')
    candidate=[dict(stamp_ns=tm+2_000_000,pose=obj)]
    given=[dict(stamp_ns=tm+2_000_000,force={'bilateral':True})]
    fk=NS(pose=lambda q:[0.,0.,0.,0.,0.,0.,1.])
    base=pose_from_dict(pose([0.,0.,0.,0.,0.,0.,1.],'world'))
    ref=pose([.2,0.,.55,0.,0.,0.,1.],'panda_hand')
    assert align([a,b],given,candidate,fk,base,ref)
    assert not align([a,b],given,candidate,fk,base,ref,excluded_joint_stamps={b['stamp_ns']})


@pytest.mark.parametrize(('tail_angles','expected'),[
    ([1.2,1.03,1.01],'persistent_at_lift_end'),([.7,1.,.4],'transient_above_limit'),
    ([.7,1.03,.4],'mixed_above_limit_after_lift'),([1.2],'incomplete'),
])
def test_classification_distinguishes_a_peak_from_the_post_lift_tail(tail_angles,expected):
    onset=dict(phase='during',stamp_ns=10,relative_deg=1.4,force=dict(bilateral=True))
    after=[dict(phase='after',stamp_ns=50+10*i,relative_deg=angle,force=dict(bilateral=True))
           for i,angle in enumerate(tail_angles)]
    assert classify([onset]+after,50)[0]==expected
