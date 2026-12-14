from copy import deepcopy
import json
import pytest
from panda_manipulation.held_state_window import (
    COMPACT_SCHEMA,SCHEMA,ContactContinuityError,IncompleteWindow,attachment_evidence,calibrated_attachment_evidence,
    coherent_snapshot,decode_receipts,
)
from panda_manipulation.postplan_hold import TARGET,FINGERS


def row(wall,stamp,seq,gid):
    return dict(wall_ns=wall,stamp_ns=stamp,received_ros_ns=stamp,sequence=seq,publisher=gid,valid_stamp=True)


def fixture():
    contacts=[dict(row(1_000_000_000+i*5_000_000,2_000_000_000+i*5_000_000,4+i,'a'*32),
                   complete=True,pairs=[[TARGET,f] for f in FINGERS]) for i in range(8)]
    raw=dict(schema=SCHEMA,read_ns=1_039_000_000,contact_dropped_until_ns=0,pose_dropped_until_ns=0,
             contacts=contacts,poses=[dict(row(1_028_000_000,2_025_000_000,5,'b'*32),frame='panda_table',
                                        child='target_cube',xyz=[.5,.2,.8],xyzw=[0.,0.,0.,1.])])
    kw=dict(began_ns=1_000_000_000,read_ns=1_040_000_000,ros_ns=2_039_000_000,stable_joint_ns=2_020_000_000,
            source_frame='panda_table',expected_publishers={'contact':'a'*32,'pose':'b'*32})
    return raw,kw


def pose(frame,x,y,z):
    return dict(frame_id=frame,position=dict(x=x,y=y,z=z),orientation=dict(x=0.,y=0.,z=0.,w=1.))


def test_coherent_snapshot_requires_matching_geometry_but_never_sends():
    raw,kw=fixture();v=coherent_snapshot(raw,**kw)
    assert v['contact_count']==8 and v['commands_sent']==0 and v['pose_stamp_ns']==2_025_000_000
    hand=pose('world',.5,.2,.75);expected=pose('panda_hand',0.,0.,.05)
    passed=attachment_evidence(v,hand,expected)
    assert passed['passed'] and passed['actual_in_hand']['position']['z']==pytest.approx(.05)
    drift=attachment_evidence(v,hand,pose('panda_hand',.0021,0.,.05))
    assert not drift['passed'] and drift['translation_m']==pytest.approx(.0021)
    assert drift['delta_hand_m']['x']==pytest.approx(-.0021) and drift['rotation_rad']==0.


def test_pose_must_be_bracketed_by_stationary_feedback():
    raw,kw=fixture()
    with pytest.raises(IncompleteWindow,match='no acquired pose'):
        coherent_snapshot(raw,**kw,joint_through_ns=2_024_999_999)
    assert coherent_snapshot(raw,**kw,joint_through_ns=2_025_000_000)['commands_sent']==0


def test_compact_transport_retains_collision_order_duplicates_and_original_clock_fields():
    raw,kw=fixture()
    raw['contacts'][0]['pairs'] += [raw['contacts'][0]['pairs'][1]]
    values=['a'*32,'b'*32,TARGET,*FINGERS,'panda_table','target_cube']
    encoded=deepcopy(raw);encoded.update(schema=COMPACT_SCHEMA,symbols=values)
    for row in encoded['contacts']:
        row.update(publisher=values.index(row['publisher']),pairs=[[values.index(k) for k in p] for p in row['pairs']])
    for row in encoded['poses']:
        for key in ('publisher','frame','child'):row[key]=values.index(row[key])
    result=decode_receipts(json.dumps(encoded),compact=True)
    assert result==raw and coherent_snapshot(result,**kw)==coherent_snapshot(raw,**kw)
    with pytest.raises(ValueError,match='transport schema'):
        decode_receipts(json.dumps(encoded),compact=False)
    for invalid in (True,-1,len(values)):
        encoded['contacts'][0]['pairs'][0][0]=invalid
        with pytest.raises(ValueError,match='symbol index'):
            decode_receipts(json.dumps(encoded),compact=True)


def test_fixed_initial_visual_offset_does_not_mask_actual_motion():
    cal=dict(nominal_object_pose=pose('panda_link0',.547,0.,.04),
        reference=dict(sample=dict(pose=pose('world',.55,0.,.76))),
        observation=dict(sample=dict(pose=pose('world',.55,.01,.86)),fk_sampling=dict(response_poses=[
            pose('world',.55,.01,.75),pose('world',0.,0.,.72)])),
        measured_object_in_hand_pose=pose('panda_hand',-.003,0.,.11))
    hand=pose('world',.60,.05,.75)
    result=calibrated_attachment_evidence(dict(pose=pose('world',.60,.05,.86)),hand,cal)
    assert result['passed'] and not result['raw_against_model']['passed']
    slipped=calibrated_attachment_evidence(dict(pose=pose('world',.6021,.05,.86)),hand,cal)
    assert not slipped['passed']
    assert slipped['physical']['translation_m']==pytest.approx(.0021)
    assert slipped['model']['translation_m']==pytest.approx(.0021)


def test_lost_contact_is_terminal_even_while_pose_not_yet_available():
    raw,kw=fixture()
    raw['poses']=[]
    raw['contacts'][0]['pairs'].pop()
    with pytest.raises(ValueError,match='non-bilateral') as caught:coherent_snapshot(raw,**kw)
    assert not isinstance(caught.value,IncompleteWindow)


def test_pad_guard_refuses_stock_mixed_and_non_pad_contacts():
    from panda_manipulation.finger_contact_geometry import FLAT, collision_names

    raw,kw=fixture()
    with pytest.raises(ValueError,match='non-bilateral'):
        coherent_snapshot(raw,**kw,contact_profile=FLAT)
    for row in raw['contacts']:
        row['pairs']=[[TARGET,name] for name in collision_names(FLAT)]
    assert coherent_snapshot(raw,**kw,contact_profile=FLAT)['contact_count']==8
    with pytest.raises(ValueError,match='non-bilateral'):
        coherent_snapshot(raw,**kw)
    for name in (FINGERS[0], 'table', collision_names(FLAT)[1]+'_suffix'):
        mixed=deepcopy(raw)
        mixed['contacts'][0]['pairs'].append([TARGET,name])
        with pytest.raises(ValueError,match='non-bilateral'):
            coherent_snapshot(mixed,**kw,contact_profile=FLAT)


def test_wall_gap_refuses_even_with_consecutive_contacts_and_simulation_stamps():
    raw,kw=fixture()
    for item in raw['contacts'][4:]:item['wall_ns']+=47_242_000
    raw['read_ns']+=47_242_000
    kw['read_ns']+=47_242_000
    with pytest.raises(ContactContinuityError) as error:
        coherent_snapshot(raw,**kw)
    assert error.value.witness==dict(kind='monotonic_receipt',sequence_delta=1,source_delta_ns=5_000_000,
                                     receipt_delta_ns=52_242_000,previous_sequence=7,following_sequence=8)


@pytest.mark.parametrize('fault',['overflow','two_publishers','future','lose_then_recover','foreign','truncated','gap',
    'last_pose_before_stationary','wrong_frame','pose_foreign','nan','stale_last_contact','window','unknown_seq'])
def test_incomplete_or_invalid_history_cannot_certify_hold(fault):
    raw,kw=fixture()
    if fault=='overflow':raw['contact_dropped_until_ns']=kw['began_ns']
    if fault=='two_publishers':raw['contacts'][2]['publisher']='c'*32
    if fault=='future':raw['contacts'][-1]['stamp_ns']=2_040_000_000
    if fault=='lose_then_recover':raw['contacts'][3]['pairs'].pop()
    if fault=='foreign':raw['contacts'][2]['pairs'].append([TARGET,'table'])
    if fault=='truncated':raw['contacts'][1]['complete']=False
    if fault=='gap':del raw['contacts'][3]
    if fault=='last_pose_before_stationary':kw['stable_joint_ns']=2_030_000_000
    if fault=='wrong_frame':raw['poses'][0]['child']='other'
    if fault=='pose_foreign':raw['poses'].insert(0,dict(deepcopy(raw['poses'][0]),publisher='c'*32))
    if fault=='nan':raw['poses'][0]['xyz'][1]=float('nan')
    if fault=='stale_last_contact':raw['contacts']=raw['contacts'][:3]
    if fault=='window':kw['read_ns']=kw['began_ns']+150_000_001
    if fault=='unknown_seq':raw['contacts'][1]['sequence']=2**64-1
    with pytest.raises(ValueError):coherent_snapshot(raw,**kw)
