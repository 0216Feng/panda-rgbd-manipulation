from copy import deepcopy
import pytest

from panda_manipulation.neutral_pre_place import ARM,FINGERS
from panda_manipulation.pick_plan_pipeline import normalized_joint_limit_margin
from panda_manipulation.release_first_pre_place import confirmed


@pytest.mark.parametrize('damage',[None,'owner','place','goal','finger','start','end','nan','executed','fraction','payload','order'])
def test_release_first_binds_both_replies_to_one_nominal_scene(damage):
    names=list(ARM+FINGERS)
    q=[.1,-.6,.2,-2.,.3,1.6,.4];p=q[:];p[0]+=.1
    a=dict(name=names,position=q+[.024,.024]);b=dict(name=names,position=p+[.024,.024])
    def event(seq,mode,goal,joint):
        req=dict(mode=mode,source_phase='APPROACH_WORLD',phase='ATTACHED_DESCENT',header=dict(frame_id='panda_link0'),
                 payload=dict(id='target_cube'),waypoints=[dict(position=goal,orientation='upright')],
                 start_state=dict(joint_state=deepcopy(joint)))
        return dict(sequence=seq,mode=mode,request=req,source_phase=req['source_phase'],phase=req['phase'],
                    executed=False,errors=[],source_validation_errors=[],fraction=1.,source_acquisition_report=dict(valid=True),
                    source_expected=dict(scene=1),source_scene_event_sequence=7)
    place=event(1,0,'place',a);reverse=event(2,1,'pre',a);ik=event(3,0,'pre',b)
    place['release_first_solution']=deepcopy(a);reverse['release_first_path']=[q[:],p[:]]
    evidence=dict(place_sequence=1,place_goal=dict(position='place',orientation='upright',frame_id='panda_link0'),
                  reverse=dict(private_prediction_sequence=2),required_margin=.01,
                  min_margin=min(normalized_joint_limit_margin(ARM,r) for r in (q,p)))
    if damage=='owner':reverse['source_scene_event_sequence']=6
    if damage=='place':place['request']['waypoints'][0]['position']='other'
    if damage=='goal':reverse['request']['waypoints'][0]['position']='other'
    if damage=='finger':ik['request']['start_state']['joint_state']['position'][-1]=0.
    if damage=='start':reverse['release_first_path'][0][0]+=.1
    if damage=='end':reverse['release_first_path'][-1][0]+=.1
    if damage=='nan':reverse['release_first_path'].insert(1,[float('nan')]*7)
    if damage=='executed':reverse['executed']=True
    if damage=='fraction':place['fraction']=.9
    if damage=='payload':reverse['request']['payload']['id']='other'
    if damage=='order':evidence['place_sequence']=2
    assert confirmed(dict(release_first=evidence),[place,reverse,ik],ik) is (damage is None)
