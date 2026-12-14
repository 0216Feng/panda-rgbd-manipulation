"""Test fresh release-to-pre-place continuation on a failed nominal forward candidate (no controller)."""
import argparse
import json
from hashlib import sha256
from pathlib import Path
import subprocess

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix
from panda_manipulation_cpp.endpoint_fk import EndpointFk,propose_hand_branches
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.shared_payload_contact import phase_errors
from check_standoff import arm,save_request,hand_goal
from generate_fused_placement import projection_solver
from replay_certified_carry_pair import model_parameters,ROOT,require
from run import serialize,endpoint_scene


def replay(folder,out,*,clear_palm=False):
    r=json.loads((folder/'result.json').read_text());t=r['pipeline_result']
    require(r['final_state']=='FAILED' and r['strict_shutdown_verified'] and not t['arm_action_deadline_events']
            and t['outside_branch_proposals'] and not t['gripper_command_history'],'requires a clean pre-motion refusal')
    candidate,=[v for v in t['grasp_candidate_prevalidation_results'] if v.get('loaded_path_checks')
                and v['loaded_path_checks'][-1]['stage'].startswith('descent_') and v['preclose_approach_valid']]
    failed=candidate['loaded_path_checks'][-1];endpoint,=[p for p in candidate['place_endpoint_checks'] if p['endpoint_valid']]
    events=t['private_prediction_events'];place=events[endpoint['private_prediction_sequence']-1]
    stop=events[failed['private_prediction_sequence']-1]
    require(place['mode']==0 and place['phase']=='ATTACHED_DESCENT' and place['fraction']==1 and not place['errors']
            and stop['source_expected']==place['source_expected'] and stop['fraction']<1 and
            not place['executed'] and not stop['executed'],'precheck scope differs')
    original=place['request'];req,_=serialize(Query.Request,original)
    require(req.source_phase=='APPROACH_WORLD' and req.payload.header.frame_id=='panda_hand' and
            req.start_state.attached_collision_objects[0].object==req.payload,'payload attachment differs')
    a=t['start_scene_admission'];ready=t['payload_contact_events'][0]['observed']
    require(not phase_errors(ready,'READY_WORLD'),'invalid source scene')
    params=model_parameters(a,dict(finger_contact_profile='stock'));xml=params['robot_description']
    limits=source_position_domains(xml);lo=np.array(limits['lower_bounds']);hi=np.array(limits['upper_bounds'])
    variant={}
    if clear_palm:
        from panda_manipulation.outside_grasp import geometry,CLEAR_PALM,CENTERED
        from panda_manipulation.geometry import pose_from_dict
        from panda_manipulation.stock_pinch_support import verify_palm,verify_mount,palm_clearance
        from check_grasp_pitch import set_hand_preserving_box
        from check_standoff import object_pose
        verify_palm(xml);verify_mount(xml)
        contract=t['shared_grasp_contract'];old=geometry(contract,CENTERED);new=geometry(contract,CLEAR_PALM)
        actual=object_pose(req);old_hand=old['place_pose']
        require(np.allclose(hand_goal(req)[:3],list(old_hand['position'].values()),atol=1e-10,rtol=0) and
                np.allclose(list(actual.position.as_dict().values()),list(contract['place_center']['position'].values()),
                            atol=1e-10,rtol=0),'captured object/palm differ from the centered contract')
        set_hand_preserving_box(req,pose_from_dict(new['place_pose']),actual)
        variant=dict(geometry_policy=CLEAR_PALM,palm_support=palm_clearance(),fixed_object=actual.as_dict())
    fk=EndpointFk(xml);goal=np.array(hand_goal(req));req.source_phase='READY_WORLD'
    require(out.is_relative_to(ROOT/'artifacts/runs') and not out.exists(),'fresh local output required')
    out.mkdir();(out/'scene-0.cdr').write_bytes(endpoint_scene(a,ready));settings=out/'model.yaml'
    settings.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    solver,_=projection_solver(fk,goal[3:],lo,hi)
    checker=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
    def inspect(schedule,mode,stem):
        txt=out/(stem+'.txt');txt.write_text('\n'.join(schedule)+'\n')
        run=subprocess.run([str(checker),str(out),str(txt),mode,'--ros-args','--params-file',str(settings)],
                           capture_output=True,text=True,timeout=90)
        (out/(stem+'.log')).write_text(run.stdout+run.stderr);run.check_returncode()
        return run.stdout
    edges=[];releases=[];cases={}
    for b in propose_hand_branches(goal,lo,hi):
        key=f'{b.wrist_index}-{b.branch}';qs=[np.array(b.joints)];case=cases[key]={}
        for i in range(121):
            xyz=goal[:3]+[0,0,i*.001]
            if i:
                try:qs.append(solver(qs[-1],xyz))
                except (ValueError,np.linalg.LinAlgError) as e:case.update(stop=str(e));break
            arm(req,qs[-1])
            for axis,v in zip('xyz',xyz):setattr(req.waypoints[0].position,axis,float(v))
            save_request(out,f'{key}-{i}',req)
            if i:edges.append(f'{key}-{i-1} 0 {key}-{i}')
            else:releases.append(f'{key}-0 0')
        case['reverse_edges']=len(qs)-1;case['section_lengths_rad']=[float(np.linalg.norm(np.diff(qs[j:j+21],axis=0),axis=1).sum())
            for j in range(0,len(qs)-20,20)]
    require(edges and releases,'no generated release branches')
    lines=[l.split() for l in inspect(edges,'--edges','edges').splitlines() if l.startswith('EDGE ')]
    release={l.split()[1]:l.split() for l in inspect(releases,'--released-start','release').splitlines() if l.startswith('RELEASE ')}
    require(len(lines)==len(edges) and set(release)=={r.split()[0] for r in releases},'checker coverage differs')
    for k,c in cases.items():
        sel=[l for l in lines if l[1].rsplit('-',1)[0]==k]
        require(len(sel)==c['reverse_edges'],'branch coverage differs')
        clear=[float(l[6]) for l in sel if l[6]!='NA']
        c.update(collisions=sum(int(l[3]) for l in sel),minimum_sampled_clearance_m=min(clear) if clear else None,
                 max_position_error_m=max((float(l[4]) for l in sel),default=None),max_angle_error_rad=max((float(l[5]) for l in sel),default=None))
        row=release[k+'-0'];c.update(release_clear=row[5]=='CLEAR',release_clearance_m=float(row[6]) if row[5]=='CLEAR' else None,
            release_limiting_pair=row[7:9] if row[5]=='CLEAR' else None)
        c['screen_passed']=bool(c['reverse_edges']==120 and not c['collisions'] and c['release_clear'] and
            c['release_clearance_m']>=.005 and c['minimum_sampled_clearance_m']>=.005 and max(c['section_lengths_rad'])<=.5 and
            max(c['max_position_error_m'],c['max_angle_error_rad'])<=1e-5)
    report=dict(**variant,raw_task_sha256=sha256((folder/'result.json').read_bytes()).hexdigest(),
        candidate=candidate['candidate_id'],failed_stage=failed['stage'],failed_fraction=stop['fraction'],
        source_snapshot_id=t['controlled_target_snapshot']['snapshot_id'],model_sha256=a['robot_description_sha256'],
        original_verdict='FAILED',qualification=False,actions=0,transfer_checked=False,timed=False,cases=cases)
    (out/'audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps(report))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--clear-palm',action='store_true')
    a=p.parse_args();replay(a.folder.resolve(),a.out.resolve(),clear_palm=a.clear_palm)
