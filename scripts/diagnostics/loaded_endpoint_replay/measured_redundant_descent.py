"""Offline continuation from actual high pre-place, biased toward this run's screened release posture."""
import argparse
from copy import deepcopy
from math import ceil,dist
from pathlib import Path
from shutil import copyfile
import sys
import numpy as np
import yaml
from audit_fresh_outside_chain import load_cdr
from check_corrected_contact import checker,lift_edges
from check_standoff import arm,hand_goal,save_request
from compare_center_pad_shift import local_step
from inspect_endpoint_sensors import ROOT,read,digest,atomic,require
from panda_manipulation.ik_consistency import ARM,source_position_domains


def guided_seed(q,release,remaining):
    if remaining<1:raise ValueError('no remaining descent samples')
    change=(release-q)/remaining
    return q+change/max(1.,np.max(np.abs(change))/.012)


def edge_ok(e):
    return (e['collision_samples']==0 and e['clearance_m'] is not None and e['clearance_m']>=.005 and
            e['position_error_m']<=1e-5 and e['rotation_error_rad']<=1e-5)


def run(root,binary,out,high=False,refine=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh replay only')
    replay=root/'placement_replay';prior=read(replay/'result.json');op=read(root/'physical_transfer.json')
    require(prior['physical_transfer_verified'] and prior['capture_sha256']==digest(root/'result.json') and
            op==read(root/'result.json')['physical_transfer'] and op['reached'],'no verified physical carry')
    orig=load_cdr(replay/'descent_request.cdr');g=root/'generated';gen=read(g/'result.json')
    case=g/'outside_45';key=gen['cases']['45']['local_pair'][1]
    require(gen['cases']['45']['reverse_descent_sections'][key]['passed'],'unscreened release seed')
    release=arm(load_cdr(case/(key+'.cdr')));q=arm(orig)
    require(np.array_equal(q,[op['final_joints'][n] for n in ARM]) and orig.phase=='ATTACHED_DESCENT','wrong measured start')
    sys.path.insert(0,str(ROOT/'artifacts/runs/coupled_clearance_fk_20261118'));import endpoint_fk
    require(digest(Path(endpoint_fk.__file__))==gen['fk_sha256'],'FK differs')
    config=g/'matched_params.yaml';urdf=yaml.safe_load(config.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk=endpoint_fk.EndpointFk(urdf);domain=source_position_domains(urdf);lo,hi=[np.asarray(domain[k]) for k in ('lower_bounds','upper_bounds')]
    origin=np.array(fk.pose(q));goal=np.array(hand_goal(orig));span=goal[:3]-origin[:3]
    require(span[2]<0 and np.linalg.norm(span[:2])<=.002,'wrong descent corridor')
    n=ceil(np.linalg.norm(span)/.001)
    out.mkdir();copyfile(case/'scene-1.cdr',out/'scene-1.cdr');expected=[];rows=[];schedule=[];refusal=None
    # Separate high-pose self-motion is a control for merging the same redundancy change into descent.
    hold=ceil(max(abs(release-q))/.008) if high else 0
    for i in range(hold+n+1):
        t=max(0,i-hold)/n;xyz=origin[:3]+span*t;req=deepcopy(orig);req.mode=req.IK
        for k,v in zip('xyz',xyz,strict=True):setattr(req.waypoints[0].position,k,v)
        if i:
            seed=guided_seed(q,release,max(1,hold-i+1) if i<=hold else n+hold-i+1)
            answer=local_step(fk,np.r_[xyz,goal[3:]],seed,lo,hi);new=np.array(answer['joints'])
            delta=max(abs(new-q))
            if not answer['kinematic'] or delta>.03:
                refusal=dict(step=i,kinematic=answer['kinematic'],max_delta_rad=delta);break
            expected.append((str(i-1),max(4,ceil(delta/.001))+1));schedule.append(f'{i-1} 1 {i}');q=new
        arm(req,q);save_request(out,str(i),req);rows.append(q.tolist())
    edges=lift_edges(checker(binary,config,out,schedule,'--redundant-descent-edges','geometry'),expected) if schedule else []
    order=list(range(len(rows)));history=[]
    if refine and len(edges)==hold+n:
        for level in range(3):
            failures=[j for j,e in enumerate(edges) if not edge_ok(e)]
            if not failures or len(edges)+len(failures)>1024:break
            if any(edges[j]['collision_samples'] or edges[j]['clearance_m'] is None or edges[j]['clearance_m']<.005 for j in failures):break
            inserted={};sub=[];expect=[]
            for j in failures:
                a,b=order[j:j+2];left,right=[load_cdr(out/f'{k}.cdr') for k in (a,b)]
                mid=deepcopy(left);at=(np.array(hand_goal(left))+hand_goal(right))/2
                seed=(arm(left)+arm(right))/2;ans=local_step(fk,at,seed,lo,hi);qm=np.array(ans['joints'])
                if not ans['kinematic'] or max(max(abs(qm-arm(left))),max(abs(qm-arm(right))))>.03:break
                for k,v in zip('xyz',at[:3],strict=True):setattr(mid.waypoints[0].position,k,v)
                arm(mid,qm);idx=len(rows);rows.append(qm.tolist());save_request(out,str(idx),mid);inserted[j]=idx
                for u,v,x,y in ((a,idx,arm(left),qm),(idx,b,qm,arm(right))):
                    expect.append((str(u),max(4,ceil(max(abs(x-y))/.001))+1));sub.append(f'{u} 1 {v}')
            if len(inserted)!=len(failures):break
            evidence=lift_edges(checker(binary,config,out,sub,'--redundant-descent-edges',f'refine_{level}'),expect)
            cache={int(e['key']):e for e in evidence}
            seq=[];new=[]
            for j,(a,e) in enumerate(zip(order[:-1],edges,strict=True)):
                seq.append(a)
                if j in inserted:
                    seq.append(inserted[j]);new.extend((cache[a],cache[inserted[j]]))
                else:new.append(e)
            history.append(dict(round=level+1,split=len(inserted)));order=seq+[order[-1]];edges=new
        atomic(out/'ordered_nodes.json',order)
    bad=[e for e in edges if not edge_ok(e)]
    release_record=None;released=False
    if refusal is None and len(edges)==len(order)-1:
        idx=order[-1]
        text=checker(binary,config,out,[f'{idx} 1'],'--measured-released-start','release')
        release_record,=[l for l in text.splitlines() if l.startswith(f'RELEASE {idx} ')]
        fields=release_record.split();place=gen['place']['position']
        released=(fields[5]=='CLEAR' and float(fields[6])>=.005 and dist(list(map(float,fields[2:5])),[place[k] for k in 'xyz'])<=.001)
    result=dict(source_sha256=digest(root/'result.json'),goal_m=goal.tolist(),checker_sha256=digest(binary),expected_edges=n+hold+sum(h['split'] for h in history),
                checked_edges=len(edges),failed_edges=len(bad),first_refused=bad[0] if bad else None,
                kinematic_refusal=refusal,minimum_gap_m=min((e['clearance_m'] for e in edges if e['clearance_m'] is not None),default=None),
                collision_samples=sum(e['collision_samples'] for e in edges),release_record=release_record,
                final_vs_release_rad=float(max(abs(q-release))),released_start_clear=released,
                geometry_pass=not bad and refusal is None and len(edges)==len(order)-1 and released,upper_hold_steps=hold,refinement=history,
                timing_verified=False,command_sent=False,qualification=False)
    atomic(out/'result.json',result);print(result)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','binary','output'):p.add_argument(k,type=Path)
    p.add_argument('--high-first',action='store_true')
    p.add_argument('--refine-fk',action='store_true',help='subdivide only FK-error edges; never repair a collision verdict with finer sampling')
    a=p.parse_args();run(a.source.resolve(),a.binary.resolve(),a.output.resolve(),a.high_first,a.refine_fk)
