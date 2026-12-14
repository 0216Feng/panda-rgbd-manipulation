"""Same rigid grasp at both endpoints, directed from outside the two negative-Y barriers."""
from collections import Counter,defaultdict
from copy import deepcopy
from math import cos,radians,sin
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from panda_manipulation.resumable_experiment import atomic
from audit_closure_sweep import grade
from check_corrected_contact import checker
from check_grasp_pitch import set_hand_preserving_box,check_sections,sampled_section
from check_standoff import arm,checked_rows,hand_goal,object_pose,save_request
from compare_center_pad_shift import local_step


def outside_hand(box,local_center,elevation):
    a=radians(elevation)
    z=np.array([-cos(a),0.,-sin(a)]);y=np.array([0.,-1.,0.])
    orient=Rotation.from_matrix(np.column_stack((np.cross(y,z),y,z)))
    center=np.array([box.position.as_dict()[k] for k in 'xyz'])
    return PoseSpec('panda_link0',Vector3(*(center-orient.apply(local_center))),Quaternion(*orient.as_quat()))


def screen(hist,h,inverse,fk,lo,hi,binary,params,out,*,trace_release=False,standoff=False):
    source=[deserialize_message((hist/f).read_bytes(),Query.Request) for f in ('0.cdr','2.cdr')]
    boxes=[object_pose(req) for req in source]
    if any(np.linalg.norm(np.array(list(box.orientation.as_dict().values()))-[0,0,0,1])>1e-6 for box in boxes):
        raise ValueError('side approach needs original upright object orientations')
    for key in ('obstacle_block','dynamic_obstacle'):
        obstacle=h['geometry'][key]
        if not all(obstacle['model_pose'][0]+obstacle['size'][0]/2 < b.position.x for b in boxes):
            raise ValueError('outer approach is not on the open X side of both goals')
    pose=hand_goal(source[0])
    center=np.array([boxes[0].position.as_dict()[k] for k in 'xyz'])
    local=Rotation.from_quat(pose[3:]).inv().apply(center-pose[:3])
    if standoff:
        from panda_manipulation.grasp_standoff import OFFSET_M
        local[2]+=OFFSET_M
    return screen_inputs(source,boxes,local,(hist/'scene-1.cdr').read_bytes(),inverse,fk,lo,hi,binary,params,out,
                         trace_release=trace_release)


def _archived_proposals(inverse,pose,lo,hi):
    for i,wrist in enumerate(np.linspace(lo[6]+.1*(hi[6]-lo[6]),hi[6]-.1*(hi[6]-lo[6]),9)):
        seed=[0.,-.785,0.,-2.356,0.,1.571,float(wrist)]
        for slot,q in enumerate(inverse(pose,seed)):
            if np.isfinite(q).all() and np.all(q>=lo) and np.all(q<=hi):
                yield i,slot,q


def screen_inputs(source,boxes,local,scene_bytes,inverse,fk,lo,hi,binary,params,out,*,trace_release=False,elevations=(0,45),balance_release=False,avoid_pair=None,require_short_approach=False,vertical_checker=None,visibility=None,bisector=False,section_solver=local_step,branch_provider=None):
    result={}
    for degree in elevations:
        folder=out/f'outside_{degree}';folder.mkdir();(folder/'scene-1.cdr').write_bytes(scene_bytes)
        proposals=[];evidence=dict(elevation_deg=degree,standoff_in_hand_m=local.tolist());result[str(degree)]=evidence
        for role,base,box in zip(('pick','place'),source,boxes,strict=True):
            req=deepcopy(base);set_hand_preserving_box(req,outside_hand(box,local,degree),box)
            pose=np.asarray(hand_goal(req));states={};schedule=[]
            branches=(_archived_proposals(inverse,pose,lo,hi) if branch_provider is None else
                      ((v.wrist_index,v.branch,np.asarray(v.joints)) for v in branch_provider(pose,lo,hi)))
            for i,slot,q in branches:
                err=fk.residual(q,pose)
                if max(np.linalg.norm(err[:3]),np.linalg.norm(err[3:]))>1e-5:raise ValueError('independent FK differs')
                k=f'{0 if role=="pick" else 1}-{i}-{slot}';arm(req,q);save_request(folder,k,req)
                states[k]=q;schedule.append((k,1))
            passed=[];pairs=Counter()
            if role=='place':
                loaded=checked_rows(binary,params,folder,schedule,'loaded')
                for row in loaded.values():pairs.update(row['contacts'])
                released=checked_rows(binary,params,folder,[(k,1) for k,v in loaded.items() if not v['collision']],'release',True)
                evidence['coarse_release']=released
                if trace_release and not any(not r['collision'] and r['clearance_m']>=MIN_SUFFIX_CLEARANCE for r in released.values()):
                    from posture_branch import trace
                    refined=[];ends={}
                    for k,r in released.items():
                        if r['collision'] or r['clearance_m']<=0:continue
                        for sign in (-1,1):
                            branch,stop=trace(fk,pose,states[k],lo,hi,sign,limit=12)
                            ends[f'{k}:{sign}']=dict(samples=len(branch),stop=stop)
                            for step,q in enumerate(branch):
                                key=f'{k}-{int(sign>0)}-{step}';arm(req,q);save_request(folder,key,req)
                                states[key]=np.asarray(q);refined.append((key,1))
                    extra=checked_rows(binary,params,folder,refined,'continued_loaded')
                    released={**released,**checked_rows(binary,params,folder,[(k,1) for k,r in extra.items() if not r['collision']],'continued_release',True)}
                    evidence.update(trace_ends=ends,continued_loaded_clear=sum(not r['collision'] for r in extra.values()))
                    if balance_release:
                        samples=[];brackets=[]
                        for k,v in list(released.items()):
                            if len(k.split('-'))!=5 or v['collision']:continue
                            prefix,last=k.rsplit('-',1);other=f'{prefix}-{int(last)+1}'
                            w=released.get(other)
                            if (not w or w['collision'] or w['pair']==v['pair']
                                    or max(v['clearance_m'],w['clearance_m'])<MIN_SUFFIX_CLEARANCE):continue
                            brackets.append([k,other])
                            if len(brackets)>8:raise ValueError('release bracket budget exceeded')
                            for t in (1,2,3):
                                guess=(1-t/4)*states[k]+t/4*states[other]
                                proposal=local_step(fk,pose,guess,lo,hi)
                                if not proposal['kinematic']:continue
                                q=np.array(proposal['joints']);key=f'{k}-{t}';arm(req,q);save_request(folder,key,req)
                                states[key]=q;samples.append((key,1))
                        checked=checked_rows(binary,params,folder,samples,'balanced_loaded')
                        released.update(checked_rows(binary,params,folder,[(k,1) for k,v in checked.items() if not v['collision']],
                                                     'balanced_release',True))
                        evidence['release_brackets']=brackets
                clear=[r for r in released.values() if not r['collision']]
                evidence['best_open_clearance']=max(clear,key=lambda r:r['clearance_m']) if clear else None
                expected=np.array([box.position.as_dict()[k] for k in 'xyz'])
                if any(np.linalg.norm(np.array(v['center_m'])-expected)>2e-5 for v in released.values()):raise ValueError('release target moved')
                passed=[k for k,v in released.items() if not v['collision'] and v['clearance_m']>=MIN_SUFFIX_CLEARANCE]
                if avoid_pair is not None:
                    evidence['eligible_before_counterexample_filter']=passed[:]
                    passed=[k for k in passed if released[k]['pair']!=avoid_pair]
                    evidence['previous_limiting_pair']=avoid_pair
                release_clearance={k:released[k]['clearance_m'] for k in passed}
            elif schedule:
                log=checker(binary,params,folder,[f'{k} 1' for k in states],'--closure-sweep','closure')
                lines=defaultdict(list)
                for line in log.splitlines():
                    if line.startswith('GRASP '):lines[line.split()[1]].append(line)
                if lines.keys()!=states.keys():raise ValueError('closure coverage differs')
                for k in states:
                    verdict=grade('\n'.join(lines[k]),k)
                    pairs.update(set(item for line in lines[k] for item in line.split()[6:]))
                    if verdict['passed']:passed.append(k)
            evidence[role]=dict(valid_postures=len(states),passed=passed,contacts=dict(pairs),wrist_values=9)
            proposals.append({k:v for k,v in states.items() if k in passed})
        pick,place=proposals
        if visibility is not None:
            opening={k:.04 for k in ('panda_finger_joint1','panda_finger_joint2')}
            views={k:visibility.estimate(q,opening) for k,q in pick.items()}
            evidence['grasp_view_proposals']=views
            pick={k:q for k,q in pick.items() if views[k]['visible_fraction']>=.5}
        if pick and place:
            ranked=sorted(((-round(release_clearance[j],9) if balance_release else 0.,np.linalg.norm(a-b)),i,j)
                          for i,a in pick.items() for j,b in place.items())
            checked={};down={}
            for _,i,j in ranked:
                if i not in checked:
                    req=deserialize_message((folder/(i+'.cdr')).read_bytes(),Query.Request)
                    sections=folder/('sections-'+i);sections.mkdir();(sections/'scene-1.cdr').write_bytes((folder/'scene-1.cdr').read_bytes())
                    probe=check_sections(req,fk,lo,hi,sections,binary,params,lift_mm=120,solver=section_solver,vertical_checker=vertical_checker,bisector=bisector)
                    checked[i]={k:{f:v for f,v in r.items() if f!='requests'} for k,r in probe.items()}
                    if require_short_approach:
                        ap=checked[i]['approach'];ap['length_limit_rad']=.5
                        ap['passed']=ap['passed'] and ap['sampled_joint_length_rad']<=.5
                    if visibility is not None and checked[i]['approach']['passed']:
                        start=deserialize_message((sections/'1-80.cdr').read_bytes(),Query.Request)
                        estimate=visibility.estimate(arm(start),opening)
                        evidence.setdefault('pregrasp_view_proposals',{})[i]=estimate
                        checked[i]['approach']['passed']=estimate['visible_fraction']>=.5
                if not all(r['passed'] for r in checked[i].values()):continue
                if j not in down:
                    if len(down)>=4:break
                    req=deserialize_message((folder/(j+'.cdr')).read_bytes(),Query.Request)
                    section=folder/('descent-'+j);section.mkdir();(section/'scene-1.cdr').write_bytes((folder/'scene-1.cdr').read_bytes())
                    edge=sampled_section(req,fk,lo,hi,(0.,0.,1.),120,3,section,binary,params,solver=section_solver,edge_mode='--edges')
                    down[j]={k:v for k,v in edge.items() if k!='requests'}
                if down[j]['passed']:
                    evidence['local_pair']=[i,j];break
            evidence.update(pick_sections=checked,reverse_descent_sections=down)
        atomic(folder/'evidence.json',evidence);print(evidence,flush=True)
    return result
