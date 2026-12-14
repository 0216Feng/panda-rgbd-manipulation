"""Replan from a refused task's predicted lift, then independently check the timed controller interpolant."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import subprocess

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from panda_manipulation_cpp.endpoint_fk import EndpointFk,propose_hand_branches
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.ik_consistency import ARM,source_position_domains
from panda_manipulation.outside_connection import connect,time_section
from panda_manipulation.shared_payload_contact import phase_errors
from check_standoff import arm,digest,hand_goal,save_request
from hashlib import sha256
from replay_certified_carry_pair import model_parameters,ROOT,require
from run import endpoint_scene,serialize


def audit(folder,out):
    result=json.loads((folder/'result.json').read_text());task=result['pipeline_result']
    require(result['final_state']=='FAILED' and result['strict_shutdown_verified'] and task['model_palm_clearance']
            and not task['arm_action_deadline_events'] and not task['gripper_command_history'],'not a refused pre-motion source')
    row,=[r for r in task['grasp_candidate_prevalidation_results'] if r.get('loaded_path_checks') and
          r['loaded_path_checks'][-1]['stage'].startswith('descent_') and r['preclose_approach_valid']]
    events=task['private_prediction_events'];endpoint,=[v for v in row['place_endpoint_checks'] if v['endpoint_valid']]
    transfer,=[v for v in row['loaded_path_checks'] if v['stage']=='transfer']
    place_event=events[endpoint['private_prediction_sequence']-1];carry_event=events[transfer['private_prediction_sequence']-1]
    require(transfer['success'] and not place_event['errors'] and place_event['mode']==0 and
            not carry_event['errors'] and carry_event['mode']==1 and carry_event['source_expected']==place_event['source_expected']
            and place_event['source_phase']==carry_event['source_phase']=='APPROACH_WORLD','nominal source differs')
    def request(e):
        req,_=serialize(Query.Request,e['request']);require(req.payload==req.start_state.attached_collision_objects[0].object,
            'private payload differs');req.source_phase='READY_WORLD';return req
    carry=request(carry_event);release=request(place_event);goal=np.array(hand_goal(release));start=arm(carry)
    require(carry.payload==release.payload and np.max(abs(np.array(hand_goal(carry))[:3]-goal[:3]-[0,0,.12]))<1e-8,
            'original pre-place does not bind release and payload')
    ready=task['payload_contact_events'][0]['observed'];require(not phase_errors(ready,'READY_WORLD'),'wrong world ownership')
    a=task['start_scene_admission'];params=model_parameters(a,dict(finger_contact_profile='stock'))
    fk=EndpointFk(params['robot_description']);lim=source_position_domains(params['robot_description'])
    lo,hi=(np.array(lim[k]) for k in ('lower_bounds','upper_bounds'))
    require(out.is_relative_to(ROOT/'artifacts/runs') and not out.exists(),'fresh local output required')
    out.mkdir();cfg=out/'params.yaml';cfg.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    binary=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
    model=endpoint_scene(a,ready);cases={};limits=np.array([[params['robot_description_planning']['joint_limits'][n][k]
        for k in ('max_velocity','max_acceleration','max_jerk')] for n in ARM])
    for branch in propose_hand_branches(goal,lo,hi):
        key=f'{branch.wrist_index}-{branch.branch}';case=cases[key]=dict(passed=False)
        work=out/key;work.mkdir();(work/'scene-0.cdr').write_bytes(model)
        def inspect(mode,ids):
            schedule=work/(mode[2:]+'.txt');schedule.write_text(''.join(f'{i} 0\n' for i in ids))
            proc=subprocess.run([str(binary),str(work),str(schedule),mode,'--ros-args','--params-file',str(cfg)],
                text=True,capture_output=True,timeout=90)
            (work/(mode[2:]+'.log')).write_text(proc.stdout+proc.stderr);proc.check_returncode()
            return [s.split() for s in proc.stdout.splitlines()]
        try:
            carry_curve,down_curve=connect(fk,start,branch.joints,goal,.12,lo,hi)
            stages=case['stages']=[];last=start
            for k,(section,n,source,scales,mode) in enumerate(((carry_curve,4,carry,[.03,.02,1.],'--level-transfer-spline'),
                    (down_curve,6,release,[.01,.01,1.],'--outside-descent-spline'))):
                target=goal.copy();target[2]+=0. if k else .12
                timed=time_section(fk,section,target,limits,descent=bool(k));ids=[]
                require(len(timed)==n,'unexpected timed section count')
                for j,(path,expected,duration,length) in enumerate(timed):
                    idx=len(stages);ids.append(idx)
                    req=deepcopy(source);req.start_state.attached_collision_objects.clear()
                    req.velocity_scaling,req.acceleration_scaling=scales[:2];req.max_step=.001
                    q0,q1=[np.array(p.positions) for p in (path.points[0],path.points[-1])]
                    require(np.max(abs(q0-last))<=1e-8,'joint discontinuity between stages')
                    last=q1;arm(req,q0)
                    for axis,v in zip('xyz',expected[:3]):setattr(req.waypoints[0].position,axis,float(v))
                    err=fk.residual(q1,expected)
                    require(np.max(abs(np.array(err)))<=1e-5,'timed endpoint misses stage pose')
                    save_request(work,str(idx),req);file=work/f'{idx}-spline.cdr';file.write_bytes(serialize_message(path))
                    stages.append(dict(stage=('transfer' if k==0 else 'descent')+f'_{j+1}',knots=len(path.points),
                        duration_s=duration,length_rad=length,path_sha256=digest(file),
                        fields_sha256=sha256(json.dumps(message_to_ordereddict(path),sort_keys=True,separators=(',',':'),
                                                       allow_nan=False).encode()).hexdigest()))
                lines=inspect(mode,ids)
                for idx in ids:
                    s=stages[idx];line,=[l for l in lines if l[:2]==['SPLINE',str(idx)]]
                    if line[2]!='SAMPLED':s.update(refusal=' '.join(line[3:]),passed=False);continue
                    witnesses=[l for l in lines if l[:2]==[('CARRY_FK' if k==0 else 'DESCENT_FK'),str(idx)]]
                    clear=float(line[5]) if line[5]!='NA' else None
                    if int(line[3])==int(line[4]):
                        require(not witnesses and clear is None,'all-colliding stage has an unexpected clearance witness')
                        s.update(samples=int(line[3]),collisions=int(line[4]),clearance_m=None,passed=False,
                                 refusal='all sampled states collided')
                        continue
                    check,=witnesses;errors=list(map(float,check[2:]))
                    progress,=[l for l in lines if l[:2]==['OUTSIDE_PROGRESS',str(idx)]]
                    motion_errors=list(map(float,progress[2:]))
                    require(len(motion_errors)==3 and np.all(np.isfinite(motion_errors)),'invalid progress witness')
                    s.update(samples=int(line[3]),collisions=int(line[4]),clearance_m=clear,limiting_pair=line[6:8],
                        fk_errors=errors,backtrack_m=motion_errors[0],segment_error_m=motion_errors[1],endpoint_error_m=motion_errors[2],
                        passed=bool(int(line[3])==2*s['knots']-1 and int(line[4])==0 and clear is not None and
                        clear>=.005 and max(errors+motion_errors)<=1e-5 and (k==0 or s['duration_s']<=15. and s['length_rad']<=.5)))
            require(np.max(abs(last-branch.joints))<1e-8,'final state differs from generated release branch')
            opened=deepcopy(release);arm(opened,last);save_request(work,'10',opened)
            end,=[l for l in inspect('--released-start',[10]) if l[:2]==['RELEASE','10']]
            gap=float(end[6]) if end[5]=='CLEAR' else None
            require(np.linalg.norm(np.array(list(map(float,end[2:5])))-[.5,-.3,.041])<=1e-5,'released object goal changed')
            case.update(transfer_duration_s=sum(v['duration_s'] for v in stages[:4]),transfer_length_rad=sum(v['length_rad'] for v in stages[:4]),
                        descent_duration_s=sum(v['duration_s'] for v in stages[4:]),samples=sum(v.get('samples',0) for v in stages),
                        open_gap_m=gap,open_pair=end[7:9])
            case['passed']=all(s['passed'] for s in stages) and gap is not None and gap>=.005 and case['transfer_length_rad']<=4.5 and case['transfer_duration_s']<=30.
        except (ValueError,np.linalg.LinAlgError) as exc:case['reason']=str(exc)
    report=dict(cases=cases,candidate=row['candidate_id'],source_sha256=digest(folder/'result.json'),checker_sha256=digest(binary),
        snapshot_id=task['controlled_target_snapshot']['snapshot_id'],observation='nominal lift endpoint, not measured execution',
        geometry_origin='fresh analytic IK; no stored joint targets',qualification=False,commands=0)
    (out/'result.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps(cases))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);p.add_argument('out',type=Path)
    args=p.parse_args();audit(args.folder.resolve(),args.out.resolve())
