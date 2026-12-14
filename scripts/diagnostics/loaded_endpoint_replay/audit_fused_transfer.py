"""Grade a high pre-place spline at the measured lift endpoint, without an action client."""
import argparse
from copy import deepcopy
from itertools import product
from pathlib import Path
import sys
import time
import numpy as np
import yaml
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from audit_fresh_outside_chain import load_cdr
from check_corrected_contact import checker
from check_grasp_pitch import assign_pose
from check_standoff import save_request,object_pose,arm,hand_goal
from inspect_endpoint_sensors import ROOT,read,digest,atomic,require
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion,relative_pose
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.carry_time_law import build_pair,time_ns
from panda_manipulation.shared_arm_timing import trajectory_digest


def grade(text,knots,enclose=False):
    cases=[]
    for i in ([13] if enclose else range(27)):
        line,=[l for l in text.splitlines() if l.startswith(f'SPLINE {i} ')]
        fields=line.split()
        require(fields[2] in ('SAMPLED','REFUSED'),'unknown carry audit outcome')
        gap=None;errors=[];passed=False
        if fields[2]=='SAMPLED':
            require(int(fields[3])==2*knots-1 and 0<=int(fields[4])<=int(fields[3]),'incomplete spline sampling')
            gap=float(fields[5]) if fields[5]!='NA' else None
            fk=[l for l in text.splitlines() if l.startswith(f'CARRY_FK {i} ')]
            if gap is not None:
                require(len(fk)==1,'missing route readback')
                errors=list(map(float,fk[0].split()[2:]))
                passed=(int(fields[4])==0 and np.isfinite(gap) and gap>=.005 and len(errors)==3 and
                        all(0<=v<=lim for v,lim in zip(errors,(.001,.01,.002))))
        cases.append(dict(record=line,clearance_m=gap,route_errors=errors,passed=bool(passed)))
    return cases


def midpoint_command(gen,params,fk,req,nominal,*,rate=False):
    from scipy.interpolate import CubicSpline
    from scipy.spatial.transform import Rotation
    from moveit_msgs.msg import RobotTrajectory
    from generate_fused_placement import continuation
    from panda_manipulation.placement_timing import make_stage,rate_stage
    from panda_manipulation.ik_consistency import source_position_domains
    info=read(gen/'result.json');key=info['cases']['45']['local_pair'][1]
    require(info['cases']['45']['reverse_descent_sections'][key]['passed'] and len(req.waypoints)==1,'no matched release branch')
    release=arm(load_cdr(gen/'outside_45'/(key+'.cdr')));at=np.array(fk.pose(release));goal=np.array(hand_goal(req))
    require((Rotation.from_quat(goal[3:]).inv()*Rotation.from_quat(at[3:])).magnitude()<=1e-5,'release hand orientation differs')
    domain=source_position_domains(params['robot_description']);lo,hi=[np.asarray(domain[k]) for k in ('lower_bounds','upper_bounds')]
    _,reverse=continuation(fk,at,goal[:3]-at[:3],release,None,lo,hi)
    end=np.array(nominal.joint_trajectory.points[-1].positions);guide=(end+reverse[-1])/2
    q=arm(req);origin=np.array(fk.pose(q));ts,qs=continuation(fk,origin,goal[:3]-origin[:3],q,guide,lo,hi,transfer=True)
    limits=params['robot_description_planning']['joint_limits']
    caps=np.array([[limits[n][k] for k in ('max_velocity','max_acceleration','max_jerk')] for n in ARM])*[.03,.02,1.]
    curve=CubicSpline(ts,qs,axis=0)
    path,duration=rate_stage(curve,0.,1.,caps) if rate else make_stage(curve,0.,1.,caps,True)
    return RobotTrajectory(joint_trajectory=path),dict(strategy='midpoint_release_posture_rate' if rate else 'midpoint_release_posture',duration_s=duration,nodes=len(qs),
        nominal_end=end.tolist(),release_compatible_high=reverse[-1].tolist(),guide=guide.tolist())


def run(root,binary,out,slow=False,*,live=False,direct=False,enclose=False,midpoint=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh local diagnostic only')
    begin=time.monotonic();folder=root/('transfer_prediction' if live else 'direct_transfer_replay' if direct else 'transfer_replay');lift=read(root/'physical_lift.json')
    require(lift['reached'] and (lift['terminal_status'],lift['moveit_code'])==(4,1),'missing measured lift')
    if live:
        require(slow and not (root/'result.json').exists() and read(root/'plan.json')['carry_checker_sha256']==digest(binary),
                'not an authorized live transfer check')
    else:
        require(read(folder/'lift_audit.json')['capture_sha256']==digest(root/'result.json') and
                read(folder/'result.json')['routes'][0]['fraction']==1.,'missing measured successful source')
    req=load_cdr(folder/'route_0_request.cdr');res=load_cdr(folder/'route_0_response.cdr',Query.Response)
    require(len(req.waypoints)==(1 if direct else 2),'unexpected carry route')
    traj=res.trajectory;source_hash=trajectory_digest(traj);pair=None
    if slow and not midpoint:_,traj,pair=build_pair(traj)
    jt=traj.joint_trajectory;js=req.start_state.joint_state
    require(req.phase=='ATTACHED_TRANSFER' and req.source_phase=='READY_WORLD' and req.mode==Query.Request.CARTESIAN and
            res.valid and res.fraction==1. and res.error_code.val==1 and
            set(js.name)==set(lift['final_joints']) and len(js.position)==len(js.name)==9 and
            max(abs(lift['final_joints'][n]-v) for n,v in zip(js.name,js.position,strict=True))<=(.001 if live else 0.) and list(jt.joint_names)==list(ARM) and
            max(abs(js.position[js.name.index(n)]-v) for n,v in zip(ARM,jt.points[0].positions,strict=True))<=1e-9 and
            0<time_ns(jt.points[-1])<=30_000_000_000,'wrong transfer start, duration or ownership')
    gen=root/'generated';cfg=gen/'matched_params.yaml';src=gen/'outside_45/scene-1.cdr'
    scene=load_cdr(src,PlanningScene);obj,=[v for v in scene.world.collision_objects if v.id=='target_cube']
    from workcell_fk import module_for
    endpoint_fk=module_for(read(gen/'result.json'))
    params=yaml.safe_load(cfg.read_text())['payload_prediction_server']['ros__parameters'];fk=endpoint_fk.EndpointFk(params['robot_description'])
    if midpoint:
        require(slow and direct and enclose,'midpoint proposal requires screened direct route')
        traj,pair=midpoint_command(gen,params,fk,req,traj,rate=read(root/'plan.json').get('finish_workcell',False));jt=traj.joint_trajectory
        require(max(abs(js.position[js.name.index(n)]-v) for n,v in zip(ARM,jt.points[0].positions,strict=True))<=1e-9 and
                0<time_ns(jt.points[-1])<=30_000_000_000,'new transfer changes start or exceeds cap')
    closed=read(root/'contact_lift_preview.json')['measured_joints']
    h=fk.pose([closed[n] for n in ARM]);hand=PoseSpec('panda_link0',Vector3(*h[:3]),Quaternion(*h[3:]))
    box=read(root/'close_candidate.json')['checked'];lo=np.asarray(box['lower_m']);hi=np.asarray(box['upper_m'])
    lift_req=load_cdr(root/'contact_lift_request.cdr');require(lift_req.payload==req.payload,'carried transform differs from lift')
    assign_pose(lift_req.waypoints[0],hand);body=object_pose(lift_req)
    center=np.array(list(body.position.as_dict().values()))
    require(np.all(center>=lo-1e-9) and np.all(center<=hi+1e-9) and
            max(abs(getattr(body.orientation,n)) for n in 'xyz')<1e-7,'nominal carry box outside measured family')
    out.mkdir();raw=serialize_message(jt);(out/'command.cdr').write_bytes(raw);schedule=[]
    for i,p in enumerate(product(*zip(lo,(lo+hi)/2,hi))):
        # Body-to-hand transform was measured at closure. Do not anchor it to the old world after lifting.
        b=PoseSpec('panda_link0',Vector3(*map(float,p)),Quaternion(0.,0.,0.,1.));local=relative_pose(hand,b,'panda_hand')
        sample=deepcopy(req);assign_pose(sample.payload.pose,local)
        assign_pose(obj.primitive_poses[0],b);save_request(out,str(i),sample)
        if not enclose or i==13:
            (out/f'scene-{i}.cdr').write_bytes(serialize_message(scene))
            (out/f'{i}-spline.cdr').write_bytes(raw);schedule.append(f'{i} {i}')
    prepared=time.monotonic();cases=grade(checker(binary,cfg,out,schedule,'--envelope-transfer-spline' if enclose else '--contact-transfer-spline','carry'),len(jt.points),enclose)
    result=dict(source_sha256=digest(root/('physical_lift.json' if live else 'result.json')),route_request_sha256=digest(folder/'route_0_request.cdr'),
        route_response_sha256=digest(folder/'route_0_response.cdr'),source_trajectory=source_hash,command_sha256=digest(out/'command.cdr'),
        command_fields=trajectory_digest(traj),checker_sha256=digest(binary),duration_s=time_ns(jt.points[-1])*1e-9,
        knots=len(jt.points),time_law=pair,passes=sum(r['passed'] for r in cases),cases=cases,enclosing=enclose,family_size=27,
        preparation_s=prepared-begin,checker_and_grade_s=time.monotonic()-prepared,transfer_sent=False,qualification=False)
    atomic(out/'result.json',result);print(result['passes'],cases[0],result['preparation_s'],result['checker_and_grade_s'])
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','binary','output'):p.add_argument(k,type=Path)
    p.add_argument('--slow',action='store_true')
    p.add_argument('--direct',action='store_true')
    a=p.parse_args();run(a.source.resolve(),a.binary.resolve(),a.output.resolve(),a.slow,direct=a.direct)
