"""Regenerate descent from measured carry state; no archived descent nodes or timed paths as inputs."""
import argparse
from copy import deepcopy
from math import ceil,dist
from pathlib import Path
from shutil import copyfile
import sys
import time

import numpy as np
import yaml
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation
from rclpy.serialization import serialize_message
from audit_fresh_outside_chain import load_cdr
from audit_descent_envelope import validate_grid
from check_corrected_contact import checker
from check_grasp_pitch import assign_pose
from check_standoff import arm,object_pose,save_request
from inspect_endpoint_sensors import ROOT,read,require,atomic,digest
from measured_redundant_descent import guided_seed
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion
from panda_manipulation.ik_consistency import ARM,source_position_domains
from panda_manipulation.placement_timing import make_stage,rate_stage


def projection_solver(fk,quaternion,low,high):
    directions=np.eye(7)*1e-5;rot=Rotation.from_quat(quaternion).inv()
    def errors(qs,xyz):
        p=np.array([fk.pose(q) for q in qs])
        return np.column_stack((p[:,:3]-xyz,(rot*Rotation.from_quat(p[:,3:])).as_rotvec()))
    def solve(seed,xyz):
        require(np.isfinite(seed).all() and np.all(seed>=low) and np.all(seed<=high),'guided seed outside joint constraints')
        e=errors(np.vstack((seed+directions,seed-directions)),xyz)
        jac=((e[:7]-e[7:])/2e-5).T;_,s,v=np.linalg.svd(jac,full_matrices=True)
        require(s[-1]>1e-5,'rank loss in measured descent')
        plane=np.vstack((jac,v[-1]));q=seed.copy()
        for _ in range(8):
            err=np.r_[errors([q],xyz)[0],v[-1]@(q-seed)]
            if np.max(abs(err))<=1e-10:return q
            q-=np.linalg.solve(plane,err)
            require(np.isfinite(q).all() and np.all(q>=low) and np.all(q<=high) and np.max(abs(q-seed))<=.03,
                    'descent correction outside joint constraints')
        raise ValueError('local descent projection did not converge')
    return solve,errors


def fast_local_step(fk,goal,seed,lo,hi):
    solve,errors=projection_solver(fk,goal[3:],lo,hi)
    try:q=solve(np.asarray(seed),np.asarray(goal[:3]))
    except (ValueError,np.linalg.LinAlgError):return dict(kinematic=False,joints=list(seed),pos_m=None,rot_rad=None)
    e=errors([q],np.asarray(goal[:3]))[0]
    return dict(kinematic=True,joints=q.tolist(),pos_m=float(np.linalg.norm(e[:3])),rot_rad=float(np.linalg.norm(e[3:])))


def continuation(fk,origin,span,start,release,low,high,*,transfer=False,retreat=False):
    """Project a guided seed in the local null plane, rejecting singular, large or unbounded steps."""
    n=ceil(np.linalg.norm(span)/.001)
    require((not transfer and np.allclose(span,[0.,0.,.12],rtol=0,atol=1e-10)) if retreat else 120<n<=(500 if transfer else 240),
            'unexpected continuation length')
    solve_at,errors=projection_solver(fk,origin[3:],low,high)
    def solve(seed,t):return solve_at(seed,origin[:3]+t*span)
    require(np.isfinite(start).all() and np.all(start>=low) and np.all(start<=high),'measured start outside joint constraints')
    qs=[np.asarray(start)];ts=list(np.linspace(0,1,n+1))
    for i,t in enumerate(ts[1:]):
        q=solve(qs[-1] if release is None else guided_seed(qs[-1],release,n-i),t)
        require(np.max(abs(q-qs[-1]))<=.03,'descent joint jump')
        qs.append(q)
    for level in range(4):
        refined=[qs[0]];times=[ts[0]]
        for q,p,a,b in zip(qs[:-1],qs[1:],ts[:-1],ts[1:],strict=True):
            fractions=np.linspace(0,1,max(4,ceil(np.max(abs(p-q))/.001))+1)
            errs=errors(q+np.outer(fractions,p-q),origin[:3]+np.outer(a+fractions*(b-a),span))
            if max(np.linalg.norm(errs[:,:3],axis=1).max(),np.linalg.norm(errs[:,3:],axis=1).max())>1e-5:
                require(level<3,'descent interpolation still invalid')
                mid=solve((p+q)/2,(a+b)/2)
                require(max(np.max(abs(mid-q)),np.max(abs(mid-p)))<=.03,'refinement jump')
                refined.append(mid);times.append((a+b)/2)
            refined.append(p);times.append(b)
        require(len(refined)<=1025,'descent geometry exhausted budget')
        if len(refined)==len(qs):return np.array(ts),np.array(qs)
        qs,ts=refined,times
    raise ValueError('unverified descent interpolation')


def generate(root,out,binary,*,live=False,fk=None):
    began=time.monotonic()
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,out,binary)) and not out.exists(),'fresh local placement required')
    carry=read(root/'physical_transfer.json');gen=root/'generated';g=read(gen/'result.json');cfg=gen/'matched_params.yaml'
    require(carry['reached'] and (carry['terminal_status'],carry['moveit_code'])==(4,1),'unverified physical source')
    if live:require(read(root/'plan.json')['placement_checker_sha256']==digest(binary) and not (root/'result.json').exists(),'not a live placement')
    else:require(carry==read(root/'result.json')['physical_transfer'],'source identity differs')
    params=yaml.safe_load(cfg.read_text())['payload_prediction_server']['ros__parameters'];urdf=params['robot_description']
    if fk is None:
        from workcell_fk import module_for
        fk=module_for(g).EndpointFk(urdf)
    key=g['cases']['45']['local_pair'][1];require(g['cases']['45']['reverse_descent_sections'][key]['passed'],'unchecked release seed')
    release=arm(load_cdr(gen/'outside_45'/(key+'.cdr')));q=np.array([carry['final_joints'][n] for n in ARM])
    req=load_cdr(root/'transfer_prediction/route_0_request.cdr')
    req.phase='ATTACHED_DESCENT';req.mode=req.IK;req.velocity_scaling=req.acceleration_scaling=.01
    js=req.start_state.joint_state
    require(set(js.name)==set(carry['final_joints']) and not req.start_state.attached_collision_objects,'unknown measured start')
    js.position=[carry['final_joints'][n] for n in js.name];js.velocity=[];js.effort=[]
    origin=np.asarray(fk.pose(q));req.waypoints=req.waypoints[-1:]
    assign_pose(req.waypoints[0],PoseSpec('panda_link0',Vector3(*origin[:3]),Quaternion(*origin[3:])))
    center=object_pose(req).position.as_dict()
    span=np.array([g['place']['position'][k]-center[k] for k in 'xyz'])
    require(-.24<span[2]<-.12 and np.linalg.norm(span[:2])<=.002,'wrong placement corridor')
    limits=source_position_domains(urdf);t0=time.monotonic()
    ts,qs=continuation(fk,origin,span,q,release,*[np.asarray(limits[k]) for k in ('lower_bounds','upper_bounds')])
    curve=CubicSpline(-span[2]*ts,qs,axis=0);cut=np.r_[0.,-span[2]-np.arange(6,-1,-1)*.02]
    caps=np.array([[params['robot_description_planning']['joint_limits'][n][k] for k in ('max_velocity','max_acceleration','max_jerk')]
                   for n in ARM])*[.01,.01,1.]
    t1=time.monotonic();out.mkdir();copyfile(gen/'outside_45/scene-1.cdr',out/'scene-0.cdr')
    closed=read(root/'contact_lift_preview.json')['measured_joints'];at=np.asarray(fk.pose([closed[n] for n in ARM]))
    rot=Rotation.from_quat(at[3:]);points=[];family=root/'before_lift_sweep'
    checked=read(family/'result.json')
    require(checked['passes']==len(checked['cases'])==(1 if checked.get('enclosing') else 27) and checked.get('family_size',27)==27,
            'no bound closure family')
    for i in range(27):
        f=family/f'{i}.cdr';msg=load_cdr(f);body=msg.payload.pose
        require((rot*Rotation.from_quat([getattr(body.orientation,k) for k in 'xyzw'])).magnitude()<1e-8 and
                list(msg.payload.primitives[0].dimensions)==[.05,.05,.08] and msg.payload.primitive_poses==req.payload.primitive_poses,
                'payload family mismatch')
        points.append(at[:3]+rot.apply([getattr(body.position,k) for k in 'xyz']))
        copyfile(f,out/f'family-{i}.cdr')
    envelope=read(root/'close_candidate.json')['checked']
    validate_grid(points,np.asarray(envelope['lower_m']),np.asarray(envelope['upper_m']))
    b=req.payload.pose
    nominal=at[:3]+rot.apply([getattr(b.position,k) for k in 'xyz'])
    require(np.all(nominal>=np.array(envelope['lower_m'])-1e-9) and np.all(nominal<=np.array(envelope['upper_m'])+1e-9)
            and (rot*Rotation.from_quat([getattr(b.orientation,k) for k in 'xyzw'])).magnitude()<1e-8,'nominal load outside upright bounds')
    middle=load_cdr(out/'family-13.cdr').payload
    stages=[];last=q
    for i,(a,b) in enumerate(zip(cut,cut[1:])):
        path,duration=(rate_stage(curve,a,b,caps) if live and read(root/'plan.json').get('finish_workcell')
                       else make_stage(curve,a,b,caps,True))
        stage=deepcopy(req);stage.payload=deepcopy(middle);arm(stage,path.points[0].positions)
        require(np.max(abs(last-path.points[0].positions))<=1e-9,'stage discontinuity')
        target=origin[:3]+span*(b/-span[2])
        for k,v in zip('xyz',target,strict=True):setattr(stage.waypoints[0].position,k,v)
        target_hand=np.asarray(fk.pose(path.points[-1].positions))
        require(np.linalg.norm(target_hand[:3]-target)<=1e-5 and
                (Rotation.from_quat(target_hand[3:]).inv()*Rotation.from_quat(origin[3:])).magnitude()<=1e-5,'timed stage misses geometric goal')
        save_request(out,str(i),stage);p=out/f'{i}-spline.cdr';p.write_bytes(serialize_message(path))
        last=np.array(path.points[-1].positions)
        box_target=np.array([center[k] for k in 'xyz'])+span*(b/-span[2])
        stages.append(dict(stage=i,knots=len(path.points),duration_s=duration,goal_m=target.tolist(),box_goal_m=box_target.tolist(),sha256=digest(p)))
    release_req=deepcopy(stage);release_req.payload=deepcopy(req.payload);arm(release_req,last);save_request(out,'7',release_req)
    t2=time.monotonic()
    response=checker(binary,cfg,out,[f'{i} 0' for i in range(7)],'--envelope-descent-spline','envelope')
    for s in stages:
        i=s['stage'];line,=[l for l in response.splitlines() if l.startswith(f'SPLINE {i} ')]
        f=line.split();require(f[2]=='SAMPLED' and int(f[3])==2*s['knots']-1 and int(f[4])==0 and float(f[5])>=.005,'placement command refused: '+line)
        fkline,=[l for l in response.splitlines() if l.startswith(f'DESCENT_FK {i} ')]
        errors=list(map(float,fkline.split()[2:]));require(len(errors)==2 and all(0<=x<=1e-5 for x in errors),'placement FK refused')
        s.update(clearance_m=float(f[5]),fk_errors=errors)
    t3=time.monotonic();response=checker(binary,cfg,out,['7 0'],'--measured-released-start','release')
    line,=[l for l in response.splitlines() if l.startswith('RELEASE 7 ')];f=line.split()
    require(f[5]=='CLEAR' and float(f[6])>=.005 and dist(list(map(float,f[2:5])),[g['place']['position'][k] for k in 'xyz'])<=.001,'release endpoint refused')
    report=dict(stages=stages,geometry_nodes=len(qs),release_record=line,elapsed_s=time.monotonic()-began,
        load_s=t0-began,ik_s=t1-t0,preparation_s=t2-t1,spline_check_s=t3-t2,release_check_s=time.monotonic()-t3,
        checker_sha256=digest(binary),carry_sha256=digest(root/'physical_transfer.json'),controller_goals=0,qualification=False)
    atomic(out/'result.json',report);return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','checker','output'):p.add_argument(k,type=Path)
    a=p.parse_args();r=generate(a.source.resolve(),a.output.resolve(),a.checker.resolve())
    print({k:v for k,v in r.items() if k!='stages'})
