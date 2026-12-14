"""Offline audit of a measured contact-lift preview, including payload uncertainty."""
import argparse
from copy import deepcopy
from itertools import product
from pathlib import Path
import sys
import numpy as np
import yaml
from moveit_msgs.msg import PlanningScene,RobotTrajectory
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
from rclpy.serialization import serialize_message
from audit_fresh_outside_chain import load_cdr
from audit_fused_contact import audit
from check_corrected_contact import checker
from check_grasp_pitch import assign_pose
from check_standoff import save_request
from inspect_endpoint_sensors import ROOT,read,require,digest,atomic
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion,relative_pose
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.carry_time_law import set_time


def stopped_lift(start,end):
    a,b=np.asarray(start),np.asarray(end)
    if a.shape!=b.shape or a.shape!=(7,) or not np.isfinite([a,b]).all() or not 0<np.linalg.norm(b-a)<=.3:
        raise ValueError('invalid local lift endpoints')
    path=JointTrajectory(joint_names=list(ARM));dq=b-a
    for i in range(201):
        u=i/200.;s=u**3*(10+u*(-15+6*u))
        point=JointTrajectoryPoint(positions=(a+dq*s).tolist(),velocities=(dq*30*u**2*(1-u)**2/4).tolist(),
            accelerations=(dq*60*u*(1-u)*(1-2*u)/16).tolist())
        set_time(point,i*20_000_000);path.points.append(point)
    return path


def run(root,binary,out,stopped=False,*,before_send=False,enclose=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh local output only')
    if before_send:
        require(stopped and not (root/'result.json').exists() and read(root/'plan.json')['lift_checker_sha256']==digest(binary)
                and read(root/'gazebo_close_result.json')['contact_verified'],'invalid live lift trial')
    else:require(audit(root)['contact_verified'],'no verified contact')
    record=read(root/'contact_lift_preview.json');p=root/'contact_lift_trajectory.cdr';path=load_cdr(p,JointTrajectory)
    require(digest(p)==record['spline_sha256'] and trajectory_digest(RobotTrajectory(joint_trajectory=path))==record['geometry_sha256']
            and not record['command_sent'] and not record['physical_lift'],'spline binding differs')
    req=load_cdr(root/'contact_lift_request.cdr')
    q=record['measured_joints'];vals=[q[n] for n in ARM]
    require(dict(zip(req.start_state.joint_state.name,req.start_state.joint_state.position,strict=True))==q and
            max(abs(np.array(path.points[0].positions)-vals))<=1e-9,'not the measured closed start')
    folder=root/'generated';src=folder/'outside_45/scene-1.cdr';scene=load_cdr(src,PlanningScene)
    obj,=[o for o in scene.world.collision_objects if o.id=='target_cube']
    from workcell_fk import module_for
    endpoint_fk=module_for(read(folder/'result.json'))
    config=folder/'matched_params.yaml';fk=endpoint_fk.EndpointFk(yaml.safe_load(config.read_text())['payload_prediction_server']['ros__parameters']['robot_description'])
    at=fk.pose(vals);hand=PoseSpec('panda_link0',Vector3(*at[:3]),Quaternion(*at[3:]))
    envelope=read(root/'close_candidate.json')['checked'];lo=np.array(envelope['lower_m']);hi=np.array(envelope['upper_m'])
    out.mkdir();schedule=[]
    raw=p.read_bytes()
    if stopped:
        path=stopped_lift(path.points[0].positions,path.points[-1].positions)
        raw=serialize_message(path)
    archive=out/'checked_trajectory.cdr';archive.write_bytes(raw)
    delta=np.array(fk.pose(list(path.points[-1].positions))[:3])-at[:3]
    require(np.linalg.norm(delta[:2])<=.001 and abs(delta[2]-.03)<=.001,'wrong lift endpoint')
    for i,xyz in enumerate(product(*zip(lo,(lo+hi)/2,hi))):
        box=PoseSpec('panda_link0',Vector3(*map(float,xyz)),Quaternion(0.,0.,0.,1.))
        assign_pose(obj.primitive_poses[0],box)
        sample=deepcopy(req);assign_pose(sample.payload.pose,relative_pose(hand,box,'panda_hand'))
        save_request(out,str(i),sample)
        if not enclose or i==13:
            (out/f'scene-{i}.cdr').write_bytes(serialize_message(scene))
            (out/f'{i}-spline.cdr').write_bytes(raw);schedule.append(f'{i} {i}')
    text=checker(binary,config,out,schedule,'--envelope-lift-spline' if enclose else '--contact-lift-spline','lift')
    cases=[]
    for i in ([13] if enclose else range(27)):
        line,=[l for l in text.splitlines() if l.startswith(f'SPLINE {i} ')]
        parts=line.split();sampled=parts[2]=='SAMPLED'
        require(sampled or parts[2]=='REFUSED','unknown spline outcome')
        fk_lines=[l for l in text.splitlines() if l.startswith(f'LIFT_FK {i} ')]
        gap=float(parts[5]) if sampled and parts[5]!='NA' else None
        err=list(map(float,fk_lines[0].split()[2:])) if len(fk_lines)==1 else []
        ok=(sampled and int(parts[3])==2*len(path.points)-1 and int(parts[4])==0 and gap is not None and gap>=.005
            and len(err)==2 and err[0]<=.001 and err[1]<=.01)
        cases.append(dict(passed=ok,checker_record=line,clearance_m=gap,fk_errors=err))
    result=dict(passes=sum(r['passed'] for r in cases),cases=cases,enclosing=enclose,family_size=27,physical_lift=False,qualification=False,
                command_sent=False,source_sha256=digest(root/('contact_lift_preview.json' if before_send else 'result.json')),input_spline_sha256=digest(p),
                law='four_second_joint_line_quintic' if stopped else 'service',spline_sha256=digest(archive),checker_sha256=digest(binary))
    atomic(out/'result.json',result);print(result['passes'],cases[0])
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','binary','out'):p.add_argument(k,type=Path)
    p.add_argument('--stopped',action='store_true')
    a=p.parse_args();run(a.source.resolve(),a.binary.resolve(),a.out.resolve(),a.stopped)
