"""Screen opening and strict, timed retreat at a measured held placement. No action client."""
import argparse
from copy import deepcopy
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import numpy as np
import yaml
from scipy.interpolate import CubicSpline
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message
from audit_fresh_outside_chain import load_cdr
from check_corrected_contact import checker
from check_measured_release import object_models,OPEN
from check_standoff import arm,save_request
from check_bounded_connection import parse
from execute_loaded_release import preflight,world_request,placement
from execute_loaded_reorientation import hand_pose
from generate_fused_placement import continuation
from inspect_endpoint_sensors import ROOT,read,digest,require,atomic
from panda_manipulation.ik_consistency import ARM,source_position_domains
from panda_manipulation.shared_hand_execution import JOINTS
from panda_manipulation.start_scene_admission import HOME
from panda_manipulation.placement_timing import make_stage,rate_stage


def run(root,binary,out,rate=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh local preview required')
    began=time.monotonic();audit=read(root/'placement_audit.json')
    require(audit['physical_descent_verified'] and audit['capture_sha256']==digest(root/'result.json') and
            not audit['release_commanded'],'expected independent held endpoint audit')
    final=read(root/'physical_placement_6.json');stream=read(root/'object_observer.json')
    observed=next(p for p in stream['rows'] if p['sequence']==final['endpoint_sequence'])
    return prepare(root,binary,out,observed['pose'],final['final_joints'],audit['capture_sha256'],
                   load_cdr(root/'generated/outside_45/scene-1.cdr',PlanningScene),rate=rate)


def prepare(root,binary,out,pose,q,source_hash,scene,*,rate=False,include_home=True):
    began=time.monotonic();q0=np.array([q[n] for n in ARM]);status=placement(pose)
    require(not out.exists() and status['within_envelope'] and status['settled_geometry_passed'],'held pose not at release target')
    cfg=root/'generated/matched_params.yaml';params=yaml.safe_load(cfg.read_text())['payload_prediction_server']['ros__parameters']
    from workcell_fk import module_for
    endpoint_fk=module_for(read(root/'generated/result.json'))
    urdf=params['robot_description'];fk=endpoint_fk.EndpointFk(urdf);at=np.array(fk.pose(q0));hand=hand_pose(fk,q0)
    req=load_cdr(root/'placement_commands/6.cdr');state=req.start_state
    require(set(state.joint_state.name)==set(q) and not state.attached_collision_objects,'invalid release source')
    state.joint_state.position=[q[n] for n in state.joint_state.name]
    out.mkdir();opening,opened=preflight(out,req,state,hand,pose,scene,SimpleNamespace(checker=binary,parameters=cfg))
    report=dict(capture_sha256=source_hash,checker_sha256=digest(binary),opening_passed=opened,
                opening_sha256=digest(opening/'result.json'),held_geometry=status,command_sent=False,qualification=False)
    if opened:
        lim=source_position_domains(urdf);limits=params['robot_description_planning']['joint_limits']
        caps=np.array([[limits[n][k] for k in ('max_velocity','max_acceleration','max_jerk')] for n in ARM])*[.05,.05,1.]
        t,qs=continuation(fk,at,np.array([0.,0.,.12]),q0,None,np.array(lim['lower_bounds']),np.array(lim['upper_bounds']),retreat=True)
        timing=rate_stage if rate else lambda c,a,b,limits:make_stage(c,a,b,limits,True)
        retreat,rt=timing(CubicSpline(t,qs,axis=0),0.,1.,caps)
        end=np.array(retreat.points[-1].positions);hend=np.array(fk.pose(end))
        require(np.linalg.norm(hend[:3]-at[:3]-[0,0,.12])<=1e-5,'retreat endpoint missed')
        paths=[('retreat',retreat,rt)]
        if include_home:
            home,ht=timing(CubicSpline([0.,1.],[end,HOME[:7]],axis=0),0.,1.,caps)
            paths.append(('home_chord',home,ht))
        checked={}
        for name,trajectory,duration in paths:
            dest=out/name;dest.mkdir();(dest/'scene-1.cdr').write_bytes(serialize_message(scene))
            raw=serialize_message(trajectory);(dest/'checked.cdr').write_bytes(raw)
            rows={};schedule=[]
            for i,m in enumerate(object_models(pose).values()):
                current=world_request(req,deepcopy(state),hand,m);arm(current,trajectory.points[0].positions)
                js=current.start_state.joint_state
                for n in JOINTS:js.position[js.name.index(n)]=OPEN
                save_request(dest,str(i),current);(dest/f'{i}-spline.cdr').write_bytes(raw)
                rows[str(i)]=dict(submitted_points=len(trajectory.points));schedule.append(f'{i} 1')
            text=checker(binary,cfg,dest,schedule,'--release-spline','strict')
            parse(text,rows);checked[name]=dict(duration_s=duration,command_sha256=digest(dest/'checked.cdr'),cases=rows,
                passed=all(row['passed'] and row['sampled_clearance_m']>=.005 for row in rows.values()))
        report['timings']=checked
    report.update(elapsed_s=time.monotonic()-began,rate_coordinate=rate)
    atomic(out/'result.json',report);return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','checker','output'):p.add_argument(k,type=Path)
    p.add_argument('--rate-coordinate',action='store_true')
    a=p.parse_args();run(a.source.resolve(),a.checker.resolve(),a.output.resolve(),a.rate_coordinate)
