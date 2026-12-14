"""Regrade physical carry; test placement descent from its measured joint endpoint, no actions."""
import argparse
from math import degrees,dist
import os
from pathlib import Path
import sys
import yaml
from moveit_msgs.msg import PlanningScene,RobotTrajectory
from trajectory_msgs.msg import JointTrajectory
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from audit_nominal_clearance_deadline import replay
from audit_fresh_outside_chain import load_cdr
from check_grasp_pitch import assign_pose
from check_standoff import object_pose
from fused_lift_trial import xyz
from gazebo_loaded_transfer import transfer_matches,transfer_duration
from inspect_endpoint_sensors import ROOT,read,digest,atomic,require
from lift_motion_trace import MAX_ATTITUDE_RAD,MAX_OBSERVATION_GAP_NS
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.shared_payload_contact import phase_errors


def run(root,out):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,out)) and not out.exists(),'fresh local replay only')
    plan=read(root/'plan.json');r=read(root/'result.json');op=read(root/'physical_transfer.json');lift=read(root/'physical_lift.json')
    checked=read(root/'before_transfer_sweep/result.json');archive=root/'before_transfer_sweep/command.cdr'
    path=load_cdr(archive,JointTrajectory);logs=(root/'launch.log').read_text()
    require(r['passed'] and not r['errors'] and op==r['physical_transfer'] and op['reached'] and lift['reached'] and
            (op['terminal_status'],op['moveit_code'])==(4,1) and op['compute_s']<40 and not r['qualification'] and
            logs.count('[panda_arm_controller]: Received new action goal')==5 and
            logs.count('[panda_hand_controller]: Received new action goal')==1 and checked['passes']==len(checked['cases'])==27 and
            plan['carry_checker_sha256']==checked['checker_sha256'] and digest(archive)==checked['command_sha256']==op['spline_sha256'] and
            trajectory_digest(RobotTrajectory(joint_trajectory=path))==op['command_sha256']==checked['command_fields'],'unverified carry execution')
    trace=read(root/'object_observer.json');contact=read(root/'transfer_contact_stamps.json')
    rows=[x for x in trace['rows'] if op['reference_sequence']<=x['sequence']<=op['endpoint_sequence']]
    stamps=contact['bilateral_ns']
    require(trace['transport']['permanent_fault'] is None and contact['command_sha256']==op['command_sha256'] and len(rows)>1 and
            rows[0]['sequence']==op['reference_sequence'] and rows[-1]['sequence']==op['endpoint_sequence'] and stamps==sorted(set(stamps)) and
            stamps[0]<=op['start_ros_ns']<=stamps[-1]<=rows[-1]['ros_ns'],'missing time coverage')
    gap=max(b['ros_ns']-a['ros_ns'] for a,b in zip(rows,rows[1:]))
    contact_gap=max(rows[-1]['ros_ns']-stamps[-1],max(b-a for a,b in zip(stamps,stamps[1:])))
    peak=max(rotation_distance(row['pose'],rows[0]['pose']) for row in rows)
    obj=[b-a for a,b in zip(xyz(rows[0]),xyz(rows[-1]))]
    gen=root/'generated';cfg=gen/'matched_params.yaml';g=read(gen/'result.json')
    sys.path.insert(0,str(ROOT/'artifacts/runs/coupled_clearance_fk_20261118'));import endpoint_fk
    require(digest(Path(endpoint_fk.__file__))==g['fk_sha256'],'FK differs')
    fk=endpoint_fk.EndpointFk(yaml.safe_load(cfg.read_text())['payload_prediction_server']['ros__parameters']['robot_description'])
    start=fk.pose([op['start_joints'][n] for n in ARM]);end=fk.pose([op['final_joints'][n] for n in ARM])
    hand=[b-a for a,b in zip(start[:3],end[:3])]
    req=load_cdr(root/'transfer_prediction/route_0_request.cdr');target=req.waypoints[-1].position
    p=g['place']['position'];xy_error=dist(xyz(rows[-1])[:2],[p['x'],p['y']])
    require(transfer_matches(hand,obj,dist(end[:3],[target.x,target.y,target.z]),peak,op['final_bilateral_stamps'])
            and xy_error<=.002 and max(gap,contact_gap)<=MAX_OBSERVATION_GAP_NS and peak<=MAX_ATTITUDE_RAD and
            dist(obj,op['object_delta_m'])<1e-9 and dist(hand,op['hand_delta_m'])<1e-9 and abs(xy_error-op['object_xy_error_m'])<1e-9,
            'physical endpoint or continuous observations differ')
    out.mkdir();report=dict(capture_sha256=digest(root/'result.json'),command_sha256=digest(archive),hand_delta_m=hand,object_delta_m=obj,
        object_xy_error_m=xy_error,peak_deg=degrees(peak),object_samples=len(rows),object_gap_ns=gap,bilateral_gap_ns=contact_gap,
        bilateral_stamps=len(stamps),final_bilateral_stamps=op['final_bilateral_stamps'],compute_s=op['compute_s'],
        physical_transfer_verified=True,descent_executed=False,release_executed=False,qualification=False)
    atomic(out/'transfer_audit.json',report)
    scene=load_cdr(gen/'outside_45/scene-1.cdr',PlanningScene)
    for state in (req.start_state,scene.robot_state):
        js=state.joint_state
        require(set(js.name)==set(op['final_joints']) and not state.attached_collision_objects,'unexpected replay state')
        js.position=[op['final_joints'][n] for n in js.name];js.velocity=[];js.effort=[]
    at=PoseSpec('panda_link0',Vector3(*end[:3]),Quaternion(*end[3:]));req.waypoints=req.waypoints[-1:]
    assign_pose(req.waypoints[0],at);estimated=object_pose(req).position.as_dict()
    goal=req.waypoints[0].position
    for axis in 'xyz':setattr(goal,axis,getattr(goal,axis)+p[axis]-estimated[axis])
    req.phase='ATTACHED_DESCENT';req.velocity_scaling=req.acceleration_scaling=.01;req.measure_palm_goal_clearance=True
    scope=scene_snapshot(scene)
    def probe(call):
        ans=call(req,'descent',prediction='ik')
        require(scene_snapshot(ans.source_scope)==scope,'replay source ownership changed')
        jt=ans.trajectory.joint_trajectory
        if ans.valid:
            require(ans.fraction==1 and ans.error_code.val==1 and not phase_errors(scene_snapshot(ans.predicted_scope),'ATTACHED_DESCENT')
                    and list(jt.joint_names)==list(ARM) and max(abs(v-op['final_joints'][n]) for n,v in zip(ARM,jt.points[0].positions,strict=True))<1e-6,
                    'descent prediction not bound to measured start')
        return dict(valid=ans.valid,fraction=ans.fraction,code=ans.error_code.val,reason=ans.reason,
                    palm_clearance_m=ans.palm_goal_clearance_m if ans.palm_goal_clearance_available else None,
                    first_collision=[ans.first_collision_body_a,ans.first_collision_body_b],duration_ns=transfer_duration(jt) if ans.valid else None)
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for key in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(key,None)
    report['descent']=replay(out,ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server',
                              cfg,scene,None,None,projection_probe=probe)
    atomic(out/'result.json',report);print(report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();run(a.source.resolve(),a.output.resolve())
