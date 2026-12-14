"""Audit a measured Gazebo lift, then query transfer geometry in an isolated action-free replay."""
import argparse
from math import dist,degrees
import os
from pathlib import Path
import sys
import yaml
from moveit_msgs.msg import PlanningScene,RobotTrajectory
from trajectory_msgs.msg import JointTrajectory
from audit_fresh_outside_chain import load_cdr
from audit_nominal_clearance_deadline import replay
from check_grasp_pitch import assign_pose
from check_standoff import object_pose
from fused_lift_trial import xyz
from gazebo_loaded_transfer import route_options,transfer_duration,TRANSFER_MAX_DURATION_NS
from gazebo_probe_lift import measure_lift
from inspect_endpoint_sensors import ROOT,read,digest,require,atomic
from lift_motion_trace import MAX_ATTITUDE_RAD,MAX_OBSERVATION_GAP_NS
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.geometry import PoseSpec,Quaternion,Vector3
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.shared_payload_contact import phase_errors


def run(root,out,direct=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,out)) and not out.exists(),'fresh local replay only')
    r=read(root/'result.json');op=read(root/'physical_lift.json');gen=read(root/'generated/result.json')
    plan=read(root/'plan.json');geom=read(root/'before_lift_sweep/result.json');p=root/'before_lift_sweep/checked_trajectory.cdr'
    command=RobotTrajectory(joint_trajectory=load_cdr(p,JointTrajectory))
    require(op==r['physical_lift'] and r['passed'] and not r['errors'] and not r['qualification'] and op['reached']
            and op['terminal_status']==4 and op['moveit_code']==1 and op['compute_s']<40 and
            digest(p)==op['spline_sha256']==geom['spline_sha256'] and op['command_sha256']==trajectory_digest(command)
            and plan['lift_checker_sha256']==geom['checker_sha256'] and geom['passes']==len(geom['cases'])==27,'command not verified')
    log=(root/'launch.log').read_text()
    require(log.count('[panda_arm_controller]: Received new action goal')==4 and
            log.count('[panda_hand_controller]: Received new action goal')==1,'wrong physical inventory')
    trace=read(root/'object_observer.json');stamps=read(root/'lift_contact_stamps.json')
    require(trace['transport']['permanent_fault'] is None and stamps['command_sha256']==op['command_sha256'],'unbound observations')
    rows=[v for v in trace['rows'] if op['reference_sequence']<=v['sequence']<=op['endpoint_sequence']]
    require(len(rows)>1 and rows[0]['sequence']==op['reference_sequence'] and rows[-1]['sequence']==op['endpoint_sequence'],'missing endpoint')
    peak=max(rotation_distance(x['pose'],rows[0]['pose']) for x in rows)
    obj=[b-a for a,b in zip(xyz(rows[0]),xyz(rows[-1]))]
    gap=max(b['ros_ns']-a['ros_ns'] for a,b in zip(rows,rows[1:]))
    times=stamps['bilateral_ns'];stop=rows[-1]['ros_ns']
    require(times==sorted(set(times)) and times[0]<=op['start_ros_ns']<=times[-1]<=stop,'invalid bilateral timeline')
    contact_gap=max(stop-times[-1],max(b-a for a,b in zip(times,times[1:])))
    cfg=root/'generated/matched_params.yaml';params=yaml.safe_load(cfg.read_text())
    sys.path.insert(0,str(ROOT/'artifacts/runs/coupled_clearance_fk_20261118'));import endpoint_fk
    require(digest(Path(endpoint_fk.__file__))==gen['fk_sha256'],'FK differs')
    fk=endpoint_fk.EndpointFk(params['payload_prediction_server']['ros__parameters']['robot_description'])
    start=fk.pose([op['start_joints'][k] for k in ARM]);end=fk.pose([op['final_joints'][k] for k in ARM])
    travel=[b-a for a,b in zip(start[:3],end[:3])]
    require(peak==op['peak_tilt_rad'] and peak<=MAX_ATTITUDE_RAD and gap==op['object_gap_ns'] and
            max(gap,contact_gap)<=MAX_OBSERVATION_GAP_NS and measure_lift(travel,obj,op['final_bilateral_stamps'])
            and dist(obj,op['object_delta_m'])<1e-9 and dist(travel,op['hand_delta_m'])<1e-9,'load score differs')
    out.mkdir();report=dict(capture_sha256=digest(root/'result.json'),physical_lift_verified=True,hand_delta_m=travel,
        object_delta_m=obj,peak_deg=degrees(peak),object_samples=len(rows),object_gap_ns=gap,bilateral_stamps=len(times),
        bilateral_gap_ns=contact_gap,transfer_sent=False,qualification=False)
    atomic(out/'lift_audit.json',report)
    scene=load_cdr(root/'generated/outside_45/scene-1.cdr',PlanningScene);req=load_cdr(root/'contact_lift_request.cdr')
    for state in (scene.robot_state,req.start_state):
        js=state.joint_state
        require(set(js.name)==set(op['final_joints']) and not state.attached_collision_objects,'unexpected source state')
        js.position=[op['final_joints'][n] for n in js.name];js.velocity=[];js.effort=[]
    hand=PoseSpec('panda_link0',Vector3(*end[:3]),Quaternion(*end[3:]));assign_pose(req.waypoints[0],hand)
    physical=object_pose(req).as_dict();place=[gen['place']['position'][k] for k in 'xyz']
    req.phase='ATTACHED_TRANSFER';req.acceleration_scaling=.02
    origin=req.waypoints[0];scope=scene_snapshot(scene)
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for k in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(k,None)
    binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
    def probe(call):
        attempts=[]
        for i,(name,waypoints) in enumerate(route_options(origin,physical,place)):
            if direct:
                if i:break
                name='direct_to_same_high_pre_place';waypoints=waypoints[-1:]
            req.waypoints=waypoints
            response=call(req,'route_'+str(i),prediction='ik')
            require(scene_snapshot(response.source_scope)==scope,'source scope differs')
            passing=response.valid and response.fraction==1 and response.error_code.val==1
            jt=response.trajectory.joint_trajectory
            duration=transfer_duration(jt) if passing else None
            if passing:
                require(not phase_errors(scene_snapshot(response.predicted_scope),'ATTACHED_TRANSFER') and list(jt.joint_names)==list(ARM)
                        and max(abs(v-op['final_joints'][n]) for n,v in zip(ARM,jt.points[0].positions,strict=True))<1e-6,
                        'transfer did not start from measured lift')
            attempts.append(dict(route=name,fraction=response.fraction,reason=response.reason,duration_ns=duration,
                            collisions=[response.first_collision_body_a,response.first_collision_body_b],wall_s=response.wall_time_s))
            if duration is not None and duration<=TRANSFER_MAX_DURATION_NS:break
        return attempts
    attempts=replay(out,binary,cfg,scene,None,None,projection_probe=probe)
    report.update(routes=attempts,source_state='measured lift joints; visual hand-to-box transform',server_sha256=digest(binary))
    atomic(out/'result.json',report);print(report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--direct',action='store_true',help='compare one diagonal to the identical high pre-place endpoint')
    a=p.parse_args();run(a.source.resolve(),a.out.resolve(),a.direct)
