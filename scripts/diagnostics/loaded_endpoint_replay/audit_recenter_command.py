"""Check the captured timing-service spline and its closure endpoint across the fused XYZ box."""
import argparse
from copy import deepcopy
from itertools import product
from pathlib import Path
import sys
import numpy as np
import yaml
from moveit_msgs.msg import PlanningScene,RobotTrajectory
from trajectory_msgs.msg import JointTrajectory
from rclpy.serialization import serialize_message
from audit_closure_sweep import grade
from audit_fresh_outside_chain import load_cdr
from check_corrected_contact import checker
from check_grasp_pitch import assign_pose,set_hand_preserving_box
from check_standoff import arm,save_request
from inspect_endpoint_sensors import ROOT,read,digest,require,atomic
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion
from panda_manipulation.shared_arm_timing import trajectory_digest
from preview_fused_recenter import estimate


def run(root,binary,out,stopped=False,*,before_send=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh local replay only')
    rec=read(root/'recenter_preview.json');gen=read(root/'generated/result.json')
    require(not rec['command_sent'],'unexpected preview')
    if before_send:
        require(stopped and not (root/'result.json').exists() and read(root/'plan.json')['execute_recenter'],'unexpected live audit')
    else:
        report=read(root/'result.json')
        require(report['controller_goals'] in (2,3) and report['open_execution']['reached'],'unexpected execution')
    derived=estimate(root)
    require(all(rec[k]==v for k,v in derived.items()),'raw measurements did not reproduce')
    spline=root/('recenter_stopped.cdr' if stopped else 'recenter_timed.cdr');path=load_cdr(spline,JointTrajectory)
    identity=read(root/'recenter_stopped.json') if stopped else rec
    require(not stopped or identity['source_geometry_sha256']==rec['geometry_sha256'],'unrelated stopped proposal')
    require(digest(spline)==identity['spline_cdr_sha256'] and trajectory_digest(RobotTrajectory(joint_trajectory=path))==identity['timed_sha256']
            and np.allclose(path.points[0].positions,rec['start'],rtol=0,atol=1e-9)
            and np.allclose(path.points[-1].positions,rec['goal'],rtol=0,atol=1e-6),'spline identity differs')
    from workcell_fk import module_for
    endpoint_fk=module_for(gen)
    config=root/'generated/matched_params.yaml';fk=endpoint_fk.EndpointFk(yaml.safe_load(config.read_text())['payload_prediction_server']['ros__parameters']['robot_description'])
    key=gen['cases']['45']['local_pair'][0];case=root/'generated/outside_45'
    scene=load_cdr(case/'scene-1.cdr',PlanningScene);base=load_cdr(case/(key+'.cdr'))
    obj,=[o for o in scene.world.collision_objects if o.id=='target_cube']
    require(list(obj.primitives[0].dimensions)==[.05,.05,.08] and obj.pose.orientation.w==1. and
            [getattr(obj.pose.position,k) for k in 'xyz']==read(root/'initial.json')['expected_geometry']['base_translation_world'],'scene differs')
    lo=np.array(rec['lower_m']);hi=np.array(rec['upper_m']);out.mkdir();schedule=[];q=path.points[-1].positions
    pose=fk.pose(list(q));hand=PoseSpec('panda_link0',Vector3(*pose[:3]),Quaternion(*pose[3:]))
    joint=read(root/'open_sensor_view.json')['samples'][-1]['joint'];measured=dict(zip(joint['names'],joint['positions'],strict=True))
    for i,p in enumerate(product(*zip(lo,(lo+hi)/2,hi))):
        box=PoseSpec('panda_link0',Vector3(*map(float,p)),Quaternion(0.,0.,0.,1.))
        assign_pose(obj.primitive_poses[0],box);(out/f'scene-{i}.cdr').write_bytes(serialize_message(scene))
        close=deepcopy(base);arm(close,q);set_hand_preserving_box(close,hand,box);save_request(out,str(i+27),close)
        req=deepcopy(close);arm(req,path.points[0].positions);req.phase='READY_WORLD';req.payload=deepcopy(obj)
        req.start_state.attached_collision_objects=[];js=req.start_state.joint_state
        for n in ('panda_finger_joint1','panda_finger_joint2'):js.position[js.name.index(n)]=measured[n]
        save_request(out,str(i),req);(out/f'{i}-spline.cdr').write_bytes(spline.read_bytes());schedule.append(f'{i} {i}')
    text=checker(binary,config,out,schedule,'--open-recenter-spline','spline')
    closure=checker(binary,config,out,[f'{i+27} {i}' for i in range(27)],'--closure-sweep','closure')
    cases=[]
    for i in range(27):
        line,=[line for line in text.splitlines() if line.startswith(f'SPLINE {i} ')]
        parts=line.split();checked=parts[2]=='SAMPLED'
        require(checked or parts[2]=='REFUSED','missing spline verdict')
        gap=float(parts[5]) if checked and parts[5]!='NA' else None
        passed=checked and int(parts[3])==2*len(path.points)-1 and int(parts[4])==0 and gap is not None and gap>=.005
        g=grade('\n'.join(s for s in closure.splitlines() if s.startswith(f'GRASP {i+27} ')),str(i+27))
        cases.append(dict(spline_pass=passed,clearance_m=gap,spline_record=line,closure_pass=g['passed'],closure_samples=len(g['samples'])))
    data=dict(cases=cases,checker_sha256=digest(binary),source_file='recenter_preview.json' if before_send else 'result.json',
              capture_sha256=digest(root/('recenter_preview.json' if before_send else 'result.json')),spline_sha256=digest(spline),
              spline_passes=sum(c['spline_pass'] for c in cases),closure_passes=sum(c['closure_pass'] for c in cases),
              knots=len(path.points),qualification=False,command_sent=False)
    atomic(out/'result.json',data);print(data['spline_passes'],data['closure_passes'],cases[0],flush=True)
    return data


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('run','binary','out'):p.add_argument(k,type=Path)
    p.add_argument('--stopped',action='store_true')
    a=p.parse_args();run(a.run.resolve(),a.binary.resolve(),a.out.resolve(),a.stopped)
