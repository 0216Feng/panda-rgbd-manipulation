"""Map fixed-goal loaded clearance versus release wrist for a recorded calibration, without motion."""
import argparse
from copy import deepcopy
from math import isfinite
from pathlib import Path
import subprocess
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_prefix
from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation_cpp.endpoint_fk import EndpointFk,hand_solutions
from geometry_msgs.msg import Pose
from rclpy.serialization import serialize_message
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.shared_payload_contact import phase_acm,phase_errors
from panda_manipulation.resumable_experiment import atomic
from replay_certified_carry_pair import ROOT,require,model_parameters,scene_snapshot
from run import serialize
from check_standoff import digest,read


def replay(folder,out,orientation_from=None,*,face_yaw=None,pitched=False):
    require(not out.exists() and out.is_relative_to(ROOT/'artifacts/runs'),'fresh local output required')
    r=read(folder/'result.json');t=r['native_result'];cfg=read(folder/'experiment_config.json')
    a=t['start_scene_admission'];cal=t['native_payload_calibration'];p=model_parameters(a,dict(finger_contact_profile='stock'))
    require(t['native_calibrated_floor_screen'] and cfg['world_sha256']==a['world_sha256']==digest(folder/'world.sdf')
            and cal['policy']=='native_measured_attachment_pose_suffix_v2','unexpected workcell or calibration')
    ref=[b for b in t['native_outside_branches'] if b['calibrated_loaded_check']]
    hand=ref[0]['hand'];require(all(np.allclose(b['hand'],hand,rtol=0,atol=1e-8) for b in ref),'mixed release targets')
    raw,_=serialize(PlanningScene,yaml.safe_load(cal['calibrated_yaml']))
    held,=raw.robot_state.attached_collision_objects
    require(not phase_errors(scene_snapshot(raw),'ATTACHED_LIFT') and held.link_name=='panda_hand','wrong calibrated owner')
    raw.robot_state.attached_collision_objects=[]
    target=deepcopy(held.object);target.header.frame_id='panda_link0'
    target.pose=Pose();target.pose.orientation.w=1.;target.primitive_poses=[Pose()]
    goal=target.primitive_poses[0];goal.orientation.w=1.;goal.position.x,goal.position.y,goal.position.z=cfg['place_position']
    donor_id=None
    if orientation_from and face_yaw is not None:raise ValueError('one intervention at a time')
    if pitched and face_yaw!=0:raise ValueError('pitch intervention requires original face and registered wrist grid')
    if orientation_from:
        donor=read(orientation_from/'result.json')['native_result']
        dc=read(orientation_from/'experiment_config.json')
        require(orientation_from!=folder and cfg['place_position']==dc['place_position'] and
                a['world_sha256']==digest(orientation_from/'world.sdf') and
                a['robot_description_sha256']==donor['start_scene_admission']['robot_description_sha256'],
                'rotation donor differs in world, model or goal')
        measured=cal['measured_object_in_hand'];other=donor['native_payload_calibration']['measured_object_in_hand']
        require(measured['frame_id']==other['frame_id']=='panda_hand','wrong measurement frame')
        pos=[measured['position'][k] for k in 'xyz']
        def palm_for(pose):
            rotation=Rotation.from_quat([pose['orientation'][k] for k in 'xyzw']).inv()
            return np.r_[np.array(cfg['place_position'])-rotation.apply(pos),rotation.as_quat()]
        original=palm_for(measured)
        require(np.linalg.norm(original[:3]-hand[:3])<1e-6 and
                min(np.linalg.norm(original[3:]-hand[3:]),np.linalg.norm(original[3:]+hand[3:]))<1e-6,
                'original wrist target cannot be derived from the recorded measurement')
        hand=palm_for(other);held.object.pose=Pose();held.object.pose.orientation.w=1.
        canonical=Pose();set_message_fields(canonical,dict(position=measured['position'],orientation=other['orientation']))
        held.object.primitive_poses=[canonical];donor_id=digest(orientation_from/'result.json')
    if face_yaw is not None:
        require(face_yaw in (0,90,180,270) and len(held.object.primitives)==1 and
                list(held.object.primitives[0].dimensions)==[.05,.05,.08],'face rotation requires the registered square box')
        measured=cal['measured_object_in_hand']
        pos=np.array([measured['position'][k] for k in 'xyz'])
        before=Rotation.from_quat([measured['orientation'][k] for k in 'xyzw'])
        goal_xyz=np.array(cfg['place_position'])
        require(np.linalg.norm(goal_xyz-before.inv().apply(pos)-hand[:3])<1e-6 and
                (before*Rotation.from_quat(hand[3:])).magnitude()<1e-6,'loaded face does not reproduce recorded goal')
        after=before*Rotation.from_euler('z',-face_yaw,degrees=True)
        if pitched:
            from panda_manipulation.outside_pitch import tilted_hand
            n=cal['nominal_object_in_hand']
            rn=Rotation.from_quat([n['orientation'][k] for k in 'xyzw'])
            pn=np.array([n['position'][k] for k in 'xyz'])
            nominal=np.r_[goal_xyz-rn.inv().apply(pn),rn.inv().as_quat()]
            changed=tilted_hand(nominal,goal_xyz);new=Rotation.from_quat(changed[3:]).inv()
            pos=new.apply(goal_xyz-changed[:3])+(pos-pn)
            after=before*rn.inv()*new
        hand=np.r_[goal_xyz-after.inv().apply(pos),after.inv().as_quat()]
        held.object.pose=Pose();held.object.pose.orientation.w=1.
        canonical=Pose();canonical.position.x,canonical.position.y,canonical.position.z=pos.tolist()
        canonical.orientation.x,canonical.orientation.y,canonical.orientation.z,canonical.orientation.w=after.as_quat().tolist()
        held.object.primitive_poses=[canonical]
    raw.world.collision_objects.append(target)
    set_message_fields(raw.allowed_collision_matrix,phase_acm(scene_snapshot(raw)['allowed_collision_matrix'],'READY_WORLD'))
    require(not phase_errors(scene_snapshot(raw),'READY_WORLD'),'cannot bind reconstruction')
    out.mkdir();(out/'scene-0.cdr').write_bytes(serialize_message(raw))
    settings=out/'model.yaml';settings.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':p}}))
    req=Query.Request();req.mode=req.IK;req.phase='ATTACHED_DESCENT';req.source_phase='READY_WORLD';req.header.frame_id='panda_link0'
    req.payload=held.object;req.start_state.is_diff=True;req.waypoints=[Pose()]
    h=req.waypoints[0];h.position.x,h.position.y,h.position.z=hand[:3]
    h.orientation.x,h.orientation.y,h.orientation.z,h.orientation.w=hand[3:]
    names=[f'panda_joint{j}' for j in range(1,8)]+['panda_finger_joint1','panda_finger_joint2']
    js=raw.robot_state.joint_state;q0=dict(zip(js.name,js.position,strict=True))
    req.start_state.joint_state.name=names
    lim=source_position_domains(p['robot_description']);lo,hi=(np.array(lim[k]) for k in ('lower_bounds','upper_bounds'))
    fk=EndpointFk(p['robot_description']);rows=[]
    samples=range(129) if face_yaw is None else range(0,129,8)
    for i in samples:
        wrist=lo[6]+(.1+i*.8/128)*(hi[6]-lo[6])
        for branch,q in enumerate(hand_solutions(hand,float(wrist),[0.,-.785,0.,-2.356,0.,1.571,wrist])):
            if not np.isfinite(q).all() or not np.all(q>=lo) or not np.all(q<=hi):continue
            require(max(map(abs,fk.residual(q,hand)))<=1e-5,'FK residual exceeds registered limit')
            req.start_state.joint_state.position=list(q)+[q0[n] for n in names[-2:]]
            (out/f'{len(rows)}.cdr').write_bytes(serialize_message(req))
            rows.append(dict(grid_index=i,branch=branch,wrist_rad=wrist))
    schedule=out/'schedule.txt';schedule.write_text(''.join(f'{j} 0 {j}\n' for j in range(len(rows))))
    exe=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
    # A degenerate edge measures its fixed state; it does not certify a motion.
    log=out/'checker.log'
    with log.open('x') as f:subprocess.run([str(exe),str(out),str(schedule),'--redundant-descent-edges','--ros-args',
        '--params-file',str(settings)],stdout=f,stderr=subprocess.STDOUT,check=True,timeout=90)
    lines=[l.split() for l in log.read_text().splitlines() if l.startswith('EDGE ')]
    for j,(v,line) in enumerate(zip(rows,lines,strict=True)):
        _,idx,samples,coll,pos,rot,gap,body,obj=line
        require(int(idx)==j and max(float(pos),float(rot))<=1e-5 and int(coll) in (0,int(samples)),'endpoint evidence differs')
        v.update(gap_m=None if gap=='NA' else float(gap),body=body,obstacle=obj)
        require((v['gap_m'] is None)==(int(coll)>0) and (v['gap_m'] is None or isfinite(v['gap_m'])),'nonfinite clearance')
    reproduce=donor_id is None and not face_yaw and not pitched
    for b in (ref if reproduce else []):
        k=b['wrist'];idx=k*16 if k<9 else (k-9)*16+8
        v,=[v for v in rows if v['grid_index']==idx and v['branch']==b['branch']]
        require((v['gap_m'] is None and b['loaded_gap_m']==-1.) or
                (v['gap_m'] is not None and abs(v['gap_m']-b['loaded_gap_m'])<1e-6),'recorded loaded distance differs')
    passing=[v for v in rows if (v['gap_m'] or 0)>=.005]
    result=dict(source_commit=cfg['source_commit'],raw_sha256=digest(folder/'result.json'),
        world_sha256=a['world_sha256'],checker_sha256=digest(exe),original_state=r['final_state'],
        measured_rows_reproduced=len(ref) if reproduce else 0,orientation_donor_sha256=donor_id,
        face_yaw_deg=face_yaw,pitch_compensation_deg=-5 if pitched else 0,
        wrist_samples=129 if face_yaw is None else 17,
        bounded_ik_slots=len(rows),admitted=len(passing),calibration_shift_m=cal['translation_delta_m'],
        calibration_angle_rad=cal['orientation_delta_rad'],best=max((v for v in rows if v['gap_m'] is not None),key=lambda v:v['gap_m'],default=None),
        rows=rows,qualification=False,motion_verified=False)
    atomic(out/'result.json',result);print(result['original_state'],len(passing),result['best'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--orientation-from',type=Path)
    p.add_argument('--face-yaw',type=int,choices=(0,90,180,270))
    p.add_argument('--pitched',action='store_true')
    args=p.parse_args();replay(args.folder.resolve(),args.out.resolve(),args.orientation_from.resolve() if args.orientation_from else None,face_yaw=args.face_yaw,pitched=args.pitched)
