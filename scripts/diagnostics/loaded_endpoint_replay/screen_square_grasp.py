"""Compare square-box grasp faces without changing the final object orientation or dispatching motion."""
from copy import deepcopy
from pathlib import Path
import argparse
import shutil
import subprocess
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message,serialize_message
from rosidl_runtime_py.set_message import set_message_fields
from ament_index_python.packages import get_package_prefix
from panda_manipulation_cpp.endpoint_fk import propose_hand_branches
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.shared_payload_contact import phase_acm,phase_errors
from panda_manipulation.resumable_experiment import atomic
from audit_closure_sweep import grade
from check_standoff import read,digest
from replay_certified_carry_pair import require,ROOT,scene_snapshot
from replay_midpoint_motion import inspect
from run import serialize


def closure(task,params,folder,binary,face,*,pitched=False):
    a=task['start_scene_admission'];lim=source_position_domains(params['robot_description'])
    limits=[lim[k] for k in ('lower_bounds','upper_bounds')]
    original=np.array(next(r['hand'] for r in task['native_outside_branches'] if not r['release']))
    point=task['controlled_target_snapshot']['body']['selected_pose']['position']
    center=np.array([point[k] for k in 'xyz'])
    yaw=Rotation.from_euler('z',face,degrees=True)
    rot=yaw*Rotation.from_quat(original[3:])
    hand=np.r_[center+yaw.apply(original[:3]-center),rot.as_quat()]
    direction=yaw.apply([np.sin(np.pi/8),0,np.cos(np.pi/8)])
    if pitched:
        from panda_manipulation.outside_pitch import tilted_hand
        hand=tilted_hand(hand,center);rot=Rotation.from_quat(hand[3:])
        direction=np.array([0.,0.,1.])-rot.apply([0.,0.,1.]);direction/=np.linalg.norm(direction)
    pre=hand.copy();pre[:3]+=.08*direction
    prekeys={(r.wrist_index,r.branch) for r in propose_hand_branches(pre,*limits)}
    raw,_=serialize(PlanningScene,yaml.safe_load(a['raw_scene_yaml']))
    scene=deserialize_message((folder/'scene-0.cdr').read_bytes(),PlanningScene)
    obj=deepcopy(next(o for o in scene.world.collision_objects if o.id=='target_cube'))
    obj.header.frame_id='world';obj.pose.position.x,obj.pose.position.y,obj.pose.position.z=a['expected_geometry']['base_translation_world']
    obj.primitive_poses[0].position.x,obj.primitive_poses[0].position.y,obj.primitive_poses[0].position.z=center.tolist()
    raw.world.collision_objects=[o for o in raw.world.collision_objects if o.id!=obj.id]+[obj]
    set_message_fields(raw.allowed_collision_matrix,phase_acm(scene_snapshot(raw)['allowed_collision_matrix'],'READY_WORLD'))
    require(not phase_errors(scene_snapshot(raw),'READY_WORLD'),'pick replay scene differs')
    (folder/'scene-1.cdr').write_bytes(serialize_message(raw))
    req=Query.Request();req.mode=req.IK;req.header.frame_id='panda_link0';req.phase='ATTACHED_DESCENT';req.source_phase='READY_WORLD'
    req.start_state.is_diff=True;req.start_state.joint_state.name=[f'panda_joint{j}' for j in range(1,8)]+['panda_finger_joint1','panda_finger_joint2']
    req.payload=deepcopy(obj);req.payload.header.frame_id='panda_hand';req.payload.pose=Pose();req.payload.pose.orientation.w=1.
    pp=req.payload.primitive_poses[0];inv=rot.inv()
    pp.position.x,pp.position.y,pp.position.z=inv.apply(center-hand[:3]).tolist()
    pp.orientation.x,pp.orientation.y,pp.orientation.z,pp.orientation.w=inv.as_quat().tolist()
    h=Pose();h.position.x,h.position.y,h.position.z=hand[:3].tolist()
    h.orientation.x,h.orientation.y,h.orientation.z,h.orientation.w=hand[3:].tolist();req.waypoints=[h]
    keys={}
    for b in propose_hand_branches(hand,*limits):
        if (b.wrist_index,b.branch) not in prekeys:continue
        key=f'3-{b.wrist_index}-{b.branch}';keys[key]=None
        req.start_state.joint_state.position=list(b.joints)+[.024,.024]
        (folder/f'{key}.cdr').write_bytes(serialize_message(req))
    if keys:
        schedule=folder/'fingers.txt';schedule.write_text(''.join(f'{k} 1\n' for k in keys))
        log=folder/'fingers.log'
        with log.open('x') as f:subprocess.run([str(binary),str(folder),str(schedule),'--closure-sweep','--ros-args','--params-file',
            str(folder/'model.yaml')],stdout=f,stderr=subprocess.STDOUT,timeout=60,check=True)
        lines=log.read_text().splitlines()
        for key in keys:
            evidence=grade('\n'.join(s for s in lines if s.startswith('GRASP '+key+' ')),expected_key=key)
            keys[key]={k:v for k,v in evidence.items() if k!='samples'}
    return keys


def screen(runs,grids,out,*,pitched=False):
    require(out.is_relative_to(ROOT/'artifacts/runs') and not out.exists(),'new local output required')
    out.mkdir();outcome={}
    checker=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
    for label,source in [('A','negative_native_loaded_floor_2a293abd'),('B','negative_python_seeds_04198292')]:
        src=runs/source/'native';task=read(src/'result.json')['native_result']
        reports=outcome[label]={}
        for face in ((0,) if pitched else (0,90,180,270)):
            old=grids/f'{label}_{face}';record=read(old/'result.json')
            require(record['face_yaw_deg']==face and record['raw_sha256']==digest(src/'result.json') and
                    record['wrist_samples']==17 and record['checker_sha256']==digest(checker) and
                    record.get('pitch_compensation_deg',0)==(-5 if pitched else 0),'endpoint grid identity differs')
            case=reports[str(face)]=dict(endpoints=record['admitted'],best=record['best'],source_sha256=record['raw_sha256'],
                                         grid_sha256=digest(old/'result.json'),motions={})
            if not pitched and face!=270:continue
            folder=out/f'{label}-{face}';folder.mkdir()
            for name in ('scene-0.cdr','model.yaml'):shutil.copyfile(old/name,folder/name)
            params=yaml.safe_load((folder/'model.yaml').read_text())['payload_prediction_server']['ros__parameters']
            world=deserialize_message((folder/'scene-0.cdr').read_bytes(),PlanningScene)
            target,=[o for o in world.world.collision_objects if o.id=='target_cube']
            case['closure']=closure(task,params,folder,checker,face,pitched=pitched)
            for i,r in enumerate(record['rows']):
                if (r['gap_m'] or 0)<.005:continue
                key=f"{r['grid_index']}-{r['branch']}";slot=folder/key;slot.mkdir()
                for name in ('scene-0.cdr','model.yaml',f'{i}.cdr'):shutil.copyfile(old/name,slot/name)
                msg=deserialize_message((slot/f'{i}.cdr').read_bytes(),Query.Request)
                h=msg.waypoints[0];row=dict(joints=list(msg.start_state.joint_state.position[:7]),
                    hand=[getattr(h.position,k) for k in 'xyz']+[getattr(h.orientation,k) for k in 'xyzw'],
                    branch=r['branch'],wrist=r['grid_index']/16)
                try:case['motions'][key]=inspect(slot,i,row,params,target,checker)
                except (ValueError,np.linalg.LinAlgError) as exc:
                    if str(exc) not in ('rank loss in measured descent','descent correction outside joint constraints',
                                        'local descent projection did not converge','Singular matrix'):raise
                    case['motions'][key]=dict(kinematic_refusal=str(exc))
    def passing(rows):
        return {k for k,v in rows.items() if v.get('loaded_descent',{}).get('passed') and v['open_retreat']['passed']}
    selected='0' if pitched else '270'
    shared=sorted(set.intersection(*(passing(v[selected]['motions']) for v in outcome.values())))
    data=dict(cases=outcome,shared_release_routes=shared,pitch_compensation_deg=-5 if pitched else 0,qualification=False,commands=0,
              scope='counterfactual square faces; measured slip transported in hand coordinates; sampled untimed geometry only')
    atomic(out/'result.json',data)
    print('shared release routes:',shared,'closure passes:',{k:sum(v['passed'] for v in r[selected]['closure'].values()) for k,r in outcome.items()})


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('grids',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--pitched',action='store_true')
    a=p.parse_args();screen(ROOT/'artifacts/runs',a.grids.resolve(),a.out.resolve(),pitched=a.pitched)
