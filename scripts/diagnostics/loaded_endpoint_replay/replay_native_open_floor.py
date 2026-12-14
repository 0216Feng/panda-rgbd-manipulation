"""Reconstruct recorded native nominal open endpoints; no ROS actions or new task verdicts."""
import argparse
from copy import deepcopy
from math import dist,isfinite
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject,PlanningScene
from rclpy.serialization import serialize_message
from rosidl_runtime_py.set_message import set_message_fields
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
import numpy as np
import yaml

from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_payload_contact import phase_acm,phase_errors
from panda_manipulation.start_scene_admission import replay_readback
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation_cpp.endpoint_fk import EndpointFk,hand_solutions
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from replay_certified_carry_pair import ROOT,require,model_parameters,scene_snapshot
from run import serialize
from check_standoff import digest,read


def run(batch,out,*,check_motion=False):
    require(not out.exists() and out.is_relative_to(ROOT/'artifacts/runs'),'new local output required')
    audit=read(batch/'independent_replay.json')
    binary=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
    result=dict(checker_sha256=digest(binary),source_commit=audit['source_commit'],
                qualified=False,physical_trials_added=0,layouts={})
    out.mkdir()
    for slot in audit['tasks']:
        if slot['status']!='RECORDED' or not slot['slot'].endswith('.native'):continue
        src=batch/'tasks'/slot['slot']/'attempt_001'
        require(digest(src/'result.json')==slot['result_sha256'],'task digest differs')
        cfg=read(src/'experiment_config.json');t=read(src/'result.json')['native_result']
        a=replay_readback(t['start_scene_admission'])
        params=model_parameters(a,dict(finger_contact_profile=cfg.get('finger_contact_profile','stock')))
        require(cfg['native_model_palm_clearance'] and digest(src/'world.sdf')==a['world_sha256'],'model or world differs')
        raw,_=serialize(PlanningScene,yaml.safe_load(a['raw_scene_yaml']))
        goal=np.asarray(cfg['place_position']);obj=CollisionObject(id='target_cube')
        obj.header.frame_id='panda_link0';obj.pose.orientation.w=1.
        box=next(v for v in a['expected_geometry']['boxes'] if v['id']==obj.id)
        obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=box['size'])]
        p=Pose();p.orientation.w=1.;p.position.x,p.position.y,p.position.z=goal.tolist()
        obj.primitive_poses=[p]
        # The checker replaces this world target with the held box and reopens at FK.
        raw.world.collision_objects=[v for v in raw.world.collision_objects if v.id!=obj.id]+[obj]
        scope=scene_snapshot(raw)
        set_message_fields(raw.allowed_collision_matrix,phase_acm(scope['allowed_collision_matrix'],'READY_WORLD'))
        require(not phase_errors(scene_snapshot(raw),'READY_WORLD'),'world ownership differs')
        folder=out/slot['slot'];folder.mkdir()
        (folder/'scene-0.cdr').write_bytes(serialize_message(raw))
        config=folder/'model.yaml';config.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
        rows=[r for r in t['native_outside_branches'] if r['nominal_open_check'] and r['open_gap_m']>=0.]
        require(rows,'no measured nominal endpoint')
        original_count=len(rows)
        if slot['slot']=='obstacle.negative_y_barrier.01.native':
            # One registered midpoint pass, not a search until a desired result appears.
            hand=rows[0]['hand'];xml=params['robot_description'];fk=EndpointFk(xml)
            limits=source_position_domains(xml)
            lo,hi=(np.asarray(limits[k]) for k in ('lower_bounds','upper_bounds'))
            for index in range(8):
                wrist=lo[6]+(.15+.10*index)*(hi[6]-lo[6])
                for branch,q in enumerate(hand_solutions(hand,float(wrist),[0.,-.785,0.,-2.356,0.,1.571,wrist])):
                    if np.isfinite(q).all() and np.all(q>=lo) and np.all(q<=hi):
                        require(max(map(abs,fk.residual(q,hand)))<1e-5,'midpoint FK differs')
                        rows.append(dict(hand=hand,joints=list(q),wrist=index+.5,branch=branch))
        for i,row in enumerate(rows):
            req=Query.Request();req.mode=req.IK;req.phase='ATTACHED_DESCENT';req.source_phase='READY_WORLD'
            req.header.frame_id='panda_link0';req.waypoints=[Pose()];req.start_state.is_diff=True
            req.start_state.joint_state.name=[f'panda_joint{j}' for j in range(1,8)]+['panda_finger_joint1','panda_finger_joint2']
            req.start_state.joint_state.position=list(row['joints'])+[.024,.024]
            req.payload=deepcopy(obj);req.payload.header.frame_id='panda_hand'
            hand=row['hand'];inv=Rotation.from_quat(hand[3:]).inv()
            h=req.payload.primitive_poses[0];h.position.x,h.position.y,h.position.z=inv.apply(goal-hand[:3]).tolist()
            h.orientation.x,h.orientation.y,h.orientation.z,h.orientation.w=inv.as_quat().tolist()
            (folder/f'{i}.cdr').write_bytes(serialize_message(req))
        schedule=folder/'schedule.txt';schedule.write_text(''.join(f'{i} 0\n' for i in range(len(rows))))
        with (folder/'checker.log').open('x') as log:
            subprocess.run([str(binary),str(folder),str(schedule),'--released-start','--ros-args','--params-file',str(config)],
                           stdout=log,stderr=subprocess.STDOUT,timeout=45,check=True)
        samples=[]
        for line in (folder/'checker.log').read_text().splitlines():
            if not line.startswith('RELEASE '):continue
            _,idx,x,y,z,kind,gap,body,world=line.split()
            require(int(idx)==len(samples) and dist(list(map(float,(x,y,z))),goal)<1e-5,'released FK or order differs')
            row=rows[int(idx)]
            if kind=='COLLISION' and int(idx)>=original_count and gap==body==world=='NA':
                samples.append(dict(wrist=row['wrist'],branch=row['branch'],collision=True,gap_m=None));continue
            require(kind=='CLEAR' and isfinite(float(gap)),'invalid open state')
            gap=float(gap)
            if int(idx)<original_count:
                require(abs(gap-row['open_gap_m'])<1e-6 and (gap>=.005)==row['clear'],'FCL distance or verdict differs')
            samples.append(dict(wrist=row['wrist'],branch=row['branch'],gap_m=gap,robot_body=body,world_object=world))
        require(len(samples)==len(rows),'incomplete measured endpoint replay')
        result['layouts'][slot['slot']]=dict(result_sha256=slot['result_sha256'],measured=samples[:original_count],
                                            hypothetical_open_only=samples[original_count:])
        if check_motion and slot['slot']=='obstacle.negative_y_barrier.01.native':
            from replay_midpoint_motion import inspect
            i,=[j for j,s in enumerate(samples) if j>=original_count and (s['gap_m'] or 0)>=.005]
            result['midpoint_motion']=inspect(folder,i,rows[i],params,obj,binary)
    require(len(result['layouts'])==3,'three recorded native layouts required')
    atomic(out/'result.json',result)
    for name,row in result['layouts'].items():
        print(name,max(row['measured'],key=lambda s:s['gap_m']), 'midpoints above floor:',
              [(v['wrist'],v['branch'],v['gap_m']) for v in row['hypothetical_open_only'] if (v['gap_m'] or 0)>=.005])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch',type=Path);parser.add_argument('out',type=Path)
    parser.add_argument('--check-motion',action='store_true')
    args=parser.parse_args();run(args.batch.resolve(),args.out.resolve(),check_motion=args.check_motion)
