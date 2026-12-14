#!/usr/bin/env python3
"""Exercise the installed read-only model checker with public Panda resources, no running ROS graph."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AllowedCollisionEntry,CollisionObject,PlanningScene
from panda_manipulation.model_check_session import GenerationSession
from panda_manipulation_cpp.endpoint_fk import EndpointFk,hand_solutions
from panda_manipulation.start_scene_admission import NAMES,HOME
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import serialize_message
from shape_msgs.msg import SolidPrimitive
import yaml


def box(name,xyz,size):
    obj=CollisionObject(id=name);obj.header.frame_id='panda_link0';obj.pose.orientation.w=1.
    shape=SolidPrimitive(type=SolidPrimitive.BOX,dimensions=size)
    p=Pose();p.orientation.w=1.;p.position.x,p.position.y,p.position.z=xyz
    obj.primitives=[shape];obj.primitive_poses=[p];return obj


def check(out):
    out.mkdir(parents=True,exist_ok=False)
    model=(Path(get_package_share_directory('moveit_resources_panda_description'))/'urdf/panda.urdf').read_text()
    srdf=(Path(get_package_share_directory('moveit_resources_panda_moveit_config'))/'config/panda.srdf').read_text()
    fk=EndpointFk(model);home_hand=fk.pose(HOME[:7]);matrix=fk.link_matrix(HOME[:7],'panda_hand')
    if max(abs(home_hand[i]-matrix[4*i+3]) for i in range(3))>1e-12 or max(map(abs,fk.residual(HOME[:7],home_hand)))>1e-12:
        raise ValueError('installed hand FK and link transform disagree')
    branch_counts=[]
    for joints in [HOME[:7],[.66,1.05,-.75,-1.35,.60,1.34,.59],[-.35,.45,.60,-1.54,-.32,1.73,-.62]]:
        pose=fk.pose(joints)
        valid=[q for q in hand_solutions(pose,joints[6],joints) if all(map(math.isfinite,q))]
        if (not valid or min(max(abs(a-b) for a,b in zip(q,joints)) for q in valid)>1e-5 or
                any(max(map(abs,fk.residual(q,pose)))>1e-5 for q in valid)):
            raise ValueError('installed Panda IK branches disagree with URDF FK')
        branch_counts.append(len(valid))
    if any(all(map(math.isfinite,q)) for q in hand_solutions([5.,0.,0.,0.,0.,0.,1.],0.,HOME[:7])):
        raise ValueError('installed Panda IK accepted unreachable target')
    for bad in ([0.]*7,[0.,0.,math.nan,0.,0.,0.,1.]):
        try:hand_solutions(bad,0.,HOME[:7])
        except ValueError:continue
        raise ValueError('installed Panda IK failed to reject invalid pose')
    cfg=out/'model.yaml';cfg.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':{
        'robot_description':model,'robot_description_semantic':srdf}}}))
    scene=PlanningScene(robot_model_name=ET.fromstring(model).attrib['name'])
    js=scene.robot_state.joint_state;js.name=list(NAMES);js.position=list(HOME)
    target=box('target_cube',[1.5,0.,.6],[.05,.05,.08])
    obstacle=box('obstacle_block',[1.5,1.5,.6],[.35,.35,.35])
    scene.world.collision_objects=[box('table',[1.5,0.,.48],[.5,.5,.05]),target,obstacle]
    disabled={frozenset([e.attrib['link1'],e.attrib['link2']]) for e in ET.fromstring(srdf).findall('disable_collisions')}
    names=sorted({v for pair in disabled for v in pair}|{'target_cube','table','panda_rightfinger','panda_leftfinger'})
    scene.allowed_collision_matrix.entry_names=names
    scene.allowed_collision_matrix.entry_values=[AllowedCollisionEntry(enabled=[frozenset([a,b]) in disabled for b in names]) for a in names]
    req=Query.Request();req.mode=req.IK;req.source_phase='READY_WORLD';req.phase='RELEASED_CLEARANCE'
    req.start_state=scene.robot_state;req.payload=target;req.header.frame_id='panda_link0'
    q=Pose();q.orientation.w=1.;req.waypoints=[q]
    (out/'0.cdr').write_bytes(serialize_message(req))
    schedule=out/'state.txt';schedule.write_text('0 0\n');results=[]
    with GenerationSession.from_install(cfg,out) as worker:
        for i,blocked in enumerate((False,True,False)):
            p=scene.world.collision_objects[-1].primitive_poses[0].position
            p.x,p.y,p.z=(0.,0.,.32) if blocked else (1.5,1.5,.6)
            (out/'scene-0.cdr').write_bytes(serialize_message(scene))
            log=out/f'state_{i}.log';worker.check(cfg,out,schedule,log,'--release-state',15.)
            row,=[l for l in log.read_text().splitlines() if l.startswith('OPEN ')];fields=row.split()
            if (fields[1:4]!=['0',str(int(blocked)),str(int(blocked))] or
                    blocked!=any('obstacle_block' in pair.split('/') for pair in fields[4:])):
                raise ValueError('unexpected fresh-scene collision verdict: '+row)
            results.append(row)
        report=dict(verdicts=results,session_jobs=worker.jobs,checker_sha256=sha256(worker.binary.read_bytes()).hexdigest(),
                    installation=str(worker.binary),home_hand_pose=home_hand,ik_valid_branch_counts=branch_counts,
                    physical_test=False,commands_sent=0)
    (out/'result.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    check(p.parse_args().output.resolve())
