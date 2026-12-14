"""Panda wrist geometry warm-start; KDL/MoveIt remains the IK and collision authority."""
from copy import deepcopy
from hashlib import sha256
import json
from math import atan2,cos,hypot,isfinite,sin,sqrt
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from .geometry import Quaternion,Vector3,compose_pose,rotate_vector
from .execution_scene_readback import _pose
from .ik_consistency import SURVEY_POLICY as CONSISTENT_SURVEY_POLICY,WINDOW
from .ik_consistency import source_position_domains

POLICY='panda_goal_conditioned_wrist_seed_v1'
SURVEY_POLICY='goal_conditioned_wrist_endpoint_survey_v2'
MODEL_KEY='src/panda_manipulation/urdf/panda_balanced.urdf.xacro'
ARM=[f'panda_joint{i}' for i in range(1,8)]
FINGERS=['panda_finger_joint1','panda_finger_joint2']
HOME=[0.,-.785,0.,-2.356,0.,1.571,.785]
MODEL=dict(wrist_offset_x_m=.088,flange_offset_z_m=.107,hand_fixed_yaw_rad=-.785398163397,
    joint7_soft_limits=[-2.8973,2.8973],base_translation_world=[0.,0.,.72])
AUX=dict(id='static_auxiliary_obstacle',pose_xyz=[.37,-.24,.15],size=[.12,.12,.30])
SPEC=dict(policy=POLICY,maximum_seeds=3,seed0_changed=False,changed_home_seed_indices=[1,2],
    only_changed_joint='panda_joint7',minimum_normalized_joint_margin=.01,
    source_geometry='existing_world_geometry_readback',expected_auxiliary_box=AUX,
    expected_model=MODEL,goal_changed=False,collision_permissions_changed=False,
    ik_timeout_changed=False,planning_budget_changed=False,ik_solution_implied=False)


def canonical(value):return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)


def load_model(path):
    path=Path(path);raw=path.read_bytes();root=ET.fromstring(raw)
    def get(name,parent,child,kind):
        joint=root.find(f"joint[@name='{name}']")
        if (joint is None or joint.find('parent') is None or joint.find('child') is None
                or joint.get('type')!=kind or joint.find('parent').get('link')!=parent
                or joint.find('child').get('link')!=child):raise ValueError('unsupported Panda wrist chain')
        origin=joint.find('origin')
        xyz=[float(v) for v in origin.get('xyz','0 0 0').split()]
        rpy=[float(v) for v in origin.get('rpy','0 0 0').split()]
        if len(xyz)!=3 or len(rpy)!=3 or not all(isfinite(v) for v in xyz+rpy):
            raise ValueError('invalid Panda wrist origin')
        return joint,xyz,rpy
    _,p6,_=get('panda_joint6','panda_link5','panda_link6','revolute')
    j7,p7,r7=get('panda_joint7','panda_link6','panda_link7','revolute')
    _,p8,r8=get('panda_joint8','panda_link7','panda_link8','fixed')
    _,ph,rh=get('panda_hand_joint','panda_link8','panda_hand','fixed')
    if (j7.find('axis') is None or p6!=[0.,0.,0.] or p7!=[.088,0.,0.] or r7[1:]!=[0.,0.]
            or [float(v) for v in j7.find('axis').get('xyz').split()]!=[0.,0.,1.]
            or p8!=[0.,0.,.107] or r8!=[0.,0.,0.] or ph!=[0.,0.,0.] or rh[:2]!=[0.,0.]):
        raise ValueError('Panda wrist offsets/axes differ')
    safety=j7.find('safety_controller')
    if safety is None:raise ValueError('Panda joint7 soft limits missing')
    signature=dict(deepcopy(MODEL),hand_fixed_yaw_rad=rh[2],
        joint7_soft_limits=[float(safety.get('soft_lower_limit')),float(safety.get('soft_upper_limit'))])
    if canonical(signature)!=canonical(MODEL):raise ValueError('unsupported Panda hand yaw or joint7 limits')
    return dict(policy='source_panda_wrist_chain_v1',source_key=MODEL_KEY,
        source_sha256=sha256(raw).hexdigest(),signature=signature,variable_domains=source_position_domains(raw))


def normalized_auxiliary(raw,model):
    if (raw['id']!=AUX['id'] or type(raw['operation']) is not int or raw['operation']!=0
            or len(raw['primitives'])!=1 or type(raw['primitives'][0]['type']) is not int
            or raw['primitives'][0]['type']!=1 or len(raw['primitive_poses'])!=1
            or any(raw[key] for key in ('meshes','mesh_poses','planes','plane_poses','subframe_names','subframe_poses'))):
        raise ValueError('wrist guidance requires one unchanged ADD auxiliary box')
    pose=compose_pose(_pose(raw['pose']),_pose(raw['primitive_poses'][0]),'panda_link0')
    position=[pose.position.x,pose.position.y,pose.position.z]
    frame=raw['header']['frame_id']
    if frame=='world':position=[p-b for p,b in zip(position,model['signature']['base_translation_world'])]
    elif frame!='panda_link0':raise ValueError('unsupported auxiliary frame')
    q=pose.orientation.normalized()
    if max(abs(q.x),abs(q.y),abs(q.z),abs(abs(q.w)-1.))>1e-8:
        raise ValueError('rotated auxiliary not supported by this pinned diagnostic')
    size=raw['primitives'][0]['dimensions']
    if (len(size)!=3 or any(type(v) not in (int,float) or not isfinite(v) for v in position+size)
            or any(abs(p-e)>1e-8 for p,e in zip(position,AUX['pose_xyz']))
            or any(abs(s-e)>1e-8 for s,e in zip(size,AUX['size']))):
        raise ValueError('auxiliary differs from the declared static environment')
    return deepcopy(AUX)


def initialize(node):
    enabled=getattr(node,'endpoint_survey_policy','none') in (SURVEY_POLICY,CONSISTENT_SURVEY_POLICY)
    node.wrist_seed_policy=POLICY if enabled else 'none'
    node.wrist_seed_spec=deepcopy(SPEC) if enabled else None
    node.wrist_seed_model=None;node.wrist_seed_geometry=None;node.wrist_seed_events=[]
    if enabled:
        from ament_index_python.packages import get_package_share_directory
        node.wrist_seed_model=load_model(Path(get_package_share_directory('panda_manipulation'))/'urdf/panda_balanced.urdf.xacro')


def capture_geometry(node,scene):
    from rosidl_runtime_py.convert import message_to_ordereddict
    objects=[obj for obj in scene.world.collision_objects if obj.id==AUX['id']]
    if len(objects)!=1:raise ValueError('unique auxiliary box missing from actual world readback')
    raw=deepcopy(message_to_ordereddict(objects[0]))
    if not isinstance(raw['operation'],str) or len(raw['operation'])!=1:raise ValueError('invalid auxiliary operation encoding')
    raw['operation']=ord(raw['operation'])
    normalized=normalized_auxiliary(raw,node.wrist_seed_model)
    session=node.payload_contact_session
    if session.phase!='READY_WORLD' or session.busy:raise ValueError('wrist geometry lost ready ownership')
    node.wrist_seed_geometry=dict(raw_object=raw,normalized_box=normalized,source_phase=session.phase,
        source_scene_event_sequence=session.events[-1]['sequence'],read_only=True)


def guidance(goal,model,geometry):
    if goal.get('frame_id')!='panda_link0':raise ValueError('wrist seed requires a base-frame hand goal')
    pose=_pose(goal);q=pose.orientation.normalized();box=geometry['normalized_box']
    if canonical(model['signature'])!=canonical(MODEL) or box!=AUX:raise ValueError('wrist model/box differs')
    dx,dy=pose.position.x-box['pose_xyz'][0],pose.position.y-box['pose_xyz'][1]
    norm=hypot(dx,dy)
    if norm<1e-8:raise ValueError('wrist away direction is undefined')
    local=rotate_vector(Vector3(-dx/norm,-dy/norm,0.),Quaternion(-q.x,-q.y,-q.z,q.w))
    if hypot(local.x,local.y)<1e-8:raise ValueError('wrist direction has no joint7-plane component')
    angle=-model['signature']['hand_fixed_yaw_rad']-atan2(local.y,local.x)
    joint7=atan2(sin(angle),cos(angle))
    low,high=model['signature']['joint7_soft_limits'];margin=min(joint7-low,high-joint7)/(high-low)
    if not isfinite(joint7) or margin<SPEC['minimum_normalized_joint_margin']:
        raise ValueError('conditioned wrist seed violates original joint margin')
    point=wrist_origin(goal,joint7,model)
    outside=[max(abs(p-c)-s/2,0.) for p,c,s in zip(point,box['pose_xyz'],box['size'])]
    return dict(proposed_joint7=joint7,joint7_normalized_margin=margin,model_link5_origin=point,
        point_aabb_distance_m=sqrt(sum(v*v for v in outside)),is_ik_solution=False,is_mesh_clearance=False)


def wrist_origin(goal,joint7,model):
    """One verified rigid-offset identity, not a general FK or collision solver."""
    if goal.get('frame_id')!='panda_link0' or type(joint7) not in (int,float) or not isfinite(joint7):
        raise ValueError('invalid wrist geometry inputs')
    if canonical(model['signature'])!=canonical(MODEL):raise ValueError('unsupported wrist model')
    pose=_pose(goal);theta=-MODEL['hand_fixed_yaw_rad']-joint7
    delta=rotate_vector(Vector3(-MODEL['wrist_offset_x_m']*cos(theta),-MODEL['wrist_offset_x_m']*sin(theta),
        -MODEL['flange_offset_z_m']),pose.orientation)
    return [pose.position.x+delta.x,pose.position.y+delta.y,pose.position.z+delta.z]


def condition(node,state,stamped,seed_index,candidate_id):
    if node.wrist_seed_policy!=POLICY:raise ValueError('wrist conditioning not explicitly requested')
    if type(seed_index) is not int or not 0<=seed_index<3:raise ValueError('wrist seed count outside original bound')
    if node.wrist_seed_geometry is None:raise ValueError('wrist geometry was not read before conditioning')
    goal=dict(frame_id=stamped.header.frame_id,
        position={k:getattr(stamped.pose.position,k) for k in 'xyz'},
        orientation={k:getattr(stamped.pose.orientation,k) for k in 'xyzw'})
    proof=guidance(goal,node.wrist_seed_model,node.wrist_seed_geometry)
    if node.endpoint_survey_policy==CONSISTENT_SURVEY_POLICY and seed_index:
        low,high=MODEL['joint7_soft_limits'];target=proof['proposed_joint7']
        if min(target-WINDOW-low,high-target-WINDOW)/(high-low)<.01:
            raise ValueError('conditioned consistency window violates original joint margin')
    names=list(state.joint_state.name);positions=list(state.joint_state.position)
    if (len(names)!=9 or set(names)!=set(ARM+FINGERS) or len(positions)!=9
            or any(type(v) not in (int,float) or not isfinite(v) for v in positions)):
        raise ValueError('wrist seed joints incomplete')
    conditioned=deepcopy(state)
    if seed_index:conditioned.joint_state.position[names.index('panda_joint7')]=proof['proposed_joint7']
    remaining=node.computation_budget.admit('goal_conditioned_wrist_seed')
    node.wrist_seed_events.append(dict(policy=POLICY,candidate_id=candidate_id,seed_index=seed_index,
        private_prediction_sequence=len(node.private_prediction_events)+1,goal=goal,guidance=proof,
        original_joint_names=names,original_joint_positions=positions,
        conditioned_joint_names=list(conditioned.joint_state.name),conditioned_joint_positions=list(conditioned.joint_state.position),
        applied=bool(seed_index),remaining_original_budget_s=remaining,
        budget_checked_monotonic_s=node.computation_budget.events[-1]['monotonic_s'],executed=False))
    return conditioned


def readback_errors(task):
    try:
        policy=task.get('wrist_seed_policy','none')
        if policy=='none':
            if (task.get('wrist_seed_spec') is not None or task.get('wrist_seed_events')
                    or task.get('wrist_seed_model') is not None or task.get('wrist_seed_geometry') is not None):
                raise ValueError('unrequested wrist guidance data')
            return []
        if (policy!=POLICY or task.get('endpoint_survey_policy') not in (SURVEY_POLICY,CONSISTENT_SURVEY_POLICY)
                or canonical(task['wrist_seed_spec'])!=canonical(SPEC)):
            raise ValueError('wrist guidance policy/scope/spec differs')
        model=task['wrist_seed_model'];geometry=task['wrist_seed_geometry']
        if (model['policy']!='source_panda_wrist_chain_v1' or model['source_key']!=MODEL_KEY
                or not re.fullmatch('[0-9a-f]{64}',model['source_sha256'])
                or canonical(model['signature'])!=canonical(MODEL)
                or geometry['normalized_box']!=normalized_auxiliary(geometry['raw_object'],model)
                or geometry['read_only'] is not True or geometry['source_phase']!='READY_WORLD'
                or type(geometry['source_scene_event_sequence']) is not int or geometry['source_scene_event_sequence']!=1):
            raise ValueError('wrist model or observed auxiliary geometry differs')
        from .shared_numeric_limits import balance_at
        records=task['wrist_seed_events'];events=task['private_prediction_events']
        if len(records)!=len(events) or not 1<=len(records)<=12:raise ValueError('wrist guidance query coverage differs')
        initial=task['endpoint_survey_initial_joint_state'];initial_map=dict(zip(initial['name'],initial['position']))
        ownership={attempt['private_prediction_sequence']:(face['candidate_id'],attempt['seed_index'])
            for face in task['endpoint_survey_reports'] for attempt in face['attempts']}
        for index,record in enumerate(records):
            event=events[index];request=event['request'];joints=request['start_state']['joint_state']
            seed=record['seed_index'];goal=dict(frame_id=request['header']['frame_id'],**request['waypoints'][0])
            if (record['policy']!=POLICY or record['private_prediction_sequence']!=index+1
                    or type(record['private_prediction_sequence']) is not int or type(seed) is not int or not 0<=seed<3
                    or record['executed'] is not False or type(record['applied']) is not bool or record['applied']!=bool(seed)
                    or ownership.get(index+1)!=(record['candidate_id'],seed)
                    or record['goal']!=goal or record['guidance']!=guidance(goal,model,geometry)
                    or event['source_scene_event_sequence']!=geometry['source_scene_event_sequence']
                    or event['mode']!=0 or event['phase']!='ATTACHED_DESCENT'
                    or abs(balance_at(task['computation_budget'],record['budget_checked_monotonic_s'])
                        -record['remaining_original_budget_s'])>1e-8):
                raise ValueError('wrist seed request/goal/ledger binding differs')
            original=dict(initial_map) if seed==0 else dict(zip(ARM,HOME))
            if seed:
                sign=1. if seed==1 else -1.
                original.update(panda_joint1=.5*sign,panda_joint3=1.5*sign,panda_joint5=-sign)
            original.update(dict.fromkeys(FINGERS,.024))
            names=record['original_joint_names'];positions=record['original_joint_positions']
            if len(names)!=9 or set(names)!=set(ARM+FINGERS) or len(positions)!=9 or dict(zip(names,positions))!=original:
                raise ValueError('original wrist seed changed other baseline joints')
            expected=dict(original)
            if seed:expected['panda_joint7']=record['guidance']['proposed_joint7']
            if (record['conditioned_joint_names']!=names or len(record['conditioned_joint_positions'])!=9
                    or dict(zip(names,record['conditioned_joint_positions']))!=expected
                    or joints['name']!=record['conditioned_joint_names'] or joints['position']!=record['conditioned_joint_positions']):
                raise ValueError('conditioned seed changed non-wrist joints or differs from actual query')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['goal-conditioned wrist seed evidence: '+str(error)]
