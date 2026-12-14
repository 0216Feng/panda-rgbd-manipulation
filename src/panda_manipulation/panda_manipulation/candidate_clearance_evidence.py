"""Bind a rejected nominal clearance RPC to its evaluated scene and phase owner."""
from copy import deepcopy
from hashlib import sha256
import json
from math import isfinite
import time

POLICY='owned_candidate_clearance_rpc_v1'
ARM=[f'panda_joint{i}' for i in range(1,8)]
FINGERS=['panda_finger_joint1','panda_finger_joint2']


def digest(value):return sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def owner(node):
    session=node.payload_contact_session
    if session is None or session.busy or not session.events or session.phase not in ('READY_WORLD','APPROACH_WORLD'):
        raise ValueError('candidate clearance lacks a settled empty-hand owner')
    return dict(phase=session.phase,sequence=session.events[-1]['sequence'],expected=deepcopy(session.expected))


def prepare(node,candidate,result,request,clock=time.monotonic):
    from rosidl_runtime_py.convert import message_to_ordereddict
    request.include_source_scene=True
    raw=deepcopy(message_to_ordereddict(request))
    prefix=result['pre_grasp_trajectory'].joint_trajectory
    return dict(policy=POLICY,candidate_id=candidate['candidate_id'],candidate=deepcopy(candidate),
        prefix_joint_names=list(prefix.joint_names),prefix_positions=[list(p.positions) for p in prefix.points],
        preclose_check=deepcopy(result['preclose_approach_check']),owner=owner(node),request=raw,
        request_sha256=digest(raw),started_monotonic_s=clock(),received_monotonic_s=None,response=None,
        required_margin_m=node.grasp_candidate_min_obstacle_clearance_m,
        excluded_world_objects=list(node.grasp_candidate_clearance_excluded_world_objects),
        owner_unchanged=False,validated=False)


def validate(value):
    from panda_manipulation_cpp.srv import EvaluateTrajectoryClearance
    from rosidl_runtime_py.set_message import set_message_fields
    from .payload_contact_session import scene_snapshot
    from .execution_scene_readback import snapshot_errors
    from .pick_plan_pipeline import grasp_candidate_clearance_eligible
    if value['policy']!=POLICY or not value['candidate_id'] or value['request_sha256']!=digest(value['request']):
        raise ValueError('candidate clearance request identity differs')
    if (value['owner_unchanged'] is not True or not all(type(value[k]) in (int,float) and isfinite(value[k])
            for k in ('started_monotonic_s','received_monotonic_s','required_margin_m'))
            or not 0<=value['received_monotonic_s']-value['started_monotonic_s']<=10.15
            or value['required_margin_m']<0.):
        raise ValueError('candidate clearance owner/clock/margin invalid')
    def restore(message,fields):
        try:
            set_message_fields(message,fields)
        except AssertionError as error:
            raise ValueError('clearance ROS field violates its generated type') from error
        return message
    if value['request']['include_source_scene'] is not True or value['response']['success'] is not True:
        raise ValueError('clearance request/response flags missing')
    request=restore(EvaluateTrajectoryClearance.Request(),deepcopy(value['request']))
    raw_response=deepcopy(value['response'])
    # rosidl's JSON projection emits an octet as a character, while its setter needs bytes.
    scene=raw_response['source_scene']
    for obj in scene['world']['collision_objects']+[a['object'] for a in scene['robot_state']['attached_collision_objects']]:
        operation=obj['operation']
        if type(operation) is not str or len(operation)!=1 or not 0<=ord(operation)<=3:
            raise ValueError('clearance collision operation representation differs')
        obj['operation']=bytes([ord(operation)])
    response=restore(EvaluateTrajectoryClearance.Response(),raw_response)
    if value['owner']['phase'] not in ('READY_WORLD','APPROACH_WORLD'):
        raise ValueError('clearance source owner is not an empty-hand phase')
    names=list(request.trajectory.joint_trajectory.joint_names);points=request.trajectory.joint_trajectory.points
    if (not request.include_source_scene or request.group_name!='panda_arm' or len(names)!=9 or set(names)!=set(ARM+FINGERS)
            or list(request.excluded_world_objects)!=value['excluded_world_objects']
            or not 2<=len(points)<=8192 or response.success is not True or response.source_scene.is_diff):
        raise ValueError('candidate clearance RPC shape/source missing')
    for point in points:
        if len(point.positions)!=9 or any(not isfinite(v) for v in point.positions):raise ValueError('clearance positions invalid')
        values=dict(zip(names,point.positions))
        if any(values[name]!=.035 for name in FINGERS):raise ValueError('clearance must score the explicit planned-open fingers')
    prefix=value['prefix_positions'];prefix_names=value['prefix_joint_names']
    if prefix_names!=ARM or not 2<=len(prefix)<len(points):raise ValueError('clearance prefix missing')
    for point,positions in zip(points,prefix):
        if len(positions)!=7 or any(dict(zip(names,point.positions))[name]!=p for name,p in zip(prefix_names,positions)):
            raise ValueError('clearance trajectory differs from its nominal prefix')
    endpoint=value['preclose_check'];values=dict(zip(names,points[-1].positions))
    if (endpoint['success'] is not True or endpoint['fraction']!=1.
            or endpoint['trajectory_end_names']!=ARM or len(endpoint['trajectory_end_positions'])!=7
            or any(values[name]!=p for name,p in zip(ARM,endpoint['trajectory_end_positions']))):
        raise ValueError('clearance path lacks its complete private preclose endpoint')
    problems=snapshot_errors(value['owner']['expected'],scene_snapshot(response.source_scene))
    if problems:raise ValueError('clearance monitored scene does not match owned payload/ACM: '+'; '.join(problems))
    for distance,index,link,body in ((response.minimum_clearance_m,response.minimum_point_index,response.robot_link,response.world_object),
            (response.unfiltered_minimum_clearance_m,response.unfiltered_minimum_point_index,response.unfiltered_robot_link,response.unfiltered_world_object)):
        if not isfinite(distance) or not 0<=index<len(points) or not link or not body:
            raise ValueError('clearance result distance/index/body invalid')
    collision=response.unfiltered_minimum_clearance_m < -1e-6
    measured=dict(scene_clearance_available=True,scene_clearance_collision=collision,
        minimum_scene_clearance_m=response.unfiltered_minimum_clearance_m,minimum_obstacle_clearance_m=response.minimum_clearance_m)
    return dict(rejected=not grasp_candidate_clearance_eligible(measured,value['required_margin_m']),**measured)


def finish(node,candidate,request,value,response,clock=time.monotonic):
    from rosidl_runtime_py.convert import message_to_ordereddict
    if value['candidate']!=candidate or value['candidate_id']!=candidate['candidate_id'] or value['owner']!=owner(node):
        raise ValueError('candidate clearance ownership changed while waiting')
    if digest(message_to_ordereddict(request))!=value['request_sha256']:raise ValueError('clearance request mutated in flight')
    value.update(received_monotonic_s=clock(),response=deepcopy(message_to_ordereddict(response)),owner_unchanged=True)
    measured=validate(value);value['validated']=True
    return measured


def bound(node,result,*,require_rejection=False):
    try:
        value=result['clearance_rpc_evidence'];measured=validate(value)
        if (value['validated'] is not True or value['candidate_id']!=result['candidate_id']
                or (require_rejection and not measured['rejected'])
                or value['required_margin_m']!=node.grasp_candidate_min_obstacle_clearance_m
                or value['excluded_world_objects']!=list(node.grasp_candidate_clearance_excluded_world_objects)
                or value['preclose_check']!=result['preclose_approach_check']
                or any(result.get(k)!=v for k,v in measured.items() if k!='rejected')):return False
        from .preclose_approach import _record_event
        event=_record_event(value['preclose_check'],node.private_prediction_events,2)
        candidate=value['candidate']
        if (candidate['candidate_id']!=value['candidate_id']
                or event['request']['header']['frame_id']!=candidate['grasp_pose']['frame_id']
                or event['request']['waypoints']!=[dict(position=candidate[k]['position'],orientation=candidate[k]['orientation'])
                    for k in ('pre_grasp_pose','grasp_pose')]):return False
        phase=value['owner'];events=node.payload_contact_session.events
        if type(phase['sequence']) is not int or not 1<=phase['sequence']<=len(events):return False
        event=events[phase['sequence']-1]
        return (event['sequence']==phase['sequence'] and event['phase']==phase['phase'] and event['expected']==phase['expected']
            and event['apply_acknowledged'] is True and event['errors']==[])
    except (ValueError,TypeError,KeyError,IndexError,AttributeError,OverflowError):return False


def rejected(node,result):
    return bound(node,result,require_rejection=True)
