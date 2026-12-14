"""Plan loaded routes from a prior successful lift; never execute or attach globally."""
from copy import deepcopy
from math import dist

from moveit_msgs.msg import PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict

from audit_gazebo_probe_lift import audit
from audit_overhead_reference import digest, read
from execute_live_transit import scene, scene_authority, service
from gazebo_loaded_transfer import GENTLE_TRANSFER_ACCELERATION, predict_routes, set_payload_center
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS
from plan_corrected_reference import fk_pose, position


def install_target(node,out,source,obj):
    corrected = read(source/'live_corrected_scene.json')
    if obj.id!='target_cube' or obj.header.frame_id!='panda_link0':
        raise ValueError('expected a base-frame replay target')
    for key,value in zip('xyz',corrected['corrected_center_m'],strict=True):
        setattr(obj.pose.position,key,value)
    baseline = scene(node)
    if baseline.robot_state.attached_collision_objects or any(o.id==obj.id for o in baseline.world.collision_objects):
        raise ValueError('replay requires an empty target slot')
    diff = PlanningScene(is_diff=True)
    diff.robot_state.is_diff = True
    diff.world.collision_objects = [obj]
    if not service(node,ApplyPlanningScene,'/apply_planning_scene',
                   ApplyPlanningScene.Request(scene=diff),3.).success:
        raise ValueError('route replay scene update refused')
    added = scene(node)
    if (scene_authority(added)[:5]!=scene_authority(baseline)[:5]
            or [o for o in added.world.collision_objects if o.id!=obj.id]!=list(baseline.world.collision_objects)
            or added.robot_state.attached_collision_objects):
        raise ValueError('route replay modified unrelated scene geometry')
    atomic(out/'route_replay_scene.json',message_to_ordereddict(added))
    return added


def replay(node,out,source,obj,*,gentle=False):
    verified = audit(source)
    if not verified['verified']:
        raise ValueError('route replay requires independently verified physical lift')
    added = install_target(node,out,source,obj)
    archived = read(source/'gazebo_lift_goal.json')['trajectory']['joint_trajectory']
    q = dict(zip(archived['joint_names'],archived['points'][-1]['positions'],strict=True))
    fingers = read(source/'gazebo_close_result.json')['finger_positions_m']
    q.update(zip(JOINTS,fingers,strict=True))
    state = RobotState(is_diff=True)
    state.joint_state.name = [*ARM,*JOINTS]
    state.joint_state.position = [q[j] for j in state.joint_state.name]
    start = fk_pose(node,state)
    lift = read(source/'gazebo_lift_result.json')
    if dist(position(start),lift['hand_after_m'])>.001:
        raise ValueError('archived planned joints do not approximate the measured hand endpoint')
    physical = deepcopy(lift['object_after']['pose'])
    physical['position']['z'] -= .72
    req = deserialize_message((source/'live_closure/0.cdr').read_bytes(),Query.Request)
    req.mode,req.source_phase,req.phase = Query.Request.CARTESIAN,'READY_WORLD','ATTACHED_TRANSFER'
    req.start_state = state
    req.max_step = .001
    req.velocity_scaling = req.acceleration_scaling = .03
    if gentle:
        req.acceleration_scaling = GENTLE_TRANSFER_ACCELERATION
    set_payload_center(req.payload,message_to_ordereddict(start),physical)
    reply,_,attempts = predict_routes(node,out,req,start,physical,[.5,-.3,.041],extended=True)
    if scene_authority(scene(node))!=scene_authority(added):
        raise ValueError('private replay changed authoritative world')
    atomic(out/'route_replay_result.json',dict(policy='archived_lift_route_screen_v2',attempts=attempts,
        plan_found=any(a['valid'] and a['fraction']==1. for a in attempts),
        dispatch_eligible_found=reply is not None,archived_result_sha256=digest(source/'gazebo_lift_result.json'),
        archived_goal_sha256=digest(source/'gazebo_lift_goal.json'),
        start_pose=message_to_ordereddict(start),measured_object_base_pose=physical,
        archived_endpoint_approximation=True,commands=False,physical_transfer=False,qualification=False))
    print(attempts,flush=True)
