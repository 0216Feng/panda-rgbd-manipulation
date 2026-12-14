"""Read-only descent prediction from a verified physical transfer endpoint."""
from copy import deepcopy
from math import dist, radians

from moveit_msgs.msg import RobotState
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from geometry_msgs.msg import Pose

from audit_overhead_reference import digest, read
from audit_transfer_attitude import audit as audit_transfer
from execute_live_transit import scene, scene_authority, service
from gazebo_loaded_transfer import set_payload_center, transfer_duration
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import PoseSpec, Vector3, compose_pose, quaternion_from_euler, relative_pose, rotate_vector
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS
from plan_corrected_reference import fk_pose, position
from replay_loaded_routes import install_target


BASE_Z_M = .72
PLACE = [.5,-.3,.041]
GAP_M = .001
YAWS_DEG = (0, -15, 15, -30, 30, -60, 60, -90, 90, 180)
POLICY = 'measured_transfer_descent_plan_only_v3'


def support_extent(physical, size):
    q = _pose(physical).orientation
    axes = (Vector3(1.,0.,0.),Vector3(0.,1.,0.),Vector3(0.,0.,1.))
    return sum(abs(rotate_vector(axis,q).z)*dimension/2
               for axis,dimension in zip(axes,size,strict=True))


def descent_options(start, physical, extent, yaws=YAWS_DEG):
    start_pose = _pose(start)
    physical_pose = _pose(physical)
    hand_from_box = relative_pose(physical_pose,start_pose,'target_cube')
    for label,z in (('nominal',PLACE[2]),('support_gap',extent+GAP_M)):
        center = [*PLACE[:2],z]
        goal_box = PoseSpec('panda_link0',Vector3(*center),physical_pose.orientation)
        yield label,center,z-extent,[compose_pose(goal_box,hand_from_box,'panda_link0').as_dict()]
    for yaw in yaws:
        orientation = quaternion_from_euler(0.,0.,radians(yaw))
        high_box = PoseSpec('panda_link0',physical_pose.position,orientation)
        goal_box = PoseSpec('panda_link0',Vector3(*PLACE),orientation)
        yield f'upright_yaw_{yaw}',PLACE,GAP_M,[
            compose_pose(box,hand_from_box,'panda_link0').as_dict() for box in (high_box,goal_box)]


def replay(node,out,source,obj):
    verified = audit_transfer(source)
    if (verified['transfer']['status']!='physical_loaded_transfer'
            or verified['cancellation'] is not None or verified['samples']<=0):
        raise ValueError('descent replay needs an audited transfer with sampled attitude')
    added = install_target(node,out,source,obj)
    measured = read(source/'gazebo_transfer_result.json')
    trajectory = read(source/'gazebo_transfer_goal.json')['trajectory']['joint_trajectory']
    state = RobotState(is_diff=True)
    q = dict(zip(trajectory['joint_names'],trajectory['points'][-1]['positions'],strict=True))
    q.update(zip(JOINTS,read(source/'gazebo_close_result.json')['finger_positions_m'],strict=True))
    state.joint_state.name = [*ARM,*JOINTS]
    state.joint_state.position = [q[name] for name in state.joint_state.name]
    start = fk_pose(node,state)
    seed_error = dist(position(start),measured['hand_end_m'])
    if seed_error>.001:
        raise ValueError('transfer seed does not match the measured hand position')
    physical = deepcopy(measured['object_after']['pose'])
    physical['position']['z'] -= BASE_Z_M
    req = deserialize_message((source/'live_closure/0.cdr').read_bytes(),Query.Request)
    req.mode,req.source_phase,req.phase = Query.Request.CARTESIAN,'READY_WORLD','ATTACHED_DESCENT'
    req.start_state = state
    req.max_step,req.velocity_scaling,req.acceleration_scaling = .001,.01,.01
    req.measure_palm_goal_clearance = True
    set_payload_center(req.payload,message_to_ordereddict(start),physical)
    size = list(req.payload.primitives[0].dimensions)
    if size != [.05,.05,.08]:
        raise ValueError('unexpected payload geometry')
    extent = support_extent(physical,size)
    rows = []
    start_dict = message_to_ordereddict(start)
    for label,center,support,waypoints in descent_options(start_dict,physical,extent):
        req.waypoints = [Pose() for _ in waypoints]
        for msg,pose in zip(req.waypoints,waypoints,strict=True):
            set_message_fields(msg,{key:pose[key] for key in ('position','orientation')})
        req_file,rep_file = (out/f'descent_{label}_{kind}.json' for kind in ('request','reply'))
        atomic(req_file,message_to_ordereddict(req))
        rep = service(node,Query,'/evaluate_payload_prediction',req,8.)
        atomic(rep_file,message_to_ordereddict(rep))
        duration = transfer_duration(rep.trajectory.joint_trajectory) if rep.valid else None
        rows.append(dict(label=label,object_goal_center_m=center,
            predicted_lowest_box_z_m=support,fraction=rep.fraction,
            valid=rep.valid,error=rep.error_code.val,stage=rep.failure_stage,reason=rep.reason,
            collision=[rep.first_collision_body_a,rep.first_collision_body_b],
            goal_clearance_m=rep.palm_goal_clearance_m if rep.palm_goal_clearance_available else None,
            duration_ns=duration,request_sha256=digest(req_file),reply_sha256=digest(rep_file)))
    if scene_authority(scene(node))!=scene_authority(added):
        raise ValueError('private descent preview changed scene ownership')
    atomic(out/'descent_replay_result.json',dict(policy=POLICY,
        transfer_result_sha256=digest(source/'gazebo_transfer_result.json'),
        measured_object_base_pose=physical,seed_fk_error_m=seed_error,
        hand_start=message_to_ordereddict(start),rows=rows,commands=False,qualification=False))
    print(rows,flush=True)
