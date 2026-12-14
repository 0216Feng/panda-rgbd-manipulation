"""Plan from the archived transfer joints to verified reverse descent branches."""
from copy import deepcopy
from math import dist, isfinite

from moveit_msgs.msg import Constraints, JointConstraint
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rosidl_runtime_py.convert import message_to_ordereddict

from audit_measured_placement import audit
from audit_overhead_reference import digest, read
from execute_live_transit import scene, scene_authority, service
from gazebo_loaded_transfer import transfer_duration
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_routes import install_target
from run import serialize


JOINT_TOLERANCE = .001


def shortlist(report):
    selected = {}
    for row in report['ranked']:
        selected.setdefault(row['wrist_rad'],row)
    return list(selected.values())[:3]


def joint_error(names,positions,wanted):
    if len(names)!=7 or set(names)!=set(ARM) or len(positions)!=7 or len(wanted)!=7 or (
            not all(isfinite(x) for x in [*positions,*wanted])):
        raise ValueError('invalid connection joint vector')
    actual = dict(zip(names,positions,strict=True))
    return max(abs(actual[n]-v) for n,v in zip(ARM,wanted,strict=True))


def replay(node,out,source,obj,*,descent,measured,nominal):
    checked = audit(measured,descent,source,nominal)
    candidates = shortlist(checked)
    if not candidates:
        raise ValueError('no verified reverse descent branches')
    added = install_target(node,out,source,obj)
    frozen = read(descent/'route_replay_scene.json')
    actual = message_to_ordereddict(added)
    if any(actual[key]!=frozen[key] for key in (
            'robot_model_name','allowed_collision_matrix','world','link_padding','link_scale')):
        raise ValueError('connection world or collision policy differs from descent screen')
    template = read(descent/'descent_upright_yaw_-90_request.json')
    template.update(mode=2,phase='ATTACHED_TRANSFER',waypoints=[],measure_palm_goal_clearance=False,
                    velocity_scaling=.03,acceleration_scaling=.03)
    request,_ = serialize(Query.Request,template)
    start = request.start_state.joint_state
    positions = dict(zip(start.name,start.position,strict=True))
    q0 = [positions[j] for j in ARM]
    rows = []
    for branch in candidates:
        goal = branch['upper_joints_rad']
        plan = request.motion_plan_request
        plan.group_name,plan.planner_id = 'panda_arm','RRTConnectkConfigDefault'
        plan.num_planning_attempts,plan.allowed_planning_time = 1,3.
        plan.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name,position=q,tolerance_above=JOINT_TOLERANCE/2,
                            tolerance_below=JOINT_TOLERANCE/2,weight=1.)
            for name,q in zip(ARM,goal,strict=True)])]
        root = f"connect_{branch['index']}"
        req_path,rep_path = (out/f'{root}_{suffix}.json' for suffix in ('request','reply'))
        atomic(req_path,message_to_ordereddict(request))
        response = service(node,Query,'/evaluate_payload_prediction',request,8.)
        atomic(rep_path,message_to_ordereddict(response))
        jt = response.trajectory.joint_trajectory
        timing = transfer_duration(jt) if response.valid else None
        entry = exit_ = length = None
        if timing is not None:
            entry = joint_error(jt.joint_names,jt.points[0].positions,q0)
            exit_ = joint_error(jt.joint_names,jt.points[-1].positions,goal)
            length = sum(dist(a.positions,b.positions) for a,b in zip(jt.points,jt.points[1:]))
        rows.append(dict(branch=branch,valid=response.valid,fraction=response.fraction,error=response.error_code.val,
            stage=response.failure_stage,reason=response.reason,duration_ns=timing,start_error_rad=entry,
            connection_error_rad=exit_,path_length_rad=length,request_sha256=digest(req_path),
            reply_sha256=digest(rep_path),joined=timing is not None and response.fraction==1.
                and response.error_code.val==1 and entry<=JOINT_TOLERANCE and exit_<=JOINT_TOLERANCE))
    if scene_authority(scene(node))!=scene_authority(added):
        raise ValueError('connection changed planning-scene authority')
    atomic(out/'connection_result.json',dict(policy='measured_minus135_joint_connection_v1',
        measured_screen_sha256=checked['source_result_sha256'],attempts=rows,
        timed_descent_verified=False,commands=False,qualification=False))
    print({r['branch']['index']:(r['joined'],r['stage'],r['reason']) for r in rows},flush=True)
