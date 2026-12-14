"""Recheck fresh descent geometry and run one closed-gripper Gazebo descent."""
from copy import deepcopy
from math import dist
import time

from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory

from audit_overhead_reference import digest
from check_bounded_connection import parse
from check_corrected_contact import checker
from check_fresh_suffix import positions, rebase_start
from check_timed_splice import write_case
from execute_live_transit import scene, scene_authority
from execute_loaded_reorientation import deviation, guarded_motion, hand_pose, relative
from gazebo_loaded_transfer import set_payload_center
from gazebo_probe_lift import await_stopped, bilateral
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import BASE_Z_M, PLACE, support_extent


def projection(pose):
    p = deepcopy(pose)
    p['position']['z'] -= BASE_Z_M
    error = dist(positions(p),PLACE)
    bottom = p['position']['z']-support_extent(p,[.05,.05,.08])
    return dict(center_error_m=error,bottom_above_table_m=bottom,within_envelope=error<=.002 and bottom>=0.)


def execute(out,probe,installed,observe_target,prior,fk,fk_binary,args):
    node = probe.node
    latest = observe_target(time.monotonic())
    state,q = await_stopped(node,probe.latest)
    current_hand = hand_pose(fk,[q[j] for j in ARM])
    previous = relative(prior['hand_pose'],prior['object']['pose'])
    measured = relative(current_hand,latest['pose'])
    offset,angle = deviation(previous,measured)
    now = node.get_clock().now().nanoseconds
    if offset>.001 or angle>.0174533 or bilateral(probe,now,probe.floor)<3:
        raise ValueError('stopped feedback changed after high reorientation')
    full = scene(node)
    if scene_authority(full)!=scene_authority(installed):
        raise ValueError('descent scene changed after reorientation')
    folder = out/'live_descent_check'
    folder.mkdir()
    (folder/'scene-1.cdr').write_bytes(bytes(serialize_message(full)))
    prior_req = args.output/'13.cdr'
    prior_spline = args.output/'13-spline.cdr'
    req = deserialize_message(prior_req.read_bytes(),Query.Request)
    req.start_state = state
    world = deepcopy(latest['pose'])
    world['position']['z'] -= BASE_Z_M
    set_payload_center(req.payload,current_hand,world)
    aimed = compose_pose(_pose(message_to_ordereddict(req.waypoints[0])),
                         _pose(message_to_ordereddict(req.payload.pose)),'world').as_dict()
    aimed['position']['z'] += BASE_Z_M
    predicted = projection(aimed)
    raw = message_to_ordereddict(deserialize_message(prior_spline.read_bytes(),JointTrajectory))
    correction = rebase_start(raw,[q[j] for j in ARM],1.)
    row = write_case(folder,'0',bytes(serialize_message(req)),raw)
    log = checker(args.checker.resolve(),args.parameters.resolve(),folder,['0 1'],
                  '--descent-spline','descent')
    parse(log,{'0':row})
    samples = [line.split() for line in log.splitlines() if line.startswith('DESCENT_FK ')]
    if len(samples)==1:
        _,_,m,rad = samples[0]
        row.update(maximum_line_error_m=float(m),maximum_attitude_error_rad=float(rad))
    admitted = (row['passed'] and predicted['within_envelope'] and len(samples)==1
        and 0.<=row['maximum_line_error_m']<=.001 and 0.<=row['maximum_attitude_error_rad']<=.01)
    atomic(folder/'result.json',dict(policy='same_run_loaded_descent_check_v1',admitted=admitted,
        dynamics_and_collision=row,projection=predicted,joint_correction_rad=correction,
        hand_pose=current_hand,object=latest,source_request_sha256=digest(prior_req),
        source_spline_sha256=digest(prior_spline),retention_sha256=digest(out/'gazebo_reorientation_result.json'),
        log_sha256=digest(folder/'descent.log'),scene_sha256=digest(folder/'scene-1.cdr'),
        commands=False,qualification=False))
    if not admitted:
        raise ValueError('same-run fresh descent precheck refused')
    result = guarded_motion(out,probe,installed,observe_target,
        dict(hand_pose=current_hand,object_after=latest),q,fk,fk_binary,folder/'0-spline.cdr',stage='descent')
    if result:
        final = projection(result['object']['pose'])
        dz = latest['pose']['position']['z']-result['object']['pose']['position']['z']
        marker = dict(verified=result['verified'] and final['within_envelope']
            and .117<=dz<=.123,measured_projection=final,observed_drop_m=dz,
            result_sha256=digest(out/'gazebo_descent_result.json'),released=False,qualification=False)
        atomic(out/'gazebo_descent_validation.json',marker)
        if marker['verified'] and probe.latest.get('live_release_setup'):
            from execute_loaded_release import execute as release
            release(out,probe,installed,observe_target,result,fk,args,probe.latest['live_release_setup'])
