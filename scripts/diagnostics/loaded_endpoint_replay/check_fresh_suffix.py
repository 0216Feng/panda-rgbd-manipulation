"""Recheck archived timed segments in the newly measured private payload scene."""
import argparse
from copy import deepcopy
from math import dist
from pathlib import Path

import numpy as np
from scipy.interpolate import BPoly
from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory

from audit_overhead_reference import digest, read
from audit_transfer_attitude import audit as audit_transfer
from check_bounded_connection import parse, stamp
from check_corrected_contact import checker
from check_standoff import arm
from check_timed_splice import write_case
from gazebo_loaded_transfer import set_payload_center
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import BASE_Z_M, PLACE, support_extent
from run import serialize


def positions(pose):
    return [pose['position'][axis] for axis in 'xyz']


def rebase_start(path,start,window_s):
    points = path['points']
    if not 0.<window_s<stamp(points[-1])/1e9:
        raise ValueError('start correction must end before the splice')
    old = np.asarray(points[0]['positions'])
    delta = np.asarray(start)-old
    if delta.shape!=(7,) or not np.isfinite(delta).all() or max(abs(delta))>.005:
        raise ValueError('fresh joints differ by more than 5 mrad from the archived start')
    zero = np.zeros(7)
    adjustment = BPoly.from_derivatives([0.,window_s],[[delta,zero,zero],[zero,zero,zero]])
    for point in points:
        t = stamp(point)/1e9
        if t>window_s:
            break
        for i,key in enumerate(('positions','velocities','accelerations')):
            point[key] = (np.asarray(point[key])+adjustment(t,nu=i)).tolist()
    points[0]['positions'] = list(start)
    return float(max(abs(delta)))


def capture_verified(run):
    result = read(run/'result.json')
    plan = read(run/'plan.json')
    if (not plan.get('capture_loaded_suffix') or not result['strict_shutdown']
            or result['qualification']):
        raise ValueError('expected completed isolated suffix capture run')
    transfer = audit_transfer(run)
    if transfer['transfer']['status']!='physical_loaded_transfer' or transfer['cancellation']:
        raise ValueError('fresh transfer did not verify retention')
    cap = read(run/'loaded_suffix_capture.json')
    source = read(run/'gazebo_transfer_result.json')
    before,after = (cap[key] for key in ('object_before','object_after'))
    js = cap['joint_state']['joint_state']
    q = dict(zip(js['name'],js['position'],strict=True))
    drift = max(abs(q[j]-cap['subsequent_joints'][j]) for j in q)
    renewed = dist(positions(after['pose']),positions(source['object_after']['pose']))
    first_age = cap['observed_ns']-cap['joint_stamp_ns']
    if (cap['policy']!='fresh_loaded_suffix_readback_v1' or not cap['verified']
            or cap['transfer_sha256']!=digest(run/'gazebo_transfer_result.json')
            or cap['scene_sha256']!=digest(run/'loaded_suffix_scene.json')
            or cap['suffix_commanded'] or cap['release_commanded'] or cap['qualification']
            or cap['bilateral_stamps']<3 or not 0<=first_age==cap['joint_age_ns']<=250_000_000
            or not 0<=cap['joint_wall_age_s']<=.25
            or drift!=cap['max_joint_drift_rad'] or drift>.001
            or not source['object_after']['received_monotonic_s']<before['received_monotonic_s']<after['received_monotonic_s']
            or renewed!=cap['from_transfer_object_delta_m'] or renewed>.002
            or dist(positions(before['pose']),positions(after['pose']))!=cap['object_delta_m']
            or cap['object_delta_m']>.002 or cap['object_rotation_rad']!=rotation_distance(before['pose'],after['pose'])
            or cap['object_rotation_rad']>.017453292519943295
            or rotation_distance(source['object_after']['pose'],after['pose'])>.017453292519943295
            or dist(positions(cap['hand_pose']),source['hand_end_m'])!=cap['from_transfer_hand_delta_m']
            or cap['from_transfer_hand_delta_m']>.001):
        raise ValueError('fresh stopped high-state evidence differs')
    return cap,q


def run(args,*,live_evidence=None):
    cap,q = capture_verified(args.capture) if live_evidence is None else live_evidence
    if not cap['verified']:
        raise ValueError('suffix requires verified stopped feedback')
    prior = read(args.timed_audit)
    if (prior['source_result_sha256']!=digest(args.timed/'result.json')
            or not prior['exact_c2_boundary_verified'] or prior['commands']
            or prior['parameters_sha256']!=digest(args.parameters)
            or read(args.capture/'live_closure_result.json')['parameters_sha256']!=digest(args.parameters)):
        raise ValueError('timed spline or parameter binding differs')
    raw_scene = read(args.capture/'loaded_suffix_scene.json')
    old_scene = deserialize_message((args.timed/'scene-1.cdr').read_bytes(),PlanningScene)
    fresh,scene_bytes = serialize(PlanningScene,raw_scene)
    static = lambda s: [o for o in s.world.collision_objects if o.id!='target_cube']
    if (fresh.robot_state.attached_collision_objects or static(fresh)!=static(old_scene)
            or fresh.allowed_collision_matrix!=old_scene.allowed_collision_matrix
            or fresh.link_padding!=old_scene.link_padding or fresh.link_scale!=old_scene.link_scale):
        raise ValueError('obstacle scene or collision policy differs from timed screen')
    out = args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected local experiment output')
    out.mkdir()
    (out/'scene-1.cdr').write_bytes(scene_bytes)
    physical = deepcopy(cap['object_after']['pose'])
    physical['position']['z'] -= BASE_Z_M
    results = {}
    for ident,source_key,mode in (('0','connection','transfer'),('13','descent','descent')):
        proof = prior[source_key][ident]
        spline = args.timed/f'{ident}-spline.cdr'
        if not proof['passed'] or proof['spline_sha256']!=digest(spline):
            raise ValueError('timed segment changed')
        trajectory = message_to_ordereddict(deserialize_message(spline.read_bytes(),JointTrajectory))
        req = deserialize_message((args.timed/f'{ident}.cdr').read_bytes(),Query.Request)
        hand = cap['hand_pose']
        set_payload_center(req.payload,hand,physical)
        js = req.start_state.joint_state
        for i,name in enumerate(js.name):
            js.position[i] = q[name]
        drift = None
        if mode=='transfer':
            drift = rebase_start(trajectory,[q[j] for j in ARM],1.)
        else:
            arm(req,prior['splice_position'])
        results[mode] = dict(rebased_joint_delta_rad=drift,
            **write_case(out,ident,bytes(serialize_message(req)),trajectory))
        line = checker(args.checker.resolve(),args.parameters.resolve(),out,[f'{ident} 1'],
                       f'--{mode}-spline',mode)
        parse(line,{ident:results[mode]})
        results[mode]['log_sha256'] = digest(out/f'{mode}.log')
        if mode=='descent':
            tool_goal = _pose(message_to_ordereddict(req.waypoints[0]))
            relative = _pose(message_to_ordereddict(req.payload.pose))
            projected = compose_pose(tool_goal,relative,'panda_link0').as_dict()
            err = dist(positions(projected),PLACE)
            bottom = projected['position']['z']-support_extent(projected,[.05,.05,.08])
            row = results[mode]
            witness = next((s.split() for s in line.splitlines() if s.startswith('DESCENT_FK ')),None)
            m,rad = (float(v) for v in witness[2:]) if witness else (None,None)
            row.update(projected_object=projected,placement_center_error_m=err,
                predicted_bottom_m=bottom,maximum_line_error_m=m,maximum_attitude_error_rad=rad,
                placement_projection_admitted=err<=.002 and bottom>=0.)
            row['passed'] = row['passed'] and m is not None and 0.<=m<=.001 and 0.<=rad<=.01
    atomic(out/'result.json',dict(policy='fresh_loaded_suffix_private_replay_v1',results=results,
        capture_sha256=digest(args.capture/'loaded_suffix_capture.json'),
        timed_audit_sha256=digest(args.timed_audit),scene_sha256=digest(out/'scene-1.cdr'),
        checker_sha256=digest(args.checker),commands=False,dispatch_authorized=False,qualification=False))
    print({phase:(row['passed'],row.get('reason'),row.get('predicted_bottom_m'))
           for phase,row in results.items()})
    return results


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('capture','timed','timed-audit','checker','parameters','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    run(parser.parse_args())
