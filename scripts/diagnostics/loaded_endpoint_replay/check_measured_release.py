"""Check opening and strict retreat around the verified descent endpoint."""
import argparse
from copy import deepcopy
from pathlib import Path
import sys

from moveit_msgs.msg import PlanningScene
import numpy as np
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from scipy.interpolate import CubicSpline
import yaml

from audit_live_descent import audit as audit_descent
from audit_overhead_reference import digest, read
from check_bounded_connection import parse
from check_corrected_contact import checker
from check_grasp_pitch import assign_pose
from check_placement_grid import reverse_branch
from check_standoff import arm, save_request
from check_timed_splice import sample_path, write_case
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import PoseSpec, Vector3, euler_from_quaternion, quaternion_from_euler
from panda_manipulation.ik_consistency import ARM, source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_hand_execution import JOINTS
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from replay_loaded_descent import BASE_Z_M, support_extent


OPEN = .035
STEPS = 20
RETREAT_TIMES_S = (6,9,12)


def object_models(pose):
    current = deepcopy(pose)
    current['position']['z'] -= BASE_Z_M
    dropped = deepcopy(current)
    dropped['position']['z'] = support_extent(current,[.05,.05,.08])
    upright = deepcopy(dropped)
    _,_,yaw = euler_from_quaternion(_pose(current).orientation)
    upright['orientation'] = quaternion_from_euler(0.,0.,yaw).as_dict()
    upright['position']['z'] = .04
    return {'held':current,'tilted_on_table':dropped,'upright_on_table':upright}


def read_open(text,ids):
    rows = {}
    for line in text.splitlines():
        if not line.startswith('OPEN '):
            continue
        _,index,unexpected,strict,*pairs = line.split()
        if (index in rows or unexpected not in ('0','1') or strict not in ('0','1')
                or bool(pairs)!=(strict=='1') or unexpected=='1' and strict=='0'):
            raise ValueError('invalid opening witness')
        rows[index] = dict(unexpected_collision=unexpected=='1',strict_collision=strict=='1',pairs=pairs)
    if list(rows)!=ids:
        raise ValueError('opening sample inventory differs')
    return rows


def templates(run):
    endpoint = read(run/'gazebo_descent_result.json')
    req = deserialize_message((run/'live_descent_check/0.cdr').read_bytes(),Query.Request)
    req.phase = 'RELEASED_CLEARANCE'
    req.payload.header.frame_id = 'panda_link0'
    req.payload.pose.orientation.w = 1.
    hand = _pose(endpoint['hand_pose'])
    assign_pose(req.waypoints[0],hand)
    arm(req,endpoint['joints_rad'])
    fingers = [req.start_state.joint_state.name.index(name) for name in JOINTS]
    # Descent retained this closed-hand command; final independent finger positions were not captured.
    start = [req.start_state.joint_state.position[i] for i in fingers]
    if not all(.020<=x<=.028 for x in start):
        raise ValueError('unexpected pre-descent finger position')
    for name,model in object_models(endpoint['object']['pose']).items():
        req_case = deepcopy(req)
        assign_pose(req_case.payload.pose,_pose(model))
        assign_pose(req_case.payload.primitive_poses[0],
                    PoseSpec('target_cube',Vector3(0.,0.,0.),quaternion_from_euler(0.,0.,0.)))
        yield name,req_case,fingers,start,model


def retreat_cases(branch):
    positions = [arm(deserialize_message((branch/f'{i}.cdr').read_bytes(),Query.Request)).tolist()
                 for i in range(121)]
    ids = list(range(0,121,6))
    curve = CubicSpline(np.asarray(ids)/120.,[positions[i] for i in ids])
    return {str(i):sample_path(curve,t,t/3,1.,ARM,positions[0],positions[-1])
            for i,t in enumerate(RETREAT_TIMES_S)}


def run(args):
    upstream = audit_descent(args)
    if upstream!=read(args.descent_audit):
        raise ValueError('current source descent does not reproduce its published audit')
    if upstream['status']!='descent_verified' or upstream['release_verified']:
        raise ValueError('expected a stopped descent with no release')
    if digest(args.parameters)!=read(args.run/'live_closure_result.json')['parameters_sha256']:
        raise ValueError('release model parameters differ from live descent')
    scene_file = args.run/'live_descent_check/scene-1.cdr'
    scene = scene_file.read_bytes()
    if deserialize_message(scene,PlanningScene).robot_state.attached_collision_objects:
        raise ValueError('archived scene is not detached')
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk

    urdf = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    limits = source_position_domains(urdf)
    low,high = (np.asarray(limits[k]) for k in ('lower_bounds','upper_bounds'))
    fk = endpoint_fk.EndpointFk(urdf)
    out = args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected local release screen output')
    out.mkdir()
    (out/'scene-1.cdr').write_bytes(scene)
    models = {}
    for i,(name,req,fingers,start,model) in enumerate(templates(args.run)):
        ids,hashes = [],{}
        for step in range(STEPS+1):
            index = str(i*100+step)
            ids.append(index)
            for j,value in zip(fingers,start,strict=True):
                req.start_state.joint_state.position[j] = value+(OPEN-value)*step/STEPS
            hashes[index] = save_request(out,index,req)
        log = checker(args.checker.resolve(),args.parameters.resolve(),out,
                      [f'{index} 1' for index in ids],'--release-state',f'open_{name}')
        observed = read_open(log,ids)
        unexpected = sum(v['unexpected_collision'] for v in observed.values())
        final_clear = not observed[ids[-1]]['strict_collision']
        retreat = None
        if not unexpected and final_clear:
            retreat = reverse_branch(out,ids[-1],scene,fk,low,high,args.checker.resolve(),
                                     args.parameters.resolve(),edge_mode='--release-edges')
        admitted = bool(retreat and retreat['passed'] and retreat['minimum_sampled_clearance_m']>=MIN_SUFFIX_CLEARANCE)
        timings = {}
        timing_log = None
        if admitted:
            branch = out/f'branch-{ids[-1]}'
            folder = out/f'timed-{name}'
            folder.mkdir()
            (folder/'scene-1.cdr').write_bytes(scene)
            for index,path in retreat_cases(branch).items():
                timings[index] = write_case(folder,index,(branch/'0.cdr').read_bytes(),path)
            text = checker(args.checker.resolve(),args.parameters.resolve(),folder,
                           [f'{index} 1' for index in timings],'--release-spline','retreat')
            parse(text,timings)
            timing_log = digest(folder/'retreat.log')
            for row in timings.values():
                row['retreat_clearance_passed'] = (row['passed']
                    and row['sampled_clearance_m']>=MIN_SUFFIX_CLEARANCE)
        models[name] = dict(object_pose=model,opening_samples=len(ids),unexpected_samples=unexpected,
            strict_contact_samples=sum(v['strict_collision'] for v in observed.values()),final_clear=final_clear,
            opening_log_sha256=digest(out/f'open_{name}.log'),opening_request_sha256=hashes,
            retreat=retreat,retreat_admitted=admitted,retreat_timing=timings,timing_log_sha256=timing_log)
    atomic(out/'result.json',dict(policy='measured_release_geometry_v2',models=models,
        descent_audit_sha256=digest(args.descent_audit),descent_result_sha256=digest(args.run/'gazebo_descent_result.json'),
        scene_sha256=digest(out/'scene-1.cdr'),checker_sha256=digest(args.checker),
        parameters_sha256=digest(args.parameters),opening_goal_m=OPEN,measured_fingers_at_release=False,
        path_clearance_floor_m=MIN_SUFFIX_CLEARANCE,commands=False,physical_release_verified=False,
        qualification=False))
    print({name:(r['unexpected_samples'],r['final_clear'],r['retreat_admitted']) for name,r in models.items()})


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','timed','timed-audit','fk-build','parameters','checker','descent-audit','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    run(args)
