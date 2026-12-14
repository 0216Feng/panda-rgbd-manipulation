"""Screen pitch about the closing axis with a fixed upright target."""
import argparse
from copy import deepcopy
from math import ceil, cos, dist, radians, sin
from pathlib import Path
import sys

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.geometry import (PoseSpec, Quaternion, Vector3, compose_pose,
                                         quaternion_multiply, relative_pose, rotate_vector)
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query

from audit_closure_sweep import grade
from audit_overhead_reference import digest, read
from check_corrected_contact import checker, lift_edges
from check_standoff import arm, hand_goal, object_pose, save_request, spec
from panda_manipulation.attachment_calibration import rotation_distance
from run import solve


def pitched_hand(original, box, reduction_deg):
    half = radians(reduction_deg)/2.
    rotation = quaternion_multiply(original.orientation,Quaternion(0.,sin(half),0.,cos(half)))
    lever = relative_pose(original,box,'panda_hand').position
    offset = rotate_vector(lever,rotation)
    return PoseSpec(original.frame_id,Vector3(box.position.x-offset.x,box.position.y-offset.y,
                                             box.position.z-offset.z),rotation)


def assign_pose(message, pose):
    data = pose.as_dict()
    set_message_fields(message,{k:data[k] for k in ('position','orientation')})


def set_hand_preserving_box(req, hand, box):
    assign_pose(req.waypoints[0],hand)
    assign_pose(req.payload.pose,relative_pose(hand,box,'panda_hand'))
    assign_pose(req.payload.primitive_poses[0],PoseSpec(
        'target_cube',Vector3(0.,0.,0.),Quaternion(0.,0.,0.,1.)))
    req.start_state.attached_collision_objects[0].object = deepcopy(req.payload)
    actual = object_pose(req)
    if (dist(actual.position.as_dict().values(),box.position.as_dict().values())>1e-10
            or rotation_distance(actual.as_dict(),box.as_dict())>1e-7):
        raise ValueError('grasp variation changed the target pose')


def set_pitch(req, degrees):
    box = object_pose(req)
    set_hand_preserving_box(req,pitched_hand(spec(req.waypoints[0]),box,degrees),box)


def sampled_section(req, fk, low, high, vector, count, prefix, folder, binary, parameters,*,solver=solve,edge_mode='--grasp-edges'):
    seed = arm(req)
    origin = hand_goal(req)[:3]
    requests, expected, schedule = {}, [], []
    initial=seed.copy();joint_length=0.
    refusal=None
    for step in range(count+1):
        p = req.waypoints[0].position
        for axis,start,delta in zip('xyz',origin,vector,strict=True):
            setattr(p,axis,start+delta*step*.001)
        if step:
            candidate = solver(fk,hand_goal(req),seed,low,high)
            if not candidate['kinematic'] or dist(candidate['joints'],seed)>.03:
                refusal=dict(step=step,kinematic=candidate['kinematic'],joint_distance_rad=dist(candidate['joints'],seed),
                             position_error_m=candidate['pos_m'],rotation_error_rad=candidate['rot_rad'])
                break
            delta = max(abs(a-b) for a,b in zip(candidate['joints'],seed,strict=True))
            expected.append((f'{prefix}-{step-1}',max(4,ceil(delta/.001))+1))
            schedule.append(f'{prefix}-{step-1} 1 {prefix}-{step}')
            joint_length+=dist(candidate['joints'],seed)
            seed = np.asarray(candidate['joints'])
            arm(req,seed)
        key = f'{prefix}-{step}'
        requests[key] = save_request(folder,key,req)
    text = checker(binary,parameters,folder,schedule,edge_mode,str(prefix)) if schedule else ''
    edges = lift_edges(text,expected)
    clearance = min((row['clearance_m'] for row in edges if row['clearance_m'] is not None),default=None)
    return dict(required_edges=count,checked_edges=len(edges),**({'ik_refusal':refusal} if refusal and solver is not solve else {}),
                sampled_joint_length_rad=joint_length,sampled_endpoint_chord_rad=dist(initial,seed),
                collision_samples=sum(e['collision_samples'] for e in edges),
                minimum_world_clearance_m=clearance,requests=requests,
                minimum_clearance_pair=next((e['closest_pair'] for e in edges if e['clearance_m']==clearance),None),
                passed=len(edges)==count and all(
                    e['collision_samples']==0 and e['clearance_m'] is not None and e['clearance_m']>=.005
                    and e['position_error_m']<=1e-5 and e['rotation_error_rad']<=1e-5 for e in edges))


def sweep_outcome(rows):
    return [r['nominal_tilt_deg'] for r in rows
            if r.get('approach',{}).get('passed') and r.get('lift',{}).get('passed')]


def check_sections(req,fk,low,high,folder,binary,parameters,*,lift_mm=30,solver=solve,vertical_checker=None,bisector=False):
    opening = deepcopy(req)
    opening.phase = 'READY_WORLD'
    opening.start_state.attached_collision_objects.clear()
    js = opening.start_state.joint_state
    for name in ('panda_finger_joint1','panda_finger_joint2'):
        js.position[js.name.index(name)] = .04 if vertical_checker else .035
    direction = Vector3(0.,0.,1.) if vertical_checker else rotate_vector(Vector3(0.,0.,-1.),spec(req.waypoints[0]).orientation)
    if bisector:
        if not vertical_checker:raise ValueError('bisector requires a checked 40 mm open transit')
        back=rotate_vector(Vector3(0.,0.,-1.),spec(req.waypoints[0]).orientation)
        v=np.array([back.x,back.y,1.+back.z])
        if np.linalg.norm(v)<1e-6:raise ValueError('undefined bisector approach')
        direction=Vector3(*(v/np.linalg.norm(v)))
    approach = sampled_section(opening,fk,low,high,(direction.x,direction.y,direction.z),
                               80,1,folder,vertical_checker or binary,parameters,solver=solver,
                               edge_mode='--bisector-open-edges' if bisector else '--vertical-open-edges' if vertical_checker else '--grasp-edges')
    lifted = deepcopy(req)
    lifted.phase = 'ATTACHED_LIFT'
    lift = sampled_section(lifted,fk,low,high,(0.,0.,1.),lift_mm,2,folder,binary,parameters,solver=solver)
    return dict(approach=approach,lift=lift)


REDUCTIONS_DEG = (0,5,7.5,10,20)


def run(args):
    source,out = args.source,args.output.resolve()
    prior = read(source/'result.json')
    if (not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve())
            or not prior['contact_passed'] or not prior['lift_passed'] or prior['commands']
            or digest(source/'0.cdr')!=prior['requests_sha256']['0']
            or digest(source/'scene-1.cdr')!=prior['scene_cdr_sha256']
            or digest(args.parameters)!=prior['input_sha256']['parameters']):
        raise ValueError('expected checked corrected-contact evidence')
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk
    urdf = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk = endpoint_fk.EndpointFk(urdf)
    limits = source_position_domains(urdf)
    low,high = (np.asarray(limits[name]) for name in ('lower_bounds','upper_bounds'))
    original = deserialize_message((source/'0.cdr').read_bytes(),Query.Request)
    out.mkdir()
    rows = []
    seeds = [('original',arm(original))]
    # Try the already feasible 10-degree reduction first as a second seed.
    for reduction in (0,10,5,7.5,20):
        folder = out/str(reduction)
        folder.mkdir()
        (folder/'scene-1.cdr').write_bytes((source/'scene-1.cdr').read_bytes())
        req = deepcopy(original)
        if reduction:
            set_pitch(req,reduction)
        trials = []
        answer = None
        for label,seed in seeds:
            candidate = solve(fk,hand_goal(req),seed,low,high)
            trials.append(dict(seed=label,passes=candidate['kinematic'],
                               position_error_m=candidate['pos_m'],rotation_error_rad=candidate['rot_rad']))
            if candidate['kinematic']:
                answer = candidate
                break
        row = dict(reduction_deg=reduction,nominal_tilt_deg=20-reduction,ik=answer is not None,
                   ik_trials=trials,commands=False)
        rows.append(row)
        if answer is None:
            continue
        arm(req,answer['joints'])
        if reduction==10:
            seeds.append(('10_degree_tilt',arm(req)))
        row['grasp_request_sha256'] = save_request(folder,'0',req)
        row['closure'] = grade(checker(args.binary,args.parameters.resolve(),folder,['0 1'],
                                       '--closure-sweep','closure'))
        if not row['closure']['passed']:
            continue
        row.update(check_sections(req,fk,low,high,folder,args.binary,args.parameters.resolve()))
    rows.sort(key=lambda row:row['reduction_deg'])
    if tuple(row['reduction_deg'] for row in rows)!=REDUCTIONS_DEG:
        raise ValueError('incomplete pitch cohort')
    for row in rows:
        folder = out/str(row['reduction_deg'])
        row['logs_sha256'] = {file.name:digest(file) for file in sorted(folder.glob('*.log'))}
    atomic(out/'result.json',dict(policy='isolated_grasp_pitch_geometry_v1',rows=rows,
        sampled_geometry_candidates_deg=sweep_outcome(rows),
        source_sha256=digest(source/'result.json'),checker_sha256=digest(args.binary),
        parameters_sha256=digest(args.parameters),commands=False,qualification=False,physical_grasp=False))
    for row in rows:
        print(row['reduction_deg'],row['ik'],row.get('closure',{}).get('passed'),
              [(k,row.get(k,{}).get('passed'),row.get(k,{}).get('minimum_world_clearance_m'))
               for k in ('approach','lift')])


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('source','output','binary','parameters','fk-build'):
        parser.add_argument('--'+name,type=Path,required=True)
    run(parser.parse_args())
