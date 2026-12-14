"""Screen elbow branches backwards from the unchanged upright placement pose."""
import argparse
from math import ceil, dist
from pathlib import Path
import sys

from moveit_msgs.msg import PlanningScene
import numpy as np
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
import yaml

from audit_loaded_descent import audit
from audit_overhead_reference import digest, read
from check_corrected_contact import checker, lift_edges
from check_standoff import arm, hand_goal, save_request
from panda_manipulation.ik_consistency import ARM, source_position_domains
from panda_manipulation.resumable_experiment import atomic
from run import serialize, solve


YAW = -90
STEPS = 120
PERTURBATIONS = (0., -.35, .35, -.7, .7, -1.05, 1.05)
WRIST_SEEDS = (-1.5,-1.,-.5,0.,.5,1.,1.5,2.)


def summarize(edges):
    return dict(checked_edges=len(edges),samples=sum(row['samples'] for row in edges),
                colliding_samples=sum(row['collision_samples'] for row in edges),
                minimum_sampled_clearance_m=min((row['clearance_m'] for row in edges
                    if row['clearance_m'] is not None),default=None),
                first_colliding_edge=next((row['key'] for row in edges if row['collision_samples']),None),
                passed=len(edges)==STEPS and all(row['collision_samples']==0
                    and row['position_error_m']<=1e-5 and row['rotation_error_rad']<=1e-5 for row in edges))


def run(args):
    prior = audit(args.descent,args.transfer)
    row = next(r for r in prior['rows'] if r['label']==f'upright_yaw_{YAW}')
    binary = args.checker.resolve()
    out = args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected a local run output')
    if digest(args.parameters)!=read(args.transfer/'live_closure_result.json')['parameters_sha256']:
        raise ValueError('robot parameters differ from physical closure')
    raw = read(args.descent/f'descent_upright_yaw_{YAW}_request.json')
    reply = read(args.descent/f'descent_upright_yaw_{YAW}_reply.json')
    positions = dict(zip(reply['first_collision_joint_names'],reply['first_collision_joint_positions'],strict=True))
    anchor = np.array([positions[key] for key in ARM])
    raw.update(mode=0,waypoints=[raw['waypoints'][-1]],measure_palm_goal_clearance=False)
    _,base_request = serialize(Query.Request,raw)
    full_scene = read(args.descent/'route_replay_scene.json')
    scope = reply['source_scope']
    fields = ('robot_model_name','allowed_collision_matrix')
    targets = [obj for obj in full_scene['world']['collision_objects'] if obj['id']=='target_cube']
    if (any(full_scene[key]!=scope[key] for key in fields)
            or targets!=scope['world']['collision_objects']
            or full_scene['robot_state']['attached_collision_objects']):
        raise ValueError('full scene differs from prediction ownership scope')
    _,scene = serialize(PlanningScene,full_scene)
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk

    urdf = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk = endpoint_fk.EndpointFk(urdf)
    limits = source_position_domains(urdf)
    low,high = (np.asarray(limits[k]) for k in ('lower_bounds','upper_bounds'))
    out.mkdir()
    results = []
    for i,(offset,wrist) in enumerate([(v,None) for v in PERTURBATIONS]+[(0.,v) for v in WRIST_SEEDS]):
        directory = out/str(i)
        directory.mkdir()
        (directory/'scene-1.cdr').write_bytes(scene)
        req = deserialize_message(base_request,Query.Request)
        requested = anchor.copy()
        requested[2] += offset
        seed = np.clip(requested,low,high)
        origin = req.waypoints[0].position.z
        edges,schedule,requests = [],[],[]
        first = None
        for step in range(STEPS+1):
            req.waypoints[0].position.z = origin+step*.001
            candidate = solve(fk,hand_goal(req),seed,low,high,fixed_wrist=wrist if not step else None)
            if not candidate['kinematic'] or (step and dist(candidate['joints'],seed)>.03):
                break
            following = np.asarray(candidate['joints'])
            if step:
                count = max(4,ceil(max(abs(following-seed))/.001))+1
                edges.append((str(step-1),count))
                schedule.append(f'{step-1} 1 {step}')
            else:
                first = candidate['joints']
            seed = following
            arm(req,seed)
            requests.append(save_request(directory,str(step),req))
        checks = lift_edges(checker(binary,args.parameters.resolve(),directory,schedule,'--edges','edges'),
                           edges) if schedule else []
        results.append(dict(index=i,seed_joint3_offset_rad=offset,endpoint_fixed_wrist_rad=wrist,
            endpoint_joints_rad=first,
            upper_joints_rad=seed.tolist() if requests else None, solved_states=len(requests),
            request_hashes=requests, edge_log_sha256=digest(directory/'edges.log') if checks else None,
            **summarize(checks)))
    atomic(out/'result.json',dict(policy='reverse_120mm_measured_descent_v2',yaw_deg=YAW,
        source_request_sha256=row['request_sha256'],source_reply_sha256=row['reply_sha256'],
        checker_sha256=digest(binary),parameters_sha256=digest(args.parameters),
        full_scene_sha256=digest(args.descent/'route_replay_scene.json'),
        fk_sha256=digest(Path(endpoint_fk.__file__)),branches=results,commands=False,
        linked_to_measured_upper_state=False,release_checked=False,qualification=False))
    for result in results:
        print({k:v for k,v in result.items() if k!='request_hashes'})


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('descent','transfer','parameters','checker','fk-build','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    run(parser.parse_args())
