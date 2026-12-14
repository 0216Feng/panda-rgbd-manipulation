"""Check corrected dual-finger contact and a 30 mm attached lift without motion."""
import argparse
from copy import deepcopy
from math import ceil, dist, isfinite
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query

from audit_corrected_plan import audit
from audit_overhead_reference import digest, read
from check_grasp_contact import CONTACTS
from check_standoff import arm, hand_goal, object_pose, save_request
from panda_manipulation.ik_consistency import ARM, source_position_domains
from panda_manipulation.resumable_experiment import atomic
from run import octets, solve


def parse_contacts(text):
    rows = []
    for line in text.splitlines():
        if line.startswith('GRASP '):
            _,name,opening,pos,rot,unintended,*pairs = line.split()
            if (name!='0' or unintended not in ('0','1')
                    or not all(0<=float(x)<=1e-5 for x in (pos,rot))):
                raise ValueError('invalid corrected contact record')
            rows.append(dict(opening_m=float(opening),position_error_m=float(pos),
                             rotation_error_rad=float(rot),unintended=unintended=='1',pairs=sorted(pairs)))
    if [row['opening_m'] for row in rows]!=[.035,.024]:
        raise ValueError('incomplete corrected contact coverage')
    return rows


def contact_passed(rows):
    return (not any(row['unintended'] for row in rows) and not rows[0]['pairs']
            and {frozenset(pair.split('/')) for pair in rows[1]['pairs']}==CONTACTS)


def checker(binary,params,out,schedule,mode,stem,*,timeout=90):
    from panda_manipulation.model_check_session import bound_checker
    binary=bound_checker(binary,params)
    listing = out/f'{stem}.txt'
    log = out/f'{stem}.log'
    listing.write_text('\n'.join(schedule)+'\n')
    if hasattr(binary,'check'):binary.check(params,out,listing,log,mode,timeout)
    else:
        with log.open('x') as stream:
            subprocess.run([str(binary),str(out),str(listing),*([mode] if mode else []),
                            '--ros-args','--params-file',str(params)],
                           stdout=stream,stderr=subprocess.STDOUT,check=True,timeout=timeout)
    return log.read_text()


def lift_edges(text,expected):
    rows = []
    for line in text.splitlines():
        if not line.startswith('EDGE '):
            continue
        _,key,count,hits,pos,rot,gap,body,obj = line.split()
        pos,rot = float(pos),float(rot)
        gap = None if gap=='NA' else float(gap)
        if (len(rows)>=len(expected) or (key,int(count))!=expected[len(rows)]
                or not 0<=int(hits)<=int(count) or any(not isfinite(x) or x<0 for x in (pos,rot))
                or (gap is None)!=(int(hits)==int(count)) or gap is not None and not isfinite(gap)):
            raise ValueError('invalid corrected lift edge evidence')
        rows.append(dict(key=key,samples=int(count),collision_samples=int(hits),position_error_m=pos,
                         rotation_error_rad=rot,clearance_m=gap,closest_pair=[body,obj]))
    if len(rows)!=len(expected):
        raise ValueError('incomplete corrected lift edge evidence')
    return rows


def run(source,old_motion,build,parameters,out):
    out = out.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected new local output')
    verified = audit(source)
    if verified!=read(source/'independent_audit.json'):
        raise ValueError('corrected scene audit differs')
    plan = read(old_motion/'plan.json')
    path = old_motion/'2-1-1-0-1-0.cdr'
    original = read(old_motion/'result.json')['paths']['2-1-1-0']['sections']['1'][0]
    if (digest(parameters)!=plan['parameters_sha256'] or digest(path)!=original['request_sha256']
            or not original['admitted'] or original['collision']):
        raise ValueError('original lift input or robot description differs')
    request = deserialize_message(path.read_bytes(),Query.Request)
    original_center = object_pose(request)
    receipt = verified['result']
    geometry = read(source/'corrected_reference.json')
    set_message_fields(request.waypoints[0],receipt['expected_endpoint'])
    corrected = object_pose(request)
    delta = [b-a for a,b in zip(original_center.position.as_dict().values(),
                               corrected.position.as_dict().values(),strict=True)]
    if dist(delta,geometry['position_correction_m'])>1e-8 or (
            dist(list(corrected.position.as_dict().values()),geometry['candidate_center_m'])>1e-8):
        raise ValueError('corrected request does not reconstruct the new target box')
    compiled = build.resolve()
    binary = compiled/'check_loaded_endpoint'
    sys.path.insert(0,str(compiled))
    import endpoint_fk
    urdf = yaml.safe_load(parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk = endpoint_fk.EndpointFk(urdf)
    limits = source_position_domains(urdf)
    low,high = (np.asarray(limits[name]) for name in ('lower_bounds','upper_bounds'))
    retimed = read(source/'corrected_approach_retime.json')['trajectory']['joint_trajectory']
    final = dict(zip(retimed['joint_names'],retimed['points'][-1]['positions'],strict=True))
    arm(request,[final[j] for j in ARM])
    fixed = deepcopy(request)
    fixed.phase = 'ATTACHED_DESCENT'
    scene = PlanningScene()
    set_message_fields(scene,octets(read(source/'corrected_scene.json')))
    out.mkdir()
    (out/'scene-1.cdr').write_bytes(bytes(serialize_message(scene)))
    states = {'0':save_request(out,'0',fixed)}
    contacts = parse_contacts(checker(binary,parameters.resolve(),out,['0 1'],'--grasp-contact','contact'))
    passed = contact_passed(contacts)
    states_checked,edges,solver_rows = [],[],[]
    if passed:
        request.phase = 'ATTACHED_LIFT'
        seed = arm(request)
        origin = request.waypoints[0].position.z
        expected, schedule = [],[]
        for i in range(31):
            request.waypoints[0].position.z = origin+i*.001
            if i:
                solution = solve(fk,hand_goal(request),seed,low,high)
                step = dist(seed,solution['joints'])
                solver_rows.append(dict(step_m=i*.001,joint_step_rad=step,kinematic=solution['kinematic']))
                if not solution['kinematic'] or step>.03:
                    break
                delta_q = max(abs(a-b) for a,b in zip(seed,solution['joints'],strict=True))
                expected.append((f'1-{i-1}',max(4,ceil(delta_q/.001))+1))
                schedule.append(f'1-{i-1} 1 1-{i}')
                seed = np.asarray(solution['joints'])
                arm(request,seed)
            states[f'1-{i}'] = save_request(out,f'1-{i}',request)
            states_checked.append((f'1-{i}',1))
        if schedule:
            edges = lift_edges(checker(binary,parameters.resolve(),out,schedule,'--grasp-edges','lift'),expected)
    min_clearance = min((row['clearance_m'] for row in edges if row['clearance_m'] is not None),default=None)
    lift_passed = len(edges)==30 and all(
        row['collision_samples']==0 and row['clearance_m'] is not None and row['clearance_m']>=.005
        and row['position_error_m']<=1e-5 and row['rotation_error_rad']<=1e-5 for row in edges)
    result = dict(policy='corrected_contact_and_probe_lift_v1',contacts=contacts,contact_passed=passed,
        lift_passed=lift_passed,lift_min_clearance_m=min_clearance,
        lift_max_position_error_m=max((r['position_error_m'] for r in edges),default=None),
        lift_max_rotation_error_rad=max((r['rotation_error_rad'] for r in edges),default=None),
        lift_edges=edges,lift_samples=sum(row['samples'] for row in edges), solver_rows=solver_rows,
        input_sha256=dict(plan_audit=digest(source/'independent_audit.json'),old_attached_request=digest(path),
            corrected_scene=digest(source/'corrected_scene.json'),parameters=digest(parameters),checker=digest(binary)),
        requests_sha256=states,scene_cdr_sha256=digest(out/'scene-1.cdr'),
        logs_sha256={file.name:digest(file) for file in sorted(out.glob('*.log'))},
        commands=False,qualification=False,continuous_proof=False,physical_grasp=False)
    atomic(out/'result.json',result)
    print({k:result[k] for k in ('contacts','contact_passed','lift_passed','lift_samples',
                                'lift_min_clearance_m','lift_max_position_error_m','lift_max_rotation_error_rad')})


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('source','old-motion','build','parameters','out'):
        parser.add_argument('--'+key,type=Path,required=True)
    run(**vars(parser.parse_args()))
