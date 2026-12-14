"""Screen the pick side of fixed-object-goal pitch candidates. No actions."""
import argparse
from copy import deepcopy
from math import dist
from pathlib import Path
import sys

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from audit_closure_sweep import grade
from check_corrected_contact import checker
from check_grasp_pitch import check_sections
from check_standoff import arm, checked_rows, digest, hand_goal, object_pose, read, save_request
from run import solve


def bilateral_but_blocked(row):
    return row.get('ik') is True and row.get('closure') is False and set(row.get('closure_reasons',()))=={
        'unexpected_contact_pair','unintended_collision'}


def run(args):
    base, out = args.endpoints, args.output.resolve()
    plan = read(base/'plan.json')
    survey = read(args.survey/'result.json')['pipeline_result']
    if (plan['policy'] != 'loaded_endpoint_fixed_goal_face_pitch_v1' or plan['total_solve_limit'] != 84
            or digest(args.survey/'result.json') != plan['capture_sha256']
            or digest(args.parameters) != plan['parameters_sha256']
            or not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve())):
        raise ValueError('pitch cohort, model or output scope differs')
    rows = read(base/'result.json')['eligible']
    hashes = read(base/'solver_rows.json')['collision_inputs_sha256']
    work = {}
    out.mkdir()
    for row in rows:
        key = row['id']
        scene = key.split('-')[0]
        for filename in (key+'.cdr', 'scene-'+scene+'.cdr'):
            src = base/filename
            if digest(src) != hashes[filename]:
                raise ValueError('endpoint input differs: '+filename)
            (out/filename).write_bytes(src.read_bytes())
        work[key] = int(scene)
    released = checked_rows(args.binary,args.parameters,out,list(work.items()),'released',True)
    target,place = (survey['shared_grasp_contract'][k] for k in ('target_center','place_center'))
    if target['frame_id']!='panda_link0' or target['orientation']!=place['orientation']:
        raise ValueError('pick/place translation requires matching base-frame orientation')
    center = lambda pose: [pose['position'][k] for k in 'xyz']
    families = {}
    for row in rows:
        key = row['id']
        release = released[key]
        if dist(release['center_m'],center(place))>1e-5:
            raise ValueError('released payload center differs from goal')
        if not release['collision'] and release['clearance_m']>=MIN_SUFFIX_CLEARANCE:
            families.setdefault((row['candidate'],row['added_hand_pitch_deg']),[]).append(key)

    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk
    params = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']
    fk = endpoint_fk.EndpointFk(params['robot_description'])
    if source_position_domains(params['robot_description'])!=plan['domains']:
        raise ValueError('stored joint limits differ from the bound robot model')
    low,high = [np.array(plan['domains'][k]) for k in ('lower_bounds','upper_bounds')]
    observations = []
    admitted_families=None
    if args.redundancy_after:
        prior=read(args.redundancy_after/'result.json')
        if (prior['source_sha256']!=digest(base/'result.json') or prior['released']!=released
                or prior['checker_sha256']!=digest(args.binary) or prior['parameters_sha256']!=digest(args.parameters)):
            raise ValueError('redundancy screen differs from original pick/place scope')
        admitted_families={(row['candidate'],row['added_hand_pitch_deg']) for row in prior['pick'] if bilateral_but_blocked(row)}
    for (identifier,pitch),keys in families.items():
        if admitted_families is not None and (identifier,pitch) not in admitted_families:continue
        key = keys[0]
        req = deserialize_message((out/(key+'.cdr')).read_bytes(),Query.Request)
        for axis in 'xyz':
            point = req.waypoints[0].position
            setattr(point,axis,getattr(point,axis)+target['position'][axis]-place['position'][axis])
        obj = object_pose(req).as_dict()
        if dist(center(obj),center(target))>1e-8 or rotation_distance(obj,target)>1e-7:
            raise ValueError('new hand waypoint moved the observed workpiece')
        face, = [f for f in survey['endpoint_survey_reports'] if f['candidate_id']==identifier]
        wrist_slots=range(1,10) if admitted_families is not None else (0,)
        for slot,w in ((s,k) for s in range(len(face['attempts'])) for k in wrist_slots):
            attempt=face['attempts'][slot]
            event = survey['private_prediction_events'][attempt['private_prediction_sequence']-1]
            raw = event['request']['start_state']['joint_state']
            seed = dict(zip(raw['name'],raw['position'],strict=True))
            q = np.array([seed['panda_joint'+str(i)] for i in range(1,8)])
            wrist=low[-1]+(high[-1]-low[-1])*w/10. if w else None
            answer = solve(fk,hand_goal(req),q,low,high,fixed_wrist=wrist)
            observation = dict(candidate=identifier,added_hand_pitch_deg=pitch,seed=slot,wrist_slot=w,release_ids=keys,
                               ik=answer['kinematic'])
            observations.append(observation)
            if not answer['kinematic']:continue
            folder = out/f'{work[key]}-{slot}-{w}'
            folder.mkdir()
            (folder/'scene-1.cdr').write_bytes((out/f'scene-{work[key]}.cdr').read_bytes())
            sample = deepcopy(req)
            arm(sample,answer['joints'])
            observation['request_sha256'] = save_request(folder,'0',sample)
            closure = grade(checker(args.binary,args.parameters.resolve(),folder,['0 1'],'--closure-sweep','closure'))
            observation.update(closure=closure['passed'],closure_reasons=closure['reasons'],
                               closure_log_sha256=digest(folder/'closure.log'))
            if closure['passed'] and not any(r.get('approach',{}).get('passed') and r.get('lift',{}).get('passed')
                                             and r['candidate']==identifier and r['added_hand_pitch_deg']==pitch for r in observations):
                for stage,proof in check_sections(sample,fk,low,high,folder,args.binary,args.parameters.resolve()).items():
                    observation[stage] = {k:v for k,v in proof.items() if k!='requests'}
    result=dict(released=released, pick=observations, source_sha256=digest(base/'result.json'),
                prior_pick_sha256=digest(args.redundancy_after/'result.json') if args.redundancy_after else None,
                parameters_sha256=digest(args.parameters),checker_sha256=digest(args.binary),fk_sha256=digest(Path(endpoint_fk.__file__)),
                physical_tasks=0, qualification=False)
    atomic(out/'result.json',result)
    print('Release-admitted families:',list(families))
    for row in observations:
        print(row['candidate'],row['added_hand_pitch_deg'],row['seed'],row['ik'],row.get('closure_reasons'),
              {s:row[s]['passed'] for s in ('approach','lift') if s in row})


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('endpoints','output','survey','parameters','binary','fk-build'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--redundancy-after',type=Path)
    run(parser.parse_args())
