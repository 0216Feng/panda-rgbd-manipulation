"""Check archived reverse descent requests and replay sampled FCL verdicts."""
import argparse
from math import ceil, dist
from pathlib import Path
import subprocess

from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message

from audit_loaded_descent import audit as audit_forward
from audit_overhead_reference import digest, read
from check_corrected_contact import lift_edges
from check_reverse_descent import PERTURBATIONS, STEPS, WRIST_SEEDS, YAW, summarize
from check_standoff import arm, hand_goal
from panda_manipulation.resumable_experiment import atomic


def inspect_endpoint(directory,binary,params):
    schedule,log = (directory/f'endpoint.{ext}' for ext in ('txt','log'))
    schedule.write_text('0 1\n')
    with log.open('x') as stream:
        subprocess.run([str(binary.resolve()),str(directory.resolve()),str(schedule.resolve()),
            '--ros-args','--params-file',str(params.resolve())],stdout=stream,
            stderr=subprocess.STDOUT,check=True,timeout=30)
    text = log.read_text()
    lines = [line.split() for line in text.splitlines() if line.startswith('ENDPOINT ')]
    if len(lines)!=1:
        raise ValueError('expected one exact endpoint witness')
    _,index,position,rotation,bounds,collision,*pairs = lines[0]
    if index!='0' or bounds!='1' or collision not in ('0','1') or (
            not 0.<=float(position)<=1e-5 or not 0.<=float(rotation)<=1e-5
            or bool(pairs)!=(collision=='1')):
        raise ValueError('invalid endpoint witness')
    return dict(collision=collision=='1',pairs=pairs,log_sha256=digest(directory/'endpoint.log'))


def audit(run,descent,transfer):
    original = audit_forward(descent,transfer)
    prior = next(row for row in original['rows'] if row['label']==f'upright_yaw_{YAW}')
    source = read(descent/f'descent_upright_yaw_{YAW}_request.json')
    goal = source['waypoints'][-1]
    report = read(run/'result.json')
    inputs = [(v,None) for v in PERTURBATIONS]+[(0.,v) for v in WRIST_SEEDS]
    if (report['policy']!='reverse_120mm_measured_descent_v2' or report['yaw_deg']!=YAW
            or report['commands'] or report['qualification'] or report['linked_to_measured_upper_state']
            or report['release_checked'] or report['source_request_sha256']!=prior['request_sha256']
            or report['source_reply_sha256']!=prior['reply_sha256']
            or report['full_scene_sha256']!=digest(descent/'route_replay_scene.json')
            or [(r['seed_joint3_offset_rad'],r['endpoint_fixed_wrist_rad']) for r in report['branches']]!=inputs):
        raise ValueError('reverse screen scope changed')
    rows = []
    for index,row in enumerate(report['branches']):
        directory = run/str(index)
        q = []
        schedule = []
        for step,sha in enumerate(row['request_hashes']):
            path = directory/f'{step}.cdr'
            req = deserialize_message(path.read_bytes(),Query.Request)
            pose = hand_goal(req)
            expected = [goal['position'][key]+(step*.001 if key=='z' else 0.) for key in 'xyz']
            if (digest(path)!=sha or req.mode!=0 or req.phase!='ATTACHED_DESCENT'
                    or req.source_phase!='READY_WORLD' or dist(pose[:3],expected)>1e-10
                    or pose[3:]!=[goal['orientation'][key] for key in 'xyzw']):
                raise ValueError('reverse waypoint or scope differs')
            q.append(arm(req).tolist())
            if step:
                delta = max(abs(a-b) for a,b in zip(q[-2],q[-1],strict=True))
                if dist(q[-2],q[-1])>.03:
                    raise ValueError('reverse joint jump exceeds limit')
                schedule.append((str(step-1),max(4,ceil(delta/.001))+1))
        if len(q)!=row['solved_states'] or len(q)>STEPS+1 or row['index']!=index:
            raise ValueError('reverse state count differs')
        if q and (q[0]!=row['endpoint_joints_rad'] or q[-1]!=row['upper_joints_rad']):
            raise ValueError('reverse endpoint does not replay')
        if q and row['endpoint_fixed_wrist_rad'] is not None and q[0][-1]!=row['endpoint_fixed_wrist_rad']:
            raise ValueError('fixed wrist endpoint changed')
        log = directory/'edges.log'
        expected_result = summarize(lift_edges(log.read_text(),schedule) if schedule else [])
        if (any(row[key]!=value for key,value in expected_result.items())
                or (digest(log) if schedule else None)!=row['edge_log_sha256']):
            raise ValueError('reverse FCL verdict does not replay')
        rows.append({key:value for key,value in row.items() if key!='request_hashes'})
    return dict(report,branches=rows,source_result_sha256=digest(run/'result.json'),
                geometry_passes=sum(row['passed'] for row in rows))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('run','descent','transfer','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    parser.add_argument('--checker',type=Path,required=True)
    parser.add_argument('--parameters',type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run,args.descent,args.transfer)
    if digest(args.checker)!=result['checker_sha256'] or digest(args.parameters)!=result['parameters_sha256']:
        raise ValueError('endpoint checker inputs differ from the branch screen')
    for row in result['branches']:
        if row['solved_states']:
            row['exact_endpoint'] = inspect_endpoint(args.run/str(row['index']),args.checker,args.parameters)
    atomic(args.output,result)
    print('geometry passes:',result['geometry_passes'])
