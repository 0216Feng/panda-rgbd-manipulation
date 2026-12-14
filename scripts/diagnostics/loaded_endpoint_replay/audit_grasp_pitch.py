"""Regrade the pitch cohort from its sampled checker logs and bound requests."""
import argparse
from math import dist
from pathlib import Path

from rclpy.serialization import deserialize_message
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.geometry import Vector3, rotate_vector
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.resumable_experiment import atomic

from audit_closure_sweep import grade
from audit_overhead_reference import digest, read
from check_grasp_pitch import REDUCTIONS_DEG, sweep_outcome
from check_standoff import object_pose, spec


def read_edge_summary(folder,prefix,item):
    lines = [line.split() for line in (folder/f'{prefix}.log').read_text().splitlines()
             if line.startswith('EDGE ')] if item['checked_edges'] else []
    gap = min((float(line[6]) for line in lines if line[6]!='NA'),default=None)
    verdict = len(lines)==item['required_edges'] and all(
        line[3]=='0' and line[6]!='NA' and float(line[6])>=.005
        and 0<=float(line[4])<=1e-5 and 0<=float(line[5])<=1e-5 for line in lines)
    if (len(lines)!=item['checked_edges'] or gap!=item['minimum_world_clearance_m']
            or sum(int(line[3]) for line in lines)!=item['collision_samples']
            or verdict!=item['passed']
            or any(digest(folder/f'{name}.cdr')!=sha for name,sha in item['requests'].items())):
        raise ValueError('sampled edge summary does not replay')
    return {k:v for k,v in item.items() if k!='requests'}


def audit(run,source):
    data = read(run/'result.json')
    baseline = deserialize_message((source/'0.cdr').read_bytes(),Query.Request)
    box = object_pose(baseline)
    closing_axis = rotate_vector(Vector3(0.,1.,0.),spec(baseline.waypoints[0]).orientation)
    if (data['source_sha256']!=digest(source/'result.json') or data['physical_grasp']
            or data['commands'] or data['qualification']
            or tuple(r['reduction_deg'] for r in data['rows'])!=REDUCTIONS_DEG
            or data['sampled_geometry_candidates_deg']!=sweep_outcome(data['rows'])):
        raise ValueError('pitch scope or candidate summary differs')
    summaries = []
    for row in data['rows']:
        folder = run/str(row['reduction_deg'])
        if (row['ik']!=any(trial['passes'] for trial in row['ik_trials'])
                or (row['ik'] and not row['ik_trials'][-1]['passes'])
                or row['logs_sha256']!={file.name:digest(file) for file in sorted(folder.glob('*.log'))}):
            raise ValueError('pitch solve or log evidence differs')
        if row['ik']:
            path = folder/'0.cdr'
            req = deserialize_message(path.read_bytes(),Query.Request)
            actual = object_pose(req)
            axis = rotate_vector(Vector3(0.,1.,0.),spec(req.waypoints[0]).orientation)
            if (digest(path)!=row['grasp_request_sha256']
                    or dist(box.position.as_dict().values(),actual.position.as_dict().values())>1e-10
                    or rotation_distance(box.as_dict(),actual.as_dict())>1e-7
                    or dist(closing_axis.as_dict().values(),axis.as_dict().values())>1e-9
                    or grade((folder/'closure.log').read_text())!=row['closure']):
                raise ValueError('pitch altered target, closure axis or closure evidence')
        sections = {}
        for prefix,key in ((1,'approach'),(2,'lift')):
            if key not in row:
                continue
            sections[key] = read_edge_summary(folder,prefix,row[key])
        summaries.append(dict(tilt_deg=row['nominal_tilt_deg'],ik_trials=row['ik_trials'],ik=row['ik'],
                             closure_passed=row.get('closure',{}).get('passed'),**sections))
    return dict(policy=data['policy'],rows=summaries,
                sampled_geometry_candidates_deg=data['sampled_geometry_candidates_deg'],
                source_result_sha256=digest(run/'result.json'),commands=False,
                continuous_proof=False,physical_grasp=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run,args.source)
    atomic(args.output,result)
    print(result['sampled_geometry_candidates_deg'])
