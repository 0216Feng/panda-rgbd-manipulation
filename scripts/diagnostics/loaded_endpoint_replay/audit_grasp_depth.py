"""Verify that each grasp changed only the declared translation axis."""
import argparse
from math import dist
from pathlib import Path

from rclpy.serialization import deserialize_message
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query

from audit_closure_sweep import grade
from audit_grasp_pitch import read_edge_summary
from audit_overhead_reference import digest, read
from check_grasp_depth import OFFSETS_MM, POLICIES, WORLD_Y_OFFSETS_MM, source_hand, translated_hand
from check_standoff import object_pose, spec


def read_request(path):
    return deserialize_message(path.read_bytes(),Query.Request)


def audit(run,source):
    report = read(run/'result.json')
    original = read_request(source/'0.cdr')
    box = object_pose(original)
    baseline = source_hand(original)
    axis = next((axis for axis,value in POLICIES.items() if report['policy']==value),None)
    offsets = OFFSETS_MM if axis == 'depth' else WORLD_Y_OFFSETS_MM
    if (report['source_sha256']!=digest(source/'result.json') or report['commands']
            or report['physical_grasp'] or report['qualification'] or axis is None
            or tuple(row['offset_mm'] for row in report['rows'])!=offsets):
        raise ValueError('depth screen scope differs')
    rows = []
    for index,row in enumerate(report['rows']):
        folder = run/str(index)
        if (digest(folder/'scene-1.cdr')!=digest(source/'scene-1.cdr')
                or row['logs_sha256']!={p.name:digest(p) for p in sorted(folder.glob('*.log'))}):
            raise ValueError('scene or logs differ')
        if row['ik']:
            path = folder/'0.cdr'
            request = read_request(path)
            hand,actual = spec(request.waypoints[0]),object_pose(request)
            expected = translated_hand(baseline,row['offset_mm'],axis)
            if (digest(path)!=row['grasp_request_sha256']
                    or dist(hand.position.as_dict().values(),expected.position.as_dict().values())>1e-10
                    or rotation_distance(hand.as_dict(),baseline.as_dict())>1e-7
                    or dist(actual.position.as_dict().values(),box.position.as_dict().values())>1e-10
                    or rotation_distance(actual.as_dict(),box.as_dict())>1e-7
                    or grade((folder/'closure.log').read_text())!=row['closure']):
                raise ValueError('depth request or closure evidence does not replay')
        sections = {key:read_edge_summary(folder,prefix,row[key])
                    for prefix,key in ((1,'approach'),(2,'lift')) if key in row}
        rows.append(dict(offset_mm=row['offset_mm'],ik=row['ik'],
                         closure_passed=row.get('closure',{}).get('passed'),**sections))
    return dict(policy=report['policy'],rows=rows,
                sampled_candidates_mm=[r['offset_mm'] for r in rows
                    if r.get('approach',{}).get('passed') and r.get('lift',{}).get('passed')],
                result_sha256=digest(run/'result.json'),commands=False,qualification=False,physical_grasp=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','source','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run,args.source)
    atomic(args.output,result)
    print(result['sampled_candidates_mm'])
