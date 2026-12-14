"""Independently replay the fixed measured placement search and rank valid continuations."""
import argparse
from itertools import product
from pathlib import Path

from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message

from audit_overhead_reference import digest, read
from audit_placement_grid import check_reverse
from check_measured_placement import WRIST_OFFSETS, YAW, inputs
from check_placement_grid import endpoints
from check_standoff import arm
from panda_manipulation.resumable_experiment import atomic
from run import serialize


def audit(run,descent,transfer,nominal):
    req,seeds,source_hash = inputs(descent,transfer,nominal)
    report = read(run/'result.json')
    scene,_ = serialize(PlanningScene,read(descent/'route_replay_scene.json'))
    scene_file = run/'scene-1.cdr'
    log = run/'endpoints.log'
    if (report['policy']!='measured_minus135_placement_v1' or report['yaw_deg']!=YAW
            or report['commands'] or report['qualification']
            or report['nominal_audit_sha256']!=digest(nominal)
            or report['measured_request_sha256']!=source_hash
            or report['parameters_sha256']!=read(transfer/'live_closure_result.json')['parameters_sha256']
            or report['scene_sha256']!=digest(scene_file)
            or deserialize_message(scene_file.read_bytes(),PlanningScene)!=scene
            or report['endpoint_log_sha256']!=digest(log)):
        raise ValueError('measured placement provenance differs')
    rows = report['rows']
    checked = endpoints(log.read_text(),[r['index'] for r in rows if r['solved']])
    shortlist = []
    for i,(row,(seed,offset)) in enumerate(zip(rows,product(seeds,WRIST_OFFSETS),strict=True)):
        index = str(i)
        wrist = seed['wrist_rad']+offset
        if (row['index'],row['seed_id'],row['wrist_rad'])!=(index,seed['index'],wrist):
            raise ValueError('measured candidate inventory differs')
        file = run/f'{index}.cdr'
        if not row['solved']:
            if file.exists() or 'endpoint' in row or 'reverse' in row:
                raise ValueError('unsolved measured branch has a verdict')
            continue
        arm(req,row['joints_rad'])
        if (row['joints_rad'][-1]!=wrist or digest(file)!=row['request_sha256']
                or deserialize_message(file.read_bytes(),Query.Request)!=req or row['endpoint']!=checked[index]):
            raise ValueError('measured endpoint or collision verdict differs')
        if checked[index]['collision']:
            if 'reverse' in row:
                raise ValueError('colliding endpoint was continued')
        else:
            check_reverse(run,index,row,req)
            if row['reverse']['passed']:
                shortlist.append(dict(index=index,wrist_rad=wrist,
                    upper_joints_rad=row['reverse']['upper_joints_rad'],
                    minimum_clearance_m=row['reverse']['minimum_sampled_clearance_m'],
                    upper_request_sha256=row['reverse']['request_hashes'][-1]))
    shortlisted = sorted(shortlist,key=lambda x:(-x['minimum_clearance_m'],int(x['index'])))
    return dict(policy=report['policy'],tested=len(rows),solved=len(checked),
        clear_endpoints=sum(not x['collision'] for x in checked.values()),
        complete_reverse_paths=len(shortlisted),ranked=shortlisted,
        source_result_sha256=digest(run/'result.json'),measured_request_sha256=source_hash,
        commands=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','descent','transfer','nominal','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.descent,args.transfer,args.nominal)
    atomic(args.output,report)
    print({k:v for k,v in report.items() if k!='ranked'})
