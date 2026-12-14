"""Inspect the exact proposed pre-place endpoints without an IK solve or controller."""
import argparse
from copy import deepcopy
from pathlib import Path

from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.resumable_experiment import atomic
from audit_nominal_clearance_deadline import ROOT, digest, endpoint_scene, read, require, serialize
from check_standoff import arm, checked_rows, save_request


def audit(pair_dir, replay_dir, dest, checker):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (pair_dir,replay_dir,dest,checker))
            and not dest.exists(),'use fresh private audit directory')
    dest.mkdir()
    summary=read(replay_dir/'result.json')
    report=dict(checker_sha256=digest(checker), replay_sha256=digest(replay_dir/'result.json'),
                qualification=False,physical_trials_added=0,cases={})
    for row in read(pair_dir/'summary.json')['cases']:
        key=row['case']; source=pair_dir/key/'ranked/result.json'
        case=summary['cases'][key]
        require(digest(source)==case['capture_sha256']==row['result_sha256'],'capture identity differs')
        task=read(source)['pipeline_result']; info=case['modes']['reachable_seed_clearance']
        event=task['private_prediction_events'][case['query_sequence']-2]
        require(event['sequence']==case['query_sequence']-1 and event['phase']=='ATTACHED_DESCENT'
                and event['source_phase']=='APPROACH_WORLD' and info['proposal']['kinematic'],'wrong source query')
        folder=replay_dir/key/'reachable_seed_clearance'
        req=deserialize_message((folder/'ik_from_lift_request.cdr').read_bytes(),Query.Request)
        original,_=serialize(Query.Request,deepcopy(event['request']))
        arm(original,info['proposal']['joints'])
        require(req==original,'input differs beyond the proposed arm seed')
        local=dest/key;local.mkdir()
        cdr=endpoint_scene(task['start_scene_admission'],event['source_expected'])
        (local/'scene-1.cdr').write_bytes(cdr)
        request_hash=save_request(local,'0',req)
        result=checked_rows(checker,folder/'params.yaml',local,[('0',1)],'contact',
                            extra=('--approach-source-pre-place',))['0']
        report['cases'][key]=dict(**result, request_sha256=request_hash,scene_sha256=digest(local/'scene-1.cdr'))
    atomic(dest/'result.json',report)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('pair','replay','output','checker'):p.add_argument(name,type=Path)
    args=p.parse_args()
    print(audit(*(v.resolve() for v in (args.pair,args.replay,args.output,args.checker))))
