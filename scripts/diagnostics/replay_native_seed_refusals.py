"""Replay original rejected pre-place requests and verify pre-IK stage attribution."""
import argparse
from copy import deepcopy
from pathlib import Path
import os
import yaml
from rclpy.serialization import deserialize_message
from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.payload_prediction import prediction_response_errors,source_acquisition_report
from panda_manipulation.neutral_pre_place import REACHABLE_SERVICE
from panda_manipulation.prediction_ik_diagnostics import observation, errors
from panda_manipulation.resumable_experiment import atomic
from audit_nominal_clearance_deadline import (ROOT,digest,read,require,endpoint_scene,serialize,model_parameters,
                                            verify_source,frozen_benchmark_files,replay,scene_snapshot)


def run(root,out,binary,branch_test=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,out,binary)) and not out.exists(),'fresh local audit required')
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for k in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(k,None)
    out.mkdir();report=dict(physical_trials_added=0,qualification=False,binary_sha256=digest(binary),branch_test=branch_test,cases={})
    for row in read(root/'summary.json')['cases']:
        name=row['case'];folder=root/name/'ranked';dest=out/name;dest.mkdir()
        require(digest(folder/'result.json')==row['result_sha256'] and row['state']=='FAILED','source verdict differs')
        t=read(folder/'result.json')['pipeline_result'];cfg=read(folder/'experiment_config.json')
        verify_source(read(folder/'source_manifest.json'),cfg,cfg['source_commit'],required_files=frozen_benchmark_files(cfg['source_commit']))
        ev=t['private_prediction_events'][-1];ad=t['start_scene_admission']
        require(t['enable_reachable_pre_place'] and not t['gripper_command_history'] and ev['service']==REACHABLE_SERVICE
                and ev['mode']==0 and ev['executed'] is False and ev['errors'][0].startswith('bounded pre-place contact: ')
                and ev['source_acquisition_report']['failure_stage']=='ik' and not ev['ik_diagnostics']['available']
                and ad['world_sha256']==digest(folder/'world.sdf'),'not a pre-IK refusal capture')
        scene=deserialize_message(endpoint_scene(ad,ev['source_expected']),PlanningScene)
        require(scene_snapshot(scene)==ev['source_expected'],'source scene ownership differs')
        req,_=serialize(Query.Request,deepcopy(ev['request']))
        params=model_parameters(ad,cfg)
        params.update(private_sparse_transfer_response=True,private_bounded_joint_search=True,private_bounded_joint_clearance_screen=True)
        file=dest/'params.yaml';file.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
        def inspect(call):
            reply=call(req,'seed',prediction='reachable_ik')
            receipt=source_acquisition_report(reply)
            diagnostics=observation(reply)
            reasons=prediction_response_errors(req,reply,ev['source_expected'],service=REACHABLE_SERVICE)
            if branch_test and reply.valid:
                from panda_manipulation.neutral_pre_place import REACHABLE_PROOF
                require(not reasons and reply.reason==REACHABLE_PROOF and reply.fraction==1. and
                        diagnostics['available'] and not errors(diagnostics,0,receipt),'unverified branch endpoint')
                return dict(reason=reply.reason,stage=receipt['failure_stage'],callback_ran=True,endpoint_valid=True,
                            capture_sha256=row['result_sha256'],positions=list(reply.solution.joint_state.position))
            require(not reply.valid and receipt['failure_stage']=='pre_place_seed'
                    and reasons==([reply.reason] if branch_test else [ev['errors'][0]])
                    and not diagnostics['available'] and not errors(diagnostics,0,receipt),'refusal attribution differs')
            return dict(reason=reply.reason,stage=receipt['failure_stage'],callback_ran=False,
                        capture_sha256=row['result_sha256'],input_sha256=digest(dest/'seed_request.cdr'))
        report['cases'][name]=replay(dest,binary,file,scene,None,None,projection_probe=inspect)
        marks=[s.split('PANDA_PRE_PLACE_REFUSED ',1)[1] for s in (dest/'server.log').read_text().splitlines()
               if 'PANDA_PRE_PLACE_REFUSED ' in s]
        valid=report['cases'][name].get('endpoint_valid',False)
        require(len(marks)==int(not valid),'missing or ambiguous geometric rejection trace')
        if marks:report['cases'][name]['terminal_search']=dict(item.split('=',1) for item in marks[0].split())
    atomic(out/'result.json',report)
    print(report,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('root','output','binary'):p.add_argument(k,type=Path)
    p.add_argument('--branch-test',action='store_true',help='evaluate a new solver on the frozen refused inputs without requiring the old verdict')
    args=p.parse_args();run(args.root.resolve(),args.output.resolve(),args.binary.resolve(),args.branch_test)
