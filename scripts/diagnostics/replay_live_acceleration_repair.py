"""Re-grade a named repair run; reproduce both solver outcomes for a dispatched repair."""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import subprocess
import sys

import yaml
from moveit_msgs.msg import Constraints,RobotTrajectory
from rclpy.serialization import deserialize_message,serialize_message
from rosidl_runtime_py.set_message import set_message_fields
from replay_certified_carry_pair import (
    ROOT,read,digest,require,model_parameters,rebuild_held_scene,scene_snapshot,replay,
    request_for,response_evidence,trajectory_digest)
from audit_ranked_pregrasp_pair import audit
from run_center_candidate import verify_candidate
from panda_manipulation.projection_refusal import decode,replay as replay_original
from panda_manipulation.isolated_acceleration import check_projected,prepare
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.transfer_spline_projection import MAX_WALL_S
from panda_manipulation.execution_scene_readback import snapshot_errors


def replay_anchor(anchor,event,owner):
    require(owner in ('expected','observed') and anchor['source_expected']==event['source_expected'],
            'unbound held scene')
    scope=event['source_expected' if owner=='expected' else 'source_observed']
    require(not snapshot_errors(anchor['source_expected'],scope),'observed held owner/pose/ACM differs')
    return dict(deepcopy(anchor),source_expected=scope)


def run(root,out,*,owner='expected',pad_case=None):
    require(root.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(ROOT/'artifacts/runs') and not out.exists(),
            'expected local capture and new local output')
    if pad_case:
        from run_center_pad_pair import SCENE,grade
        plan=read(root/'pair.json');commit=plan['runtime']['source_commit']
        require(plan['policy']=='paired_center_pad_shift_order_control_v2' and plan['qualification'] is False
                and grade(root,pad_case,commit)==read(root/pad_case/'grade.json'),'pair grade changed')
        first,selector=False,True
        original=audit(root/pad_case,commit,SCENE,ranked_only=True,input_dir=root/'input')
        folder=root/pad_case/'ranked'
    else:
        folder=root/'ranked';declaration=read(root/'candidate.json')
        first=declaration['policy']=='ranked_matched_straight_preview_reference_v1'
        selector=declaration['policy']=='ranked_geometry_selected_reference_v1'
        require((first or selector or declaration['policy']=='ranked_isolated_acceleration_reconstruction_v1') and
                declaration['qualification'] is False,'not the named development candidate')
        commit=declaration['runtime']['source_commit']
        original=audit(root,commit,declaration['scene'],ranked_only=True)
    config=read(folder/'experiment_config.json')
    verify_candidate(folder,expected_repair=not (first or selector),expected_first_pass=first,expected_selector=selector)
    result=read(folder/'result.json');task=result['pipeline_result']
    field='first_pass_reference' if first or selector else 'acceleration_repair'
    events=[e for e in task['arm_timing_events'] if field in e]
    out.mkdir()
    report=dict(result_sha256=digest(folder/'result.json'),commit=commit,scene=original['scene'],
        terminal=original['variants']['ranked'],repair_triggered=bool(events) and not (first or selector),
        qualification=False,additional_physical_trials=0)
    if events:
        e,=events;record=e[field]
        if first or selector:
            from panda_manipulation.first_pass_reference import checked_selection,unpacked
            corrected,second=[unpacked(record[k]) for k in ('first_cdr','second_cdr')]
            require(trajectory_digest(corrected)==record['first_sha256'] and trajectory_digest(second)==record['second_sha256'],
                    'retained inputs differ')
            report.update(first_sha256=record['first_sha256'],second_sha256=record['second_sha256'])
            if selector:
                choice=checked_selection(record,corrected,second)
                report.update(selected=choice,reason=record['selection_reason'],chord_errors_rad=record['maximum_chord_error_rad'])
                if choice=='second':corrected=second
            else:
                alternate=subprocess.run([sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest'],
                    input=serialize_message(second),capture_output=True,timeout=MAX_WALL_S)
                report.update(offline_second_reference_outcome='returned' if alternate.returncode==0 else alternate.stderr.decode().splitlines()[-1],
                              second_command_sent=False)
        else:
            prior=record['refused_event'];reason=replay_original(prior)
            corrected,expected=prepare(deserialize_message(decode(prior),RobotTrajectory),prior)
            require(all(record[k]==v for k,v in expected.items()),'recorded correction differs')
            report.update(original_refusal=reason,repair=record['knot_repair'],corrected_sha256=record['corrected_sha256'])
        report.update(commanded=e['controller_commanded'],executed=e['executed'])
        if e['controller_commanded']:
            run=subprocess.run([sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest'],
                input=serialize_message(corrected),capture_output=True,check=True,timeout=MAX_WALL_S)
            projected=deserialize_message(run.stdout,RobotTrajectory)
            require(trajectory_digest(projected)==e['execution_trajectory_sha256'],'executed spline differs')
            if report.get('selected')!='second':
                require(check_projected(corrected,projected)==record['segment_hull_bound_rad' if first or selector else 'projected_segment_hull_bound_rad'],
                        'projected geometry differs')
            admission=task['start_scene_admission'];anchor=task['calibrated_suffix_audit']['retimed_confirmation']
            anchored=replay_anchor(anchor,e,owner)
            scene=rebuild_held_scene(admission,anchored)
            require(admission['world_sha256']==digest(folder/'world.sdf') and scene_snapshot(scene)==anchored['source_expected'],
                    'held scene differs')
            binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
            require(digest(binary)==config['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],
                    'guard binary differs')
            os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
            for key in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(key,None)
            params=out/'params.yaml'
            params.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':model_parameters(admission,config)}}))
            constraints=Constraints();set_message_fields(constraints,e['low_attitude_constraints'])
            def guard(call):
                req=request_for(projected,constraints)
                reply=call(req,'executed_guard')
                proof=response_evidence(req,reply,e['source_expected'])
                live=e['spline_guard']
                atomic(out/'clearance_comparison.json',dict(owner_representation=owner,
                    live_m=live['clearance']['minimum_world_clearance_m'],replay_m=proof['clearance']['minimum_world_clearance_m'],
                    exact=proof['clearance']['minimum_world_clearance_m']==live['clearance']['minimum_world_clearance_m']))
                for k in ('command_sha256','validated_samples','duration_ns'):
                    require(proof[k]==live[k],'guard identity differs: '+k)
                for k in ('minimum_world_clearance_m','sample_index','robot_body','world_object'):
                    require(proof['clearance'][k]==live['clearance'][k],'guard clearance differs: '+k)
                return proof
            report['independent_guard']=replay(out,binary,params,scene,None,None,projection_probe=guard)
            report['owner_representation']=owner
    atomic(out/'result.json',report);print(json.dumps(report))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--owner',choices=('expected','observed'),default='expected',
                   help='reconstruct the intended or observed equivalent held owner; both require exact clearance replay')
    p.add_argument('--pad-case',choices=('original','centered'))
    args=p.parse_args();run(args.root.resolve(),args.output.resolve(),owner=args.owner,pad_case=args.pad_case)
