"""Test a release-first branch against the observed third-stage nominal descent refusal."""
import argparse
from copy import deepcopy
import os
from math import sqrt
from pathlib import Path
import yaml
from rclpy.serialization import deserialize_message
from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.payload_prediction import prediction_response_errors
from panda_manipulation.loaded_path_precheck import advance_predicted_state
from panda_manipulation.low_attitude_transfer import metrics, refusals
from panda_manipulation.carry_time_law import ARM
from panda_manipulation.resumable_experiment import atomic
from audit_nominal_clearance_deadline import (ROOT,digest,read,require,endpoint_scene,serialize,model_parameters,
                                            verify_source,frozen_benchmark_files,replay,scene_snapshot,minimum_time)


def run(root,out,from_lift=False,match_lifts=False):
    require(root.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(ROOT/'artifacts/runs') and
            not out.exists(),'fresh local audit required')
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for k in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(k,None)
    out.mkdir();report=dict(physical_trials_added=0,qualification=False,release_from_lift=from_lift,match_lifts=match_lifts,cases={})
    for row in read(root/'summary.json')['cases']:
        name=row['case'];folder=root/name/'ranked';dest=out/name;dest.mkdir()
        require(row['state']=='FAILED' and digest(folder/'result.json')==row['result_sha256'],'source changed')
        t=read(folder/'result.json')['pipeline_result'];cfg=read(folder/'experiment_config.json')
        verify_source(read(folder/'source_manifest.json'),cfg,cfg['source_commit'],required_files=frozen_benchmark_files(cfg['source_commit']))
        events=t['private_prediction_events'];ad=t['start_scene_admission']
        place,pre,transfer=events[5],events[7],events[8];stages=events[9:12]
        source=transfer['source_expected']
        require(not t['gripper_command_history'] and transfer['service']=='/evaluate_low_attitude_transfer'
                and pre['service']=='/evaluate_reachable_pre_place_ik' and place['mode']==0
                and stages[-1]['errors']==['continuous descent horizon found no feasible branch']
                and all(e['source_phase']=='APPROACH_WORLD' and e['source_expected']==source and not e['executed']
                        for e in [place,pre,transfer,*stages]) and all(not e['errors'] for e in [place,pre,transfer,*stages[:2]])
                and all(e['service']=='/evaluate_continuous_loaded_descent' for e in stages),'not the registered nominal refusal')
        def query(e):return serialize(Query.Request,deepcopy(e['request']))[0]
        scene=deserialize_message(endpoint_scene(ad,source),PlanningScene)
        binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
        require(scene_snapshot(scene)==source and ad['world_sha256']==digest(folder/'world.sdf') and
                digest(binary)==cfg['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],
                'scene or service build differs')
        params=model_parameters(ad,cfg)
        params.update(private_sparse_transfer_response=True,private_bounded_joint_search=True,private_bounded_joint_clearance_screen=True)
        file=dest/'params.yaml';file.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
        def contrast(call):
            rec=dict(capture_sha256=row['result_sha256'],steps=[],verified_stages=0)
            def checked(req,label,service):
                reply=call(req,label,prediction=service)
                from panda_manipulation.neutral_pre_place import REACHABLE_SERVICE
                reasons=prediction_response_errors(req,reply,source,service=REACHABLE_SERVICE if service=='reachable_ik' else None)
                require(scene_snapshot(reply.source_scope)==source,'response source changed')
                rec['steps'].append(dict(stage=label,valid=reply.valid,fraction=reply.fraction,
                                         reason=reply.reason,errors=reasons,wall_s=reply.wall_time_s))
                if reply.valid:require(not reasons and reply.fraction==1.,'invalid accepted endpoint')
                return reply
            # The previously solved place target is a seed query, not a recorded answer.
            place_req=query(place)
            if from_lift:
                place_req.start_state=deepcopy(query(transfer).start_state)
                place_req.payload=deepcopy(query(transfer).payload)
            ik=checked(place_req,'place_ik','reachable_ik' if from_lift else 'ik')
            if not ik.valid:return rec
            rev=query(stages[0]);rev.start_state=deepcopy(ik.solution)
            rev.payload=deepcopy(ik.solution.attached_collision_objects[0].object)
            rev.measure_palm_goal_clearance=False;rev.waypoints=deepcopy(query(pre).waypoints)
            reverse=checked(rev,'reverse_seed_only','ik')
            if not reverse.valid:return rec
            plan=query(transfer)
            joints=reverse.solution.joint_state;values=dict(zip(joints.name,joints.position,strict=True))
            path=reverse.trajectory.joint_trajectory
            from panda_manipulation.pick_plan_pipeline import normalized_joint_limit_margin
            require(list(path.joint_names)==ARM and len(path.points)>=2 and
                    list(path.points[-1].positions)==[values[n] for n in ARM],'reverse endpoint not bound to preview')
            original=dict(zip(plan.start_state.joint_state.name,plan.start_state.joint_state.position,strict=True))
            require(all(values[n]==original[n] for n in ('panda_finger_joint1','panda_finger_joint2')),'finger mismatch')
            rec['reverse_minimum_margin']=min(normalized_joint_limit_margin(ARM,list(p.positions)) for p in path.points)
            if rec['reverse_minimum_margin']<t['grasp_candidate_prevalidation_min_joint_limit_margin']:return rec
            from panda_manipulation.transfer_dispatch_guard import PATH_LIMIT_RAD
            from panda_manipulation.loaded_transfer_duration import MAXIMUM_DURATION_NS
            pool=[e for e in events if e.get('service')==transfer['service']] if match_lifts else [transfer]
            require(1<=len(pool)<=3,'unexpected number of captured lift branches')
            ranked=[];rec['pairing']=[]
            for e in pool:
                seq=e['sequence'];candidate=query(e);prior=query(events[seq-2])
                require(e['source_expected']==source and e['source_phase']==transfer['source_phase']
                        and e['source_scene_event_sequence']==transfer['source_scene_event_sequence']
                        and not e['executed'] and prior.waypoints==query(pre).waypoints
                        and query(events[seq-4]).waypoints==query(place).waypoints
                        and candidate.payload==plan.payload and candidate.start_state.attached_collision_objects==plan.start_state.attached_collision_objects
                        and prior.start_state==candidate.start_state and
                        candidate.motion_plan_request.start_state==candidate.start_state,'unmatched captured lift')
                joint=candidate.start_state.joint_state
                pos=dict(zip(joint.name,joint.position,strict=True))
                require(all(values[n]==pos[n] for n in ('panda_finger_joint1','panda_finger_joint2')),'loaded finger difference')
                goal,=candidate.motion_plan_request.goal_constraints
                require([j.joint_name for j in goal.joint_constraints]==ARM,'joint goal differs')
                for j in goal.joint_constraints:j.position=values[j.joint_name]
                length=sqrt(sum(max(0.,j.position-j.tolerance_below-pos[j.joint_name],
                                    pos[j.joint_name]-j.position-j.tolerance_above)**2 for j in goal.joint_constraints))
                duration=minimum_time(candidate)
                rec['pairing'].append(dict(sequence=seq,length_lower_rad=length,time_lower_s=duration))
                if not match_lifts or (length<=PATH_LIMIT_RAD and duration<=MAXIMUM_DURATION_NS/1e9):
                    ranked.append((duration,length,seq,candidate))
            if not ranked:return rec
            _,_,seq,plan=min(ranked,key=lambda p:p[:3]);rec['selected_lift_sequence']=seq
            rec['transfer_lower_s']=minimum_time(plan)
            if rec['transfer_lower_s']>40.:return rec
            ans=checked(plan,'forward_transfer',True)
            if not ans.valid:return rec
            rec['transfer_timing']=metrics(ans.trajectory)
            rec['transfer_refusals']=refusals(rec['transfer_timing'])
            if rec['transfer_refusals']:return rec
            state=advance_predicted_state(plan.start_state,ans.trajectory)
            from panda_manipulation.pick_plan_pipeline import (interpolated_place_descent_poses,
                joint_trajectory_quality_metrics, place_descent_trajectory_quality_error)
            from panda_manipulation.loaded_placement_margin import observation,grade
            from geometry_msgs.msg import Pose
            from rosidl_runtime_py.set_message import set_message_fields
            def spec(e):return dict(frame_id=e['request']['header']['frame_id'],**e['request']['waypoints'][0])
            points=[]
            for p in interpolated_place_descent_poses(spec(pre),spec(place),t['place_descent_stage_count']):
                msg=Pose();set_message_fields(msg,{k:p[k] for k in ('position','orientation')});points.append(msg)
            require(len(points)==6 and all(list(query(e).waypoints)==points[i:i+3] for i,e in enumerate(stages)),
                    'descent reconstruction differs from observed requests')
            for i in range(len(points)):
                index=i+1
                req=query(stages[min(i,2)]);req.start_state=deepcopy(state);req.waypoints=points[i:i+3]
                require(req.payload==state.attached_collision_objects[0].object,'nominal payload changed')
                ans=checked(req,f'descent_{index}','continuous')
                if not ans.valid:return rec
                jt=ans.trajectory.joint_trajectory
                quality=joint_trajectory_quality_metrics(list(jt.joint_names),list(jt.points))
                rejection=place_descent_trajectory_quality_error(f'cartesian_place_descent_stage_{index}',quality,
                    t['place_descent_max_trajectory_duration_s'],t['place_descent_max_joint_path_length_rad'])
                rec['steps'][-1]['quality_refusal']=rejection
                if rejection:return rec
                if req.measure_palm_goal_clearance:
                    margin=grade(observation(ans));rec['steps'][-1]['margin']=margin
                    if not margin['passed']:return rec
                state=advance_predicted_state(state,ans.trajectory);rec['verified_stages']=index
            return rec
        report['cases'][name]=replay(dest,binary,file,scene,None,None,projection_probe=contrast)
    atomic(out/'result.json',report);print(report,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--release-from-lift',action='store_true',help='bound release IK using the live predicted lift start')
    p.add_argument('--match-lifts',action='store_true',help='rank at most three observed same-grasp lift states by the necessary transfer bounds')
    a=p.parse_args();run(a.root.resolve(),a.output.resolve(),a.release_from_lift,a.match_lifts)
