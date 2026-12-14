"""Join the negative-Y local geometry with the registered loaded-transfer and descent services."""
import argparse
from copy import deepcopy
from math import dist
import os
from pathlib import Path
import sys
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.shared_payload_contact import phase_errors,phase_acm
from panda_manipulation.low_attitude_transfer import constraint,metrics,refusals
from panda_manipulation.payload_prediction import prediction_response_errors
from panda_manipulation.loaded_path_precheck import advance_predicted_state
from panda_manipulation.pick_plan_pipeline import (interpolated_place_descent_poses,
    joint_trajectory_quality_metrics,place_descent_trajectory_quality_error)
from panda_manipulation.carry_time_law import ARM
from panda_manipulation.resumable_experiment import atomic
from audit_nominal_clearance_deadline import ROOT,require,read,digest,model_parameters,minimum_time,replay,scene_snapshot,serialize


def pose(req):
    return dict(frame_id=req.header.frame_id,**message_to_ordereddict(req.waypoints[0]))


def run(local,center,peer,out,tail=False,*,fresh=None,entry=None):
    require(all(d.is_relative_to(ROOT/'artifacts/runs') for d in (local,center,peer,out)) and not out.exists(),'fresh local output required')
    experiment=read(local/'result.json');review=read(peer/'review.json')
    require((fresh is None)==(entry is None),'fresh handoff requires both capture and entry')
    if fresh is None:
        require('admission_sha256' not in experiment,'fresh screening cannot substitute the theoretical lift endpoint')
        survey=ROOT/'artifacts/runs/negative_y_endpoint_verified_20261114/survey/result.json'
        require(digest(survey)==read(ROOT/'artifacts/baselines/negative_y_exact_endpoint_20261114/independent_audit.json')['plan']['capture_sha256'],
                'negative scene mounting reference differs')
        mounting=read(survey)['pipeline_result']['start_scene_admission']['expected_geometry']['base_translation_world']
    else:
        from panda_manipulation.start_scene_admission import replay_readback
        require(all(d.is_relative_to(ROOT/'artifacts/runs') for d in (fresh,entry)),'unregistered capture location')
        handoff=read(entry/'result.json')
        require(handoff['connected_lift'] and handoff['arrival_closure']['passed'] and
                handoff['admission_sha256']==experiment['admission_sha256']==digest(fresh/'start_admission.json')
                and handoff['local_sha256']==digest(local/'result.json') and handoff['snapshot_id']==experiment['snapshot_id']
                and digest(fresh/'result.json')==experiment['source_sha256'] and handoff['controller_commands']==0
                and digest(entry/'lift_end.cdr')==handoff['generated_lift_end_sha256'],'connected entry source differs')
        mounting=replay_readback(read(fresh/'start_admission.json'))['expected_geometry']['base_translation_world']
    require(experiment['matched_peer_review_sha256']==digest(peer/'review.json') and experiment['qualification'] is False
            and experiment['robot_description_sha256']==review['urdf_sha256'],'incorrect local model')
    c=experiment['cases']['45'];i,j=c['local_pair'];folder=local/'outside_45'
    req=lambda path:deserialize_message(path.read_bytes(),Query.Request)
    lift=req(entry/'lift_end.cdr' if entry else folder/('sections-'+i)/'2-120.cdr')
    pre=req(folder/('descent-'+j)/'3-120.cdr');place=req(folder/(j+'.cdr'))
    require(all(r['passed'] for r in c['pick_sections'][i].values()) and c['reverse_descent_sections'][j]['passed']
            and i in c['pick']['passed'] and j in c['place']['passed'] and lift.phase=='ATTACHED_LIFT'
            and pre.phase==place.phase=='ATTACHED_DESCENT','incomplete local evidence')
    a,b=[dict(frame_id='panda_hand',**message_to_ordereddict(q.payload.pose)) for q in (lift,pre)]
    require(dist(a['position'].values(),b['position'].values())<1e-8 and rotation_distance(a,b)<1e-7 and
            lift.payload.primitives==pre.payload.primitives and lift.payload.primitive_poses==pre.payload.primitive_poses
            and lift.payload==lift.start_state.attached_collision_objects[0].object,'not one rigid payload')
    cap=center/'effort/ranked';require(digest(cap/'result.json')==review['evidence_sha256']['python'],'template changed')
    task=read(cap/'result.json')['pipeline_result'];cfg=read(cap/'experiment_config.json')
    require(task['final_state']=='SUCCESS' and cfg['private_bounded_joint_clearance_screen'],'missing checked clearance planner')
    params=model_parameters(task['start_scene_admission'],cfg)
    params.update(private_sparse_transfer_response=True,private_bounded_joint_search=True,private_bounded_joint_clearance_screen=True)
    out.mkdir();file=out/'params.yaml';file.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    scene=deserialize_message((folder/'scene-1.cdr').read_bytes(),PlanningScene)
    ready=scene_snapshot(scene);require(not phase_errors(ready,'READY_WORLD') and not scene.is_diff,'wrong source phase')
    set_message_fields(scene.allowed_collision_matrix,phase_acm(ready['allowed_collision_matrix'],'APPROACH_WORLD'))
    source=scene_snapshot(scene);require(not phase_errors(source,'APPROACH_WORLD') and ready['world']==source['world'],'world changed')
    events=task['private_prediction_events']
    template=next(e for e in events if e.get('service')=='/evaluate_low_attitude_transfer' and not e['errors'] and e['source_phase']=='APPROACH_WORLD')
    first=next(e for e in events[template['sequence']:] if e.get('service')=='/evaluate_continuous_loaded_descent' and e['source_phase']=='APPROACH_WORLD')
    plan=serialize(Query.Request,deepcopy(template['request']))[0]
    plan.start_state=deepcopy(lift.start_state);plan.payload=deepcopy(lift.payload)
    motion=plan.motion_plan_request;motion.start_state=deepcopy(plan.start_state);motion.path_constraints=constraint(pose(pre))
    goal,=motion.goal_constraints
    joints=pre.start_state.joint_state;positions=dict(zip(joints.name,joints.position,strict=True))
    require([g.joint_name for g in goal.joint_constraints]==ARM and motion.num_planning_attempts==1
            and 0<motion.allowed_planning_time<=5 and all(g.tolerance_above==g.tolerance_below==.0005 for g in goal.joint_constraints),
            'joint request limits changed')
    for g in goal.joint_constraints:g.position=positions[g.joint_name]
    binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
    require(digest(binary)==cfg['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],'binary changed')
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for k in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(k,None)
    report=dict(local_sha256=digest(local/'result.json'),source_scene_sha256=digest(folder/'scene-1.cdr'),
                synthesized_source_phase='APPROACH_WORLD',binary_sha256=digest(binary),physical_trials_added=0,
                qualification=False,release_verified=False,steps=[],verified_descent_stages=0,transfer_lower_s=minimum_time(plan))
    if entry:report.update(entry_sha256=digest(entry/'result.json'),connected_lift_end_sha256=digest(entry/'lift_end.cdr'))
    def probe(call):
        def checked(request,name,service):
            ans=call(request,name,prediction=service)
            errors=prediction_response_errors(request,ans,source)
            report['steps'].append(dict(name=name,valid=ans.valid,errors=errors,reason=ans.reason,fraction=ans.fraction,wall_s=ans.wall_time_s))
            require(scene_snapshot(ans.source_scope)==source and (not ans.valid or not errors and ans.fraction==1.),'unbound response')
            return ans
        ans=checked(plan,'transfer',True)
        if not ans.valid:return
        report['timing']=metrics(ans.trajectory);report['transfer_refusals']=refusals(report['timing'])
        if report['transfer_refusals']:return
        state=advance_predicted_state(plan.start_state,ans.trajectory);points=[]
        for p in interpolated_place_descent_poses(pose(pre),pose(place),6):
            m=Pose();set_message_fields(m,{k:p[k] for k in ('position','orientation')});points.append(m)
        for index in range(6):
            request=serialize(Query.Request,deepcopy(first['request']))[0]
            request.waypoints=points[index:index+3];request.header.frame_id=pre.header.frame_id
            request.start_state=deepcopy(state);request.payload=deepcopy(plan.payload)
            name=f'cartesian_place_descent_stage_{index+1}_of_6'
            ans=checked(request,name,'continuous')
            if not ans.valid:return
            path=ans.trajectory.joint_trajectory;q=joint_trajectory_quality_metrics(list(path.joint_names),list(path.points))
            reason=place_descent_trajectory_quality_error(name,q,task['place_descent_max_trajectory_duration_s'],
                                                         task['place_descent_max_joint_path_length_rad'])
            report['steps'][-1].update(quality=q,quality_refusal=reason)
            if reason:return
            state=advance_predicted_state(state,ans.trajectory);report['verified_descent_stages']+=1
        if not tail:return
        from check_standoff import spec,object_pose
        from panda_manipulation.geometry import compose_pose,PoseSpec,Vector3,Quaternion
        from panda_manipulation.nominal_release_clearance import record as release_reading
        sys.path.insert(0,str(ROOT/'artifacts/runs/coupled_clearance_fk_20261118'))
        import endpoint_fk
        require(digest(Path(endpoint_fk.__file__))==experiment['fk_sha256'],'FK implementation differs')
        fk=endpoint_fk.EndpointFk(params['robot_description']);joint=state.joint_state;values=dict(zip(joint.name,joint.position,strict=True))
        actual=fk.pose([values[n] for n in ARM])
        hand=PoseSpec('panda_link0',Vector3(*actual[:3]),Quaternion(*actual[3:]))
        in_hand=compose_pose(spec(plan.payload.pose),spec(plan.payload.primitive_poses[0]),'panda_hand')
        obj=compose_pose(hand,in_hand,'panda_link0');target=object_pose(place)
        report['release_center_error_m']=dist(obj.position.as_dict().values(),target.position.as_dict().values())
        report['release_orientation_error_rad']=rotation_distance(obj.as_dict(),target.as_dict())
        require(report['release_center_error_m']<2e-5 and report['release_orientation_error_rad']<2e-5,
                'terminal FK differs from the prescribed object release')
        chosen,=[r for r in task['grasp_candidate_prevalidation_results'] if r['feasible'] and r['candidate_id']==task['selected_grasp_candidate_id']]
        state.attached_collision_objects.clear()
        for name in ('panda_finger_joint1','panda_finger_joint2'):joint.position[joint.name.index(name)]=task['gripper_open_position']
        for stage,phase in [('retreat','RELEASED_CLEARANCE'),('home','FINISHED_WORLD')]:
            check,=[r for r in chosen['loaded_path_checks'] if r['stage']==stage and r['success']]
            ev=events[check['private_prediction_sequence']-1]
            require(ev['source_phase']=='APPROACH_WORLD' and ev['phase']==phase,'unregistered release request')
            request=serialize(Query.Request,deepcopy(ev['request']))[0]
            request.start_state=deepcopy(state);request.motion_plan_request.start_state=deepcopy(state)
            payload=request.payload
            require(payload.header.frame_id=='world' and payload.primitives==plan.payload.primitives and
                    list(spec(payload.pose).position.as_dict().values())==mounting and
                    spec(payload.pose).orientation.as_dict()==dict(x=0.,y=0.,z=0.,w=1.) and
                    len([c for c in scene.world.collision_objects if c.id=='target_cube' and c.header.frame_id=='world'])==1,
                    'unsupported released object world transform')
            objmsg=Pose();set_message_fields(objmsg,dict(position=obj.position.as_dict(),orientation=obj.orientation.as_dict()))
            payload.primitive_poses=[objmsg]
            if stage=='retreat':
                g,=request.motion_plan_request.goal_constraints;position,=g.position_constraints;ori,=g.orientation_constraints
                target_pose=deepcopy(pre.waypoints[0]);target_pose.position.z=max(target_pose.position.z,place.waypoints[0].position.z+task['release_clearance_height'])
                position.constraint_region.primitive_poses=[target_pose];ori.orientation=deepcopy(target_pose.orientation)
            ans=checked(request,stage,'ik')
            if not ans.valid:return
            timing=metrics(ans.trajectory);report['steps'][-1]['timing']=timing
            if stage=='retreat':
                receipt=release_reading(ans)
                report['release_clearance']=receipt
                require(ans.release_start_clearance_available and ans.release_start_clearance_m>=.005,'unverified release margin')
                report['release_verified']=True
                if timing['length_rad']>task['release_retreat_max_joint_path_length']:
                    report['steps'][-1]['quality_refusal']='retreat length exceeds original limit';return
            state=advance_predicted_state(state,ans.trajectory)
        report['nominal_home_planned']=True
    replay(out,binary,file,scene,None,None,projection_probe=probe)
    atomic(out/'result.json',report);print(report,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('local','center','peer','output'):p.add_argument(k,type=Path)
    p.add_argument('--tail',action='store_true',help='also predict open release, bounded retreat and Home from the timed descent endpoint')
    p.add_argument('--fresh-capture',type=Path);p.add_argument('--connected-entry',type=Path)
    a=p.parse_args();run(*(d.resolve() for d in (a.local,a.center,a.peer,a.output)),tail=a.tail,
                        fresh=a.fresh_capture.resolve() if a.fresh_capture else None,entry=a.connected_entry.resolve() if a.connected_entry else None)
