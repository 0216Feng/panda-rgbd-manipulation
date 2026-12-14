"""Read back measured start, aperture checks, closure, and the join to the timed loaded suffix."""
import argparse
from copy import deepcopy
from itertools import product
from math import isfinite
from pathlib import Path
import yaml
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.carry_time_law import ARM
from panda_manipulation.low_attitude_transfer import metrics
from panda_manipulation.payload_prediction import prediction_response_errors
from panda_manipulation.loaded_path_precheck import advance_predicted_state
from panda_manipulation.controlled_target_snapshot import load_snapshot,static_joint_input_skews
from panda_manipulation.start_scene_admission import replay_readback
from panda_manipulation.resumable_experiment import atomic
from audit_outside_suffix import audit as suffix_audit
from audit_nominal_clearance_deadline import ROOT,digest,require,read,scene_snapshot,serialize
from audit_closure_sweep import grade


def load_cdr(path,kind=Query.Request):
    return deserialize_message(path.read_bytes(),kind)


def offset_vectors(rows,corners):
    expected=[(0.,)*7]
    for i in range(7):
        for d in (-.001,.001):expected.append(tuple(d if j==i else 0. for j in range(7)))
    if corners:expected.extend(product((-.001,.001),repeat=7))
    require(len(rows)==len(expected),'invalid perturbation count')
    for i,(row,v) in enumerate(zip(rows,expected,strict=True)):
        if i>=15:
            require(row['joint'] is None and row['delta_rad']==0 and tuple(row['joint_offsets_rad'])==v,'wrong corner')
        elif i:
            j=(i-1)//2;require(row['joint']==ARM[j] and row['delta_rad']==v[j],'wrong single-axis offset')
        else:require(row['joint'] is None and row['delta_rad']==0 and 'joint_offsets_rad' not in row,'missing baseline')
        gap=row['clearance_m']
        require((row['collision'] is True and gap is None or row['collision'] is False and isfinite(gap) and gap>=0)
                and row['passed']==(not row['collision'] and gap>=.005),'invalid release evidence')
    return expected


def audit(capture,local,entry,tail,offsets):
    a=replay_readback(read(capture/'start_admission.json'));s=load_snapshot(capture/'snapshot.json')
    l,e,t,o=[read(p/'result.json') for p in (local,entry,tail,offsets)]
    require(l['admission_sha256']==e['admission_sha256']==digest(capture/'start_admission.json') and
            l['source_sha256']==digest(capture/'result.json') and t['entry_sha256']==digest(entry/'result.json')
            and o['source_sha256']==digest(tail/'result.json') and e['local_sha256']==t['local_sha256']==digest(local/'result.json')
            and e['snapshot_id']==l['snapshot_id']==s['snapshot_id'] and e['controller_commands']==0,'inconsistent capture or trial')
    ready=load_cdr(entry/'scene-1.cdr',PlanningScene)
    target,=[v for v in ready.world.collision_objects if v.id=='target_cube']
    require(target.header.frame_id=='world' and list(target.primitives[0].dimensions)==[.05,.05,.08] and
            all(getattr(target.pose.position,k)==v for k,v in zip('xyz',a['expected_geometry']['base_translation_world'],strict=True))
            and all(getattr(target.primitive_poses[0].position,k)==v for k,v in s['body']['selected_pose']['position'].items())
            and target.primitive_poses[0].orientation.w==1.,'world target not from the fresh upright observation')
    original,_=serialize(PlanningScene,yaml.safe_load(a['raw_scene_yaml']))
    stripped=deepcopy(ready);stripped.world.collision_objects=[v for v in stripped.world.collision_objects if v.id!='target_cube']
    stripped.allowed_collision_matrix=deepcopy(original.allowed_collision_matrix)
    require(stripped==original,'fresh scene changed beyond target and contact permissions')
    scope=scene_snapshot(ready);js=a['joint_state']
    skews=static_joint_input_skews(js['stamp_ns'],s['body']['samples'][-1]);stamps=skews['pose_publication_stamp_ns']
    require(abs(stamps)<=500_000_000 and stamps==l['timestamp_delta_ns'],'sensor timestamps differ')
    names=['entry',*(f'width_{i:02}' for i in range(11)),'approach','lift']
    require([row['step'] for row in e['steps']]==names and e['arrival_closure']['passed'],'prefix inventory differs')
    for name in names:
        q=load_cdr(entry/(name+'_request.cdr'));ans=load_cdr(entry/(name+'_response.cdr'),Query.Response)
        require(q.source_phase=='READY_WORLD' and q.phase=={'approach':'APPROACH_WORLD','lift':'ATTACHED_LIFT'}.get(name,'READY_WORLD')
                and ans.valid and ans.fraction==1. and not prediction_response_errors(q,ans,scope),'stage not admitted: '+name)
        if name!='lift':require(q.payload==target and not q.start_state.attached_collision_objects,'wrong world ownership')
        joint=q.start_state.joint_state;v=dict(zip(joint.name,joint.position,strict=True))
        if name=='entry':
            require(list(joint.name)==js['names'] and list(joint.position)==js['positions'] and list(joint.velocity)==js['velocities']
                    and joint.header.stamp.sec*10**9+joint.header.stamp.nanosec==js['stamp_ns']
                    and q.motion_plan_request.start_state==q.start_state and metrics(ans.trajectory)==e['entry_timing'],'initial data changed')
            entered=advance_predicted_state(q.start_state,ans.trajectory)
            positions=dict(zip(entered.joint_state.name,entered.joint_state.position,strict=True))
        elif name.startswith('width_'):
            i=int(name[-2:])
            require(all(v[n]==positions[n] for n in ARM) and all(abs(v[n]-(positions[n]+i/10*(.035-positions[n])))<1e-12
                    for n in ('panda_finger_joint1','panda_finger_joint2')),'aperture sweep changed')
            if i==10:opened=q.start_state
        elif name=='approach':
            require(q.start_state==opened,'approach disconnected')
            approach_end=advance_predicted_state(q.start_state,ans.trajectory)
        else:
            closed=load_cdr(entry/'0.cdr')
            require(closed.start_state.joint_state.name==approach_end.joint_state.name and
                    all(val==(pos if n in ARM else .024) for n,val,pos in zip(joint.name,joint.position,
                        approach_end.joint_state.position,strict=True)) and q.start_state==closed.start_state
                    and q.payload==closed.payload,'lift does not use the closure-tested endpoint')
            closure=grade((entry/'arrival.log').read_text())
            require(closure['passed'] and len(closure['samples'])==33,'closure witness rejected')
            end=advance_predicted_state(q.start_state,ans.trajectory)
    loaded=load_cdr(entry/'lift_end.cdr');plan=load_cdr(tail/'transfer_request.cdr')
    require(loaded.start_state==plan.start_state==end and loaded.payload==plan.payload and
            digest(entry/'lift_end.cdr')==e['generated_lift_end_sha256']==t['connected_lift_end_sha256'],'lift to transfer join differs')
    suffix=suffix_audit(tail)
    vectors=offset_vectors(o['cases'],not o['single_axis_only'])
    require(o['threshold_m']==.005 and o['cases'][0]['passed'] and
            abs(o['cases'][0]['clearance_m']-t['release_clearance']['distance_m'])<1e-8 and
            sum(not row['passed'] for row in o['cases'][1:])==o['offset_failures'],'release threshold or inventory differs')
    # Bind every offset to the actual last forward state, not the ideal reverse IK solution.
    final='cartesian_place_descent_stage_6_of_6'
    req=load_cdr(tail/(final+'_request.cdr'));ans=load_cdr(tail/(final+'_response.cdr'),Query.Response)
    nominal=advance_predicted_state(req.start_state,ans.trajectory)
    inputs=[load_cdr(offsets/(str(i)+'.cdr')) for i in range(len(vectors))]
    require(inputs[0].start_state==nominal and inputs[0].payload==req.payload and
            digest(offsets/'scene-1.cdr')==t['source_scene_sha256'],'perturbed source or scene differs')
    raw=[line.split() for line in (offsets/'release-0.log').read_text().splitlines() if line.startswith('RELEASE ')]
    require(len(raw)==len(vectors),'missing independent collision readback')
    for i,(v,inp,line,row) in enumerate(zip(vectors,inputs,raw,o['cases'],strict=True)):
        expected=deepcopy(inputs[0])
        joints=expected.start_state.joint_state
        for k,delta in zip(ARM,v,strict=True):joints.position[joints.name.index(k)]+=delta
        require(inp==expected and line[:2]==['RELEASE',str(i)] and list(map(float,line[2:5]))==row['center_m']
                and (line[5:] == ['COLLISION','NA','NA','NA'] if row['collision'] else
                     line[5]=='CLEAR' and float(line[6])==row['clearance_m'] and line[7:]==row['pair']),
                'modified perturbation request or release measurement')
    return dict(snapshot_id=s['snapshot_id'],stamp_skew_ns=stamps,joint_clock_differences_ns=skews,measured_prefix_rpcs=len(names),closure_openings=33,
                suffix_rpcs=suffix['steps'],home_endpoint_error_rad=suffix['planned_home_error_rad'],
                timed_release_clearance_m=t['release_clearance']['distance_m'],
                min_tested_clearance_m=min(row['clearance_m'] for row in o['cases'] if not row['collision']),
                tested_offsets=len(vectors)-1,failed_offsets=o['offset_failures'],physical_trials=0,qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('capture','local','entry','tail','offsets','out'):p.add_argument(k,type=Path)
    a=p.parse_args();paths=[v.resolve() for v in (a.capture,a.local,a.entry,a.tail,a.offsets,a.out)]
    require(all(v.is_relative_to(ROOT/'artifacts/runs') for v in paths) and not paths[-1].exists(),'fresh private output required')
    result=audit(*paths[:-1]);atomic(paths[-1],result);print(result)
