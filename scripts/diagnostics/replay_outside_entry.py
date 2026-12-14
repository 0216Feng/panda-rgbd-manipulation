"""Plan from freshly observed stationary joints in a private copy; no execution endpoint."""
import argparse
from copy import deepcopy
import os
from pathlib import Path
import sys
import yaml
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene,MotionPlanRequest,Constraints,JointConstraint
from rclpy.serialization import deserialize_message,serialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.payload_prediction import prediction_response_errors
from panda_manipulation.loaded_path_precheck import advance_predicted_state
from panda_manipulation.low_attitude_transfer import metrics
from panda_manipulation.start_scene_admission import replay_readback
from panda_manipulation.carry_time_law import ARM
from panda_manipulation.resumable_experiment import atomic
from audit_nominal_clearance_deadline import ROOT,require,read,digest,replay,scene_snapshot
from check_corrected_contact import checker
from audit_closure_sweep import grade
from check_standoff import save_request,arm


def run(capture,local,out):
    require(all(d.is_relative_to(ROOT/'artifacts/runs') for d in (capture,local,out)) and not out.exists(),'fresh local output required')
    base=read(local/'result.json');a=replay_readback(read(capture/'start_admission.json'))
    require(base['source_sha256']==digest(capture/'result.json') and base['admission_sha256']==digest(capture/'start_admission.json')
            and base['robot_description_sha256']==a['robot_description_sha256'],'capture identity differs')
    v=base['cases']['45'];i,_=v['local_pair'];folder=local/'outside_45'
    cdr=lambda p:deserialize_message(p.read_bytes(),Query.Request)
    pre=cdr(folder/('sections-'+i)/'1-80.cdr');grasp=cdr(folder/(i+'.cdr'));highest=cdr(folder/('sections-'+i)/'2-120.cdr')
    require(pre.phase=='READY_WORLD' and not pre.start_state.attached_collision_objects and
            v['pick_sections'][i]['approach']['passed'] and v['pick_sections'][i]['lift']['passed'],'local checks missing')
    scene=deserialize_message((folder/'scene-1.cdr').read_bytes(),PlanningScene);scope=scene_snapshot(scene)
    obj,=[o for o in scene.world.collision_objects if o.id=='target_cube']
    out.mkdir();(out/'scene-1.cdr').write_bytes(serialize_message(scene))
    params=yaml.safe_load((local/'matched_params.yaml').read_text());params['payload_prediction_server']['ros__parameters'].update(
        private_sparse_transfer_response=True,private_bounded_joint_search=True,private_bounded_joint_clearance_screen=True)
    file=out/'params.yaml';file.write_text(yaml.safe_dump(params))
    binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
    measured=a['joint_state']
    request=Query.Request();request.mode=2;request.source_phase=request.phase='READY_WORLD';request.payload=deepcopy(obj)
    state=request.start_state;state.is_diff=True;js=state.joint_state;js.name=list(measured['names']);js.position=list(measured['positions'])
    js.velocity=list(measured['velocities']);js.header.stamp.sec,js.header.stamp.nanosec=divmod(measured['stamp_ns'],10**9)
    request.velocity_scaling=request.acceleration_scaling=.15
    m=MotionPlanRequest(group_name='panda_arm',planner_id='RRTConnectkConfigDefault',pipeline_id='ompl',num_planning_attempts=1,
                        allowed_planning_time=5.,max_velocity_scaling_factor=.15,max_acceleration_scaling_factor=.15,start_state=deepcopy(state))
    g=Constraints(name='outside_pregrasp_joint_goal')
    for n,pos in zip(ARM,arm(pre),strict=True):
        g.joint_constraints.append(JointConstraint(joint_name=n,position=float(pos),tolerance_above=.0005,tolerance_below=.0005,weight=1.))
    m.goal_constraints=[g];request.motion_plan_request=m
    report=dict(snapshot_id=base['snapshot_id'],local_sha256=digest(local/'result.json'),admission_sha256=base['admission_sha256'],
                measured_joint_stamp_ns=measured['stamp_ns'],binary_sha256=digest(binary),steps=[],physical_trials_added=0,
                controller_commands=0,qualification=False,connected_lift=False)
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for k in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(k,None)
    def probe(call):
        def check(q,label):
            ans=call(q,label,prediction='ik')
            err=prediction_response_errors(q,ans,scope)
            report['steps'].append(dict(step=label,valid=ans.valid,fraction=ans.fraction,reason=ans.reason,errors=err))
            require(scene_snapshot(ans.source_scope)==scope,'private source changed')
            if ans.valid:require(not err,'unverified service success')
            return ans
        ans=check(request,'entry')
        if not ans.valid:return
        jt=ans.trajectory.joint_trajectory
        start=dict(zip(js.name,js.position,strict=True))
        require(list(jt.joint_names)==ARM and max(abs(start[n]-v) for n,v in zip(ARM,jt.points[0].positions,strict=True))<1e-6,
                'entry did not use measured start')
        report['entry_timing']=metrics(ans.trajectory)
        entered=advance_predicted_state(request.start_state,ans.trajectory)
        terminal=dict(zip(entered.joint_state.name,entered.joint_state.position,strict=True))
        report['entry_endpoint_error_rad']=max(abs(terminal[k]-p) for k,p in zip(ARM,arm(pre),strict=True))
        require(report['entry_endpoint_error_rad']<=.0005,'entry goal not satisfied')
        sys.path.insert(0,str(ROOT/'artifacts/runs/coupled_clearance_fk_20261118'));import endpoint_fk
        require(digest(Path(endpoint_fk.__file__))==base['fk_sha256'],'FK changed')
        fk=endpoint_fk.EndpointFk(params['payload_prediction_server']['ros__parameters']['robot_description'])
        xyzq=fk.pose([terminal[k] for k in ARM]);target=Pose()
        for k,v in zip('xyz',xyzq[:3],strict=True):setattr(target.position,k,v)
        for k,v in zip('xyzw',xyzq[3:],strict=True):setattr(target.orientation,k,v)
        held=deepcopy(entered)
        # Sample the pre-contact width change at fixed arm posture; never reuse an IK answer as a new start.
        for j in range(11):
            q=deepcopy(pre);q.phase='READY_WORLD';q.payload=deepcopy(obj);q.start_state=deepcopy(entered)
            q.waypoints=[target];q.velocity_scaling=q.acceleration_scaling=.1
            for n in ('panda_finger_joint1','panda_finger_joint2'):
                q.start_state.joint_state.position[js.name.index(n)]=terminal[n]+j/10*(.035-terminal[n])
            ans=check(q,f'width_{j:02}')
            if not ans.valid:return
            held=deepcopy(q.start_state)
        for label,dest,phase in [('approach',grasp,'APPROACH_WORLD'),('lift',highest,'ATTACHED_LIFT')]:
            cart=deepcopy(dest);cart.mode=1;cart.phase=phase;cart.source_phase='READY_WORLD'
            cart.max_step=.005;cart.velocity_scaling=cart.acceleration_scaling=.1
            cart.start_state=deepcopy(held)
            if label=='approach':cart.payload=deepcopy(obj)
            else:cart.start_state.attached_collision_objects=deepcopy(dest.start_state.attached_collision_objects)
            ans=check(cart,label)
            if not ans.valid or ans.fraction!=1.:return
            held=advance_predicted_state(cart.start_state,ans.trajectory)
            if label=='approach':
                sample=deepcopy(grasp);ps=dict(zip(held.joint_state.name,held.joint_state.position,strict=True));arm(sample,[ps[n] for n in ARM])
                save_request(out,'0',sample)
                tool=ROOT/'artifacts/runs/transfer_spline_offline_build_20261115/check_loaded_endpoint'
                closure=grade(checker(tool,file.resolve(),out,['0 1'],'--closure-sweep','arrival'))
                report['arrival_closure']=dict(passed=closure['passed'],reasons=closure['reasons'],samples=len(closure['samples']))
                if not closure['passed']:return
                held=deepcopy(sample.start_state)
        end=deepcopy(highest);end.start_state=held
        report['generated_lift_end_sha256']=save_request(out,'lift_end',end);report['connected_lift']=True
    replay(out,binary,file,scene,None,None,projection_probe=probe)
    atomic(out/'result.json',report);print(report,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('capture','local','output'):p.add_argument(k,type=Path)
    a=p.parse_args();run(*(d.resolve() for d in (a.capture,a.local,a.output)))
