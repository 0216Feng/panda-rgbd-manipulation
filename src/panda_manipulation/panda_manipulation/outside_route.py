"""Generate and scene-check a fresh connected stock route, never a stored command."""
from copy import deepcopy
from types import SimpleNamespace
import re
from hashlib import sha256
import json
import numpy as np
from .ik_consistency import ARM,FINGERS,source_position_domains
from .outside_grasp import CLEAR_PALM,PITCHED,release_branches
from .outside_connection import connect,section,time_section

SERVICE='/verify_outside_cartesian_segment'
POLICY='checked_release_connected_stock_v1'
DERIVATIVE_REFUSAL=r'transfer spline (velocity|acceleration|jerk) bound not proved at segment [0-9]+ joint panda_joint[1-7]'
CARRY_STEPS=tuple(f'cartesian_pre_place_transfer_stage_{i}_of_4' for i in range(1,5))


def path_hash(path):
    from rosidl_runtime_py.convert import message_to_ordereddict
    return sha256(json.dumps(message_to_ordereddict(path),sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def flat(p):
    if p['frame_id']!='panda_link0':raise ValueError('outside target must use Panda base frame')
    return np.array([p['position'][k] for k in 'xyz']+[p['orientation'][k] for k in 'xyzw'])


def pose(v):
    return dict(frame_id='panda_link0',position=dict(zip('xyz',map(float,v[:3]),strict=True)),
                orientation=dict(zip('xyzw',map(float,v[3:]),strict=True)))


def positions(js):
    if len(js.name)!=9 or set(js.name)!=set(ARM+FINGERS):raise ValueError('outside start requires all nine joints')
    values=dict(zip(js.name,js.position,strict=True));return np.array([values[n] for n in ARM])


def joint_limits():
    from moveit_configs_utils import MoveItConfigsBuilder
    p=MoveItConfigsBuilder('panda',package_name='moveit_resources_panda_moveit_config').joint_limits().to_moveit_configs().joint_limits
    limits=p['robot_description_planning']['joint_limits']
    return np.array([[limits[n][k] for k in ('max_velocity','max_acceleration','max_jerk')] for n in ARM])


class Model:
    def __init__(self,node):
        from panda_manipulation_cpp.endpoint_fk import EndpointFk
        xml=node.get_parameter('admission_fk_xml').value
        if sha256(xml.encode()).hexdigest()!=node.start_scene_admission['robot_description_sha256']:
            raise ValueError('outside route model not bound to task')
        self.fk=EndpointFk(xml);d=source_position_domains(xml)
        self.release_midpoints=getattr(node,'outside_release_midpoints',False)
        self.lo,self.hi=(np.array(d[k]) for k in ('lower_bounds','upper_bounds'))
        self.limits=joint_limits()

    def route(self,start,goal,branch,*,measured):
        g=flat(goal)
        chosen=[b for b in release_branches(g,self.lo,self.hi,self.release_midpoints) if [b.wrist_index,b.branch]==list(branch)]
        if len(chosen)!=1:raise ValueError('release branch unavailable on the current payload')
        carry,down=connect(self.fk,start,chosen[0].joints,g,.12,self.lo,self.hi,calibrated=measured)
        high=g.copy();high[2]+=.12
        return (time_section(self.fk,carry,high,self.limits,descent=False,calibrated=measured)+
                time_section(self.fk,down,g,self.limits,descent=True))


def model(node):
    if getattr(node,'outside_model',None) is None:node.outside_model=Model(node)
    return node.outside_model


def verify(node,state,payload,phase,path,target,report,complete,failed):
    from moveit_msgs.msg import GenericTrajectory
    from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
    from .payload_prediction import prediction_request,call_prediction
    node.computation_budget.check()
    req=prediction_request(node,state,payload,phase,Query.Request.CARTESIAN)
    stamped=node.to_pose_stamped(pose(target));req.header=stamped.header;req.waypoints=[stamped.pose]
    req.max_step=.001;req.velocity_scaling=.03 if phase=='ATTACHED_TRANSFER' else .01
    req.acceleration_scaling=.02 if phase=='ATTACHED_TRANSFER' else .01
    ref=GenericTrajectory();ref.joint_trajectory=[path];req.motion_plan_request.reference_trajectories=[ref]
    call_prediction(node,req,report,complete,failed,outside_segment=True)


def nominal(trial):
    from .loaded_path_precheck import advance_predicted_state
    node=trial.node
    try:
        m=model(node);node.computation_budget.check()
        seed=trial.outside_release_seed
        candidates=release_branches(flat(trial.place),m.lo,m.hi,m.release_midpoints)
        b,=[v for v in candidates if np.max(np.abs(np.array(v.joints)-seed))<1e-8]
        key=[b.wrist_index,b.branch];rows=m.route(positions(trial.state.joint_state),trial.place,key,measured=False)
    except (ValueError,KeyError,TypeError,RuntimeError,np.linalg.LinAlgError) as e:
        trial.reject(trial.record('transfer'),'outside connection: '+str(e));return
    trial.candidate['outside_release_branch']=key
    transfer=trial.record('transfer');transfer.update(outside_parts=[],release_branch=key,joint_path_length_rad=0.)
    def step(i):
        try:
            path,target,duration,length=rows[i];desc=i>=4;phase='ATTACHED_DESCENT' if desc else 'ATTACHED_TRANSFER'
            r=trial.record(f'descent_{i-3}') if desc else {}
            if not desc:transfer['outside_parts'].append(r)
            r.update(duration_s=duration,joint_path_length_rad=length,success=False,executed=False)
            def ok(response):
                # MoveIt can re-express a primitive pose in the object frame. Keep the
                # admitted payload message fixed and advance only the validated joints.
                advanced=advance_predicted_state(trial.state,response.trajectory)
                if np.max(abs(positions(advanced.joint_state)-positions(response.solution.joint_state)))>1e-8:
                    node.finish_failed('outside response endpoint differs from checked path');return
                trial.state=advanced;r['success']=True
                if not desc:
                    transfer['private_prediction_sequence']=r['private_prediction_sequence']
                    transfer['joint_path_length_rad']+=length
                    transfer['success']=i==3
                if i==9:trial.release()
                else:step(i+1)
            verify(node,trial.state,trial.state.attached_collision_objects[0].object,phase,path,target,r,ok,
                   lambda why:trial.reject(r if desc else transfer,why))
        except (ValueError,KeyError,TypeError,RuntimeError) as e:node.finish_failed('outside segment admission: '+str(e))
    step(0)


def owned(node):
    from moveit_msgs.msg import AttachedCollisionObject
    from rosidl_runtime_py.set_message import set_message_fields
    from .payload_contact_session import ros_scene_fields
    from .velocity_limited_descent import measured_state
    from .attachment_calibration import event_errors
    from .shared_payload_contact import phase_errors
    s=node.payload_contact_session
    if s.busy or s.phase not in ('ATTACHED_TRANSFER','ATTACHED_DESCENT') or phase_errors(s.expected,s.phase):
        raise ValueError('outside command requires a verified stationary held phase')
    event,=[e for e in s.events if 'calibration' in e]
    if event_errors(event) or event['calibration']['measured_object_in_hand_pose']!=node.candidate['object_in_hand_pose']:
        raise ValueError('outside command lost calibrated attachment')
    state,fb=measured_state(node);obj,=ros_scene_fields(s.expected)['robot_state']['attached_collision_objects']
    body=AttachedCollisionObject();set_message_fields(body,obj);state.attached_collision_objects=[body]
    return state,body.object,fb


def live_step(node,step,key,done):
    if getattr(node,'settled_transfer_handoff',False):
        from .outside_handoff import await_owned
        return await_owned(node,step,lambda:owned(node),lambda captured:_live_step(node,step,key,done,captured))
    return _live_step(node,step,key,done)


def _live_step(node,step,key,done,captured=None):
    from concurrent.futures import Future
    try:
        state,obj,fb=captured if captured is not None else owned(node)
        m=model(node);q=positions(state.joint_state);c=node.candidate
        if c['shared_grasp_policy']!=(PITCHED if getattr(node,'stock_pitch_compensation',False) else CLEAR_PALM):raise ValueError('wrong live outside candidate')
        desc=step.startswith('cartesian_place_descent_stage_')
        i=(node.place_descent_stage_index+4) if desc else node.pre_place_transfer_stage_index
        if i==0:
            node.computation_budget.check()
            node.outside_live_rows=m.route(q,c['place_pose'],c['outside_release_branch'],measured=True)
        rows=node.outside_live_rows
        old,target,_,_=rows[i]
        if np.max(abs(q-np.array(old.points[0].positions)))>.005:raise ValueError('outside live stage start drift exceeds .005 rad')
        if np.linalg.norm(flat(c[key])[:3]-target[:3])>.001:raise ValueError('outside live target position differs')
        goal=pose(target);c[key]=goal
        sec=section(m.fk,q,target,old.points[-1].positions[6],m.lo,m.hi,calibrated=not desc)
        (path,_,duration,length),=time_section(m.fk,sec,target,m.limits,descent=desc,single=True,calibrated=not desc)
        if np.max(np.abs(np.array(path.points[-1].positions)-old.points[-1].positions))>1e-5:
            raise ValueError('outside measured regeneration changed terminal branch')
        report=dict(step=step,feedback=fb,release_branch=c['outside_release_branch'],duration_s=duration,length_rad=length)
        node.outside_live_events.append(report)
        if not desc and (sum(r['duration_s'] for r in node.outside_live_events)>30. or sum(r['length_rad'] for r in node.outside_live_events)>4.5):
            raise ValueError('regenerated carry exceeds total time/length bound')
        node.outside_pending[step]=(state,obj,target,path)
        def ok(response):
            f=Future();f.set_result(SimpleNamespace(fraction=response.fraction,error_code=response.error_code,
                solution=response.trajectory,start_state=state))
            node.on_cartesian_result(f,step,key,done)
        verify(node,state,obj,node.payload_contact_session.phase,path,target,report,ok,node.finish_failed)
    except (ValueError,KeyError,TypeError,RuntimeError,IndexError,np.linalg.LinAlgError) as e:
        node.finish_failed('outside live route: '+str(e))


def _carry_prefix_durations(prefix,step):
    if [r['step'] for r in prefix]!=list(CARRY_STEPS[:CARRY_STEPS.index(step)]):
        raise ValueError('carry reservation requires the ordered commanded prefix')
    return [r['outside_final_duration_s'] for r in prefix]


def final_check(node,step,trajectory,event,ready,failed):
    from .velocity_limited_descent import measured_state,verify_start
    from .start_scene_admission import JointReadbackError
    from .shared_arm_timing import trajectory_digest
    try:
        state,obj,target,proposal=node.outside_pending.pop(step)
        carry=node.payload_contact_session.phase=='ATTACHED_TRANSFER'
        carry_prefix=[r for r in node.arm_timing_events if r.get('controller_commanded') and
                      r['step'].startswith('cartesian_pre_place_transfer_stage_')]
        spent=sum(r.get('outside_final_duration_s',0.) for r in carry_prefix)
        remaining=30.-spent if carry else 15.
        from .carry_time_law import time_ns
        report=event.setdefault('outside_final_check',{})
        event['outside_canonical_sha256']=trajectory_digest(trajectory)
        scheduled=trajectory
        def accepted(response):
            nonlocal scheduled
            try:
                if getattr(node,'enable_held_dispatch',False):
                    checked=trajectory_digest(response.trajectory)
                    if checked!=trajectory_digest(scheduled):
                        raise ValueError('held dispatch trajectory differs from final collision-checked reference')
                    if carry and getattr(node,'slow_checked_carry',False) and 'outside_carry_slowdown' not in event:
                        from pathlib import Path
                        from rclpy.serialization import serialize_message
                        from .outside_time_law import checked_carry_slowdown
                        delayed,proof=checked_carry_slowdown(scheduled,model(node).limits*[.03,.02,1.],remaining)
                        directory=Path(node.get_parameter('outside_timing_directory').value)
                        if not directory.is_absolute() or not directory.is_dir():raise ValueError('missing outside timing directory')
                        proof['prior_check']=deepcopy(report)
                        for label,msg in [('rate-original',scheduled),('rate-slower',delayed)]:
                            f=directory/(step+'-'+label+'.cdr');raw=serialize_message(msg)
                            with f.open('xb') as stream:stream.write(raw)
                            proof[label]=dict(file=f.name,raw_sha256=sha256(raw).hexdigest(),fields_sha256=trajectory_digest(msg))
                        event['outside_carry_slowdown']=proof
                        scheduled=delayed
                        verify(node,state,obj,node.payload_contact_session.phase,scheduled.joint_trajectory,target,report,accepted,failed)
                        return
                    event.update(outside_final_trajectory_sha256=checked,
                                 outside_final_duration_s=time_ns(scheduled.joint_trajectory.points[-1])*1e-9)
                    # Register the checked command. The action layer still has to seal a fresh hold before sending.
                    ready(scheduled)
                    return
                if carry and getattr(node,'diagnose_late_held_state',False):
                    from .late_held_diagnostic import STEP,capture
                    if step==STEP:
                        event['outside_final_trajectory_sha256']=trajectory_digest(response.trajectory)
                        event['outside_final_duration_s']=time_ns(scheduled.joint_trajectory.points[-1])*1e-9
                        capture(node,event,scheduled.joint_trajectory.points[0].positions,failed)
                        return
                try:
                    _,fb=measured_state(node)
                except JointReadbackError as e:
                    if e.witness is not None:
                        from time import monotonic_ns
                        event.update(joint_refusal=e.witness,passive_refusal_monotonic_ns=monotonic_ns())
                    raise
                verify_start(fb,scheduled.joint_trajectory.points[0].positions)
                event['outside_final_trajectory_sha256']=trajectory_digest(response.trajectory)
                event['outside_final_duration_s']=time_ns(scheduled.joint_trajectory.points[-1])*1e-9
                event['outside_before_dispatch_feedback']=fb
                ready(scheduled)
            except (ValueError,TypeError,KeyError,OSError,RuntimeError) as e:failed(str(e))
        def refused(why):
            nonlocal scheduled
            from .outside_time_law import BOUNDARY,half_rate_boundary
            half=(getattr(node,'settled_transfer_handoff',False) and carry and why==BOUNDARY)
            if not half and not re.fullmatch(DERIVATIVE_REFUSAL,why):
                failed(why);return
            try:
                if half:
                    from pathlib import Path
                    from rclpy.serialization import serialize_message
                    envelope=getattr(node,'bound_transfer_derivatives',False)
                    if envelope:
                        from .outside_time_law import bounded_boundary,reserved_boundary
                        budget_fit=(getattr(node,'fixed_pad_diagnostic',False) and getattr(node,'enable_held_dispatch',False))
                        caps=model(node).limits*[.03,.02,1.]
                        if getattr(node,'outside_transfer_reservation',None):
                            scheduled,proof=reserved_boundary(trajectory,caps,_carry_prefix_durations(carry_prefix,step))
                        else:
                            scheduled,proof=bounded_boundary(trajectory,caps,remaining,
                                                             allow_budget_fit=budget_fit,allow_short_tail=budget_fit)
                    else:scheduled,proof=half_rate_boundary(trajectory,remaining)
                    directory=Path(node.get_parameter('outside_timing_directory').value)
                    if not directory.is_absolute() or not directory.is_dir():raise ValueError('missing outside timing directory')
                    proof.update(reason=why,original_check=deepcopy(report))
                    for label,msg in [('canonical',trajectory),('final' if envelope else 'half',scheduled)]:
                        f=directory/(step+'-'+label+'.cdr');raw=serialize_message(msg)
                        with f.open('xb') as stream:stream.write(raw)
                        proof[label]=dict(file=f.name,raw_sha256=sha256(raw).hexdigest(),fields_sha256=trajectory_digest(msg))
                    event['outside_boundary_envelope' if envelope else 'outside_half_rate']=proof
                elif getattr(node,'outside_shape_timing',False):
                    from .outside_time_law import shape_bound
                    from rclpy.serialization import serialize_message
                    from pathlib import Path
                    from moveit_msgs.msg import RobotTrajectory
                    scheduled=RobotTrajectory(joint_trajectory=deepcopy(proposal))
                    proof=shape_bound(trajectory,scheduled)
                    dur=time_ns(proposal.points[-1])*1e-9
                    if dur>remaining:raise ValueError('shape-equivalent schedule exceeds remaining allowance')
                    directory=Path(node.get_parameter('outside_timing_directory').value)
                    if not directory.is_absolute() or not directory.is_dir():raise ValueError('outside timing evidence directory missing')
                    proof.update(reason=why,original_check=deepcopy(report),duration_s=dur,remaining_s=remaining)
                    for label,msg in [('canonical',trajectory),('proposal',scheduled)]:
                        file=directory/(step+'-'+label+'.cdr');raw=serialize_message(msg)
                        with file.open('xb') as f:f.write(raw)
                        proof[label]=dict(file=file.name,raw_sha256=sha256(raw).hexdigest(),fields_sha256=trajectory_digest(msg))
                    event['outside_shape_time_law']=proof
                else:
                    from .outside_time_law import dilate
                    caps=model(node).limits*([.03,.02,1.] if carry else [.01,.01,1.])
                    scheduled,proof=dilate(trajectory,caps,remaining)
                    proof.update(reason=why,original_check=deepcopy(report),canonical_sha256=event['outside_canonical_sha256'],
                                 proposed_sha256=trajectory_digest(scheduled))
                    event['outside_dilation']=proof
                verify(node,state,obj,node.payload_contact_session.phase,scheduled.joint_trajectory,target,report,accepted,failed)
            except (ValueError,KeyError,RuntimeError,TypeError,OSError) as e:
                from rosidl_runtime_py.convert import message_to_ordereddict
                event['outside_refused_timing']=dict(original_check=deepcopy(report),reason=why,refusal=str(e),
                    canonical=message_to_ordereddict(trajectory.joint_trajectory),
                    generated=message_to_ordereddict(proposal),remaining_s=remaining)
                failed(str(e))
        if time_ns(trajectory.joint_trajectory.points[-1])*1e-9>remaining:raise ValueError('canonical timing exceeds remaining stage budget')
        verify(node,state,obj,node.payload_contact_session.phase,trajectory.joint_trajectory,target,report,accepted,refused)
    except (ValueError,TypeError,KeyError,RuntimeError) as e:failed(str(e))


def verify_nominal(checks,events):
    """Require ten acknowledged private segments with one owner and a continuous joint chain."""
    transfer,=[r for r in checks if r['stage']=='transfer']
    desc=[r for r in checks if r['stage'].startswith('descent_')]
    parts=transfer['outside_parts']+desc
    if len(transfer['outside_parts'])!=4 or [r['stage'] for r in desc]!=[f'descent_{i}' for i in range(1,7)]:
        raise ValueError('outside nominal segment inventory differs')
    owner=previous=last=None
    for i,r in enumerate(parts):
        seq=r['private_prediction_sequence'];e=events[seq-1];proof=e['outside_reference']
        if (type(seq) is not int or seq<1 or e['sequence']!=seq or previous is not None and seq<=previous or
                e['service']!=SERVICE or e['phase']!=('ATTACHED_TRANSFER' if i<4 else 'ATTACHED_DESCENT') or
                e['source_phase']!='APPROACH_WORLD' or e['fraction']!=1. or e['errors'] or
                e['source_validation_errors'] or not e['source_acquisition_report']['valid'] or
                e['service_reason']!='outside reference spline verified; not executed' or
                proof['fields_sha256']!=proof['returned_sha256'] or e['executed'] is not False or r['success'] is not True):
            raise ValueError('unverified outside segment')
        state=e['request']['start_state']['joint_state'];q=positions(SimpleNamespace(**state))
        first=np.asarray(proof['first']);end=np.asarray(proof['last'])
        if (first.shape!=(7,) or end.shape!=(7,) or not np.isfinite([*first,*end,*q]).all() or
                np.max(abs(first-q))>1e-8 or last is not None and np.max(abs(first-last))>1e-8 or
                owner is not None and owner!=(e['source_scene_event_sequence'],e['request']['payload'])):
            raise ValueError('outside segment joint or ownership discontinuity')
        owner=(e['source_scene_event_sequence'],e['request']['payload']);previous=seq;last=end
    if transfer['private_prediction_sequence']!=transfer['outside_parts'][-1]['private_prediction_sequence']:
        raise ValueError('outside transfer did not bind its last verified segment')


def replay_checked_slowdown(task,action,events,final,directory):
    from pathlib import Path
    from moveit_msgs.msg import RobotTrajectory
    from rclpy.serialization import deserialize_message
    from .outside_time_law import checked_carry_slowdown
    from .shared_arm_timing import trajectory_digest

    proof=action['outside_carry_slowdown']
    seq=proof['prior_check']['private_prediction_sequence'];prior=events[seq-1]
    def scope(event):
        request=event['request']
        return dict(request,header={'frame_id':request['header']['frame_id']},
                    motion_plan_request=dict(request['motion_plan_request'],reference_trajectories=[]))
    if (directory is None or seq<1 or seq!=prior['sequence'] or seq>=final['sequence']
            or prior['service']!=SERVICE or prior['errors'] or scope(prior)!=scope(final)
            or prior['source_expected']!=action['source_expected']
            or final['outside_clearance']['minimum_m']<.005 or not np.isfinite(final['outside_clearance']['minimum_m'])):
        raise ValueError('declared carry slowdown does not share the original checked scene and request')
    msgs=[]
    for label in ('rate-original','rate-slower'):
        artifact=proof[label];name=action['step']+'-'+label+'.cdr'
        if artifact['file']!=name or Path(name).name!=name:raise ValueError('slow carry sidecar name differs')
        raw=(Path(directory)/name).read_bytes();msg=deserialize_message(raw,RobotTrajectory)
        if sha256(raw).hexdigest()!=artifact['raw_sha256'] or trajectory_digest(msg)!=artifact['fields_sha256']:
            raise ValueError('slow carry sidecar changed')
        msgs.append(msg)
    spent=sum(r.get('outside_final_duration_s',0.) for r in task['arm_timing_events'] if r['sequence']<action['sequence']
              and r.get('controller_commanded') and r['step'].startswith('cartesian_pre_place_transfer_stage_'))
    slower,derived=checked_carry_slowdown(msgs[0],joint_limits()*[.03,.02,1.],30.-spent)
    if (msgs[1]!=slower or any(proof[k]!=v for k,v in derived.items())
            or path_hash(msgs[0].joint_trajectory)!=prior['outside_reference']['returned_sha256']
            or prior['outside_reference']['fields_sha256']!=prior['outside_reference']['returned_sha256']
            or path_hash(msgs[1].joint_trajectory)!=final['outside_reference']['returned_sha256']
            or proof['rate-slower']['fields_sha256']!=action['execution_trajectory_sha256']
            or abs(derived['final_ns']*1e-9-action['outside_final_duration_s'])>1e-9):
        raise ValueError('slower carry command does not independently preserve geometry and the declared rate')
    return prior,dict(action,execution_trajectory_sha256=proof['rate-original']['fields_sha256'])


def readback_errors(task,directory=None):
    try:
        if task['online_outside_connection'] is not True:raise ValueError('outside connection not active')
        from .outside_time_law import TRANSFER_RESERVATION
        reservation=task.get('outside_transfer_reservation')
        if ('outside_transfer_reservation' in task and
                (reservation!=TRANSFER_RESERVATION or task.get('slow_checked_carry') or
                 not all(task.get(key) is True for key in ('fixed_pad_diagnostic','enable_held_dispatch',
                                                          'settled_transfer_handoff','bound_transfer_derivatives')))):
            raise ValueError('outside transfer reservation lacks guarded pad scope')
        if task.get('settled_transfer_handoff'):
            from .outside_handoff import replay_handoffs
            replay_handoffs(task)
        events=task['private_prediction_events']
        if task.get('outside_release_midpoints') and task.get('outside_branch_receipt'):
            from .admission_model import installed_descriptions
            from .finger_contact_geometry import task_contact_profile
            from .outside_grasp import branch_queue,retry_release_seed
            profile=task_contact_profile(task)
            candidates,receipt=branch_queue(task['shared_grasp_contract'],task['start_scene_admission'],
                installed_descriptions(profile)[0],center_stock=True,clear_palm=True,release_midpoints=True,
                pitched=task.get('stock_pitch_compensation',False),contact_profile=profile)
            if json.dumps(receipt,sort_keys=True)!=json.dumps(task['outside_branch_receipt'],sort_keys=True):
                raise ValueError('bounded release inventory differs')
            seeds={c['candidate_id']:c['outside_release_seeds'] for c in candidates}
            for row in task['grasp_candidate_prevalidation_results']:
                obs=row.get('place_endpoint_checks',[])
                if not obs:continue
                options=seeds[row['candidate_id']]
                if len(obs)>len(options):raise ValueError('release budget exceeded')
                for i,r in enumerate(obs):
                    seq=r['private_prediction_sequence'];e=events[seq-1]
                    q=positions(SimpleNamespace(**e['request']['start_state']['joint_state']))
                    if (seq<1 or e['sequence']!=seq or e['source_phase']!='APPROACH_WORLD' or e['phase']!='ATTACHED_DESCENT'
                            or r['seed_index']!=i or r['executed'] is not False or e['executed'] is not False
                            or not np.allclose(q,options[i],rtol=0.,atol=1e-8)):
                        raise ValueError('bounded release IK seed does not replay')
                    attempt=r.get('suffix_attempt')
                    if attempt:
                        if (attempt['executed'] is not False or attempt['seed_index']!=i or
                                (i+1<len(obs) and (attempt['passed'] or not retry_release_seed(attempt['reason'],i,len(options))))):
                            raise ValueError('invalid nominal suffix retry')
                        if attempt['passed']:verify_nominal(attempt['checks'],events)
        for row in task['grasp_candidate_prevalidation_results']:
            checks=row.get('loaded_path_checks',[])
            if row.get('loaded_path_valid') is True:verify_nominal(checks,events)
        live=task['outside_live_events'];sent=[]
        for action in task['arm_timing_events']:
            if not action['step'].startswith(('cartesian_pre_place_transfer_stage_','cartesian_place_descent_stage_')) or not action['controller_commanded']:continue
            seq=action['outside_final_check']['private_prediction_sequence'];e=events[seq-1]
            if (seq!=e['sequence'] or e.get('service')!=SERVICE or e['source_phase']!=action['phase'] or
                    e['phase']!=action['phase'] or e['errors'] or e['source_expected']!=action['source_expected'] or
                    e['outside_reference']['fields_sha256']!=e['outside_reference']['returned_sha256'] or
                    action['outside_final_trajectory_sha256']!=action['retimed_trajectory_sha256'] or
                    action['execution_trajectory_sha256']!=action['outside_final_trajectory_sha256']):
                raise ValueError('controller command not bound to final checked outside segment')
            expect_slow=task.get('slow_checked_carry',False) and action['phase']=='ATTACHED_TRANSFER'
            if expect_slow!=('outside_carry_slowdown' in action):
                raise ValueError('declared carry-rate comparison differs from dispatched policy')
            if expect_slow:
                e,action=replay_checked_slowdown(task,action,events,e,directory)
            if 'outside_half_rate' in action or 'outside_boundary_envelope' in action:
                from pathlib import Path
                from rclpy.serialization import deserialize_message
                from moveit_msgs.msg import RobotTrajectory
                from .outside_time_law import BOUNDARY,half_rate_boundary
                from .shared_arm_timing import trajectory_digest
                envelope='outside_boundary_envelope' in action
                if envelope is not task.get('bound_transfer_derivatives',False) or ('outside_half_rate' in action)==envelope:
                    raise ValueError('boundary time-law profile differs')
                proof=action['outside_boundary_envelope' if envelope else 'outside_half_rate'];prior=events[proof['original_check']['private_prediction_sequence']-1]
                # The service header is stamped anew; the captured joint feedback header must not change.
                def same_scope(r):return dict(r,header={'frame_id':r['header']['frame_id']})
                if (not task.get('settled_transfer_handoff') or directory is None or action['phase']!='ATTACHED_TRANSFER' or
                        prior['phase']!=action['phase'] or prior['source_phase']!=action['phase'] or same_scope(prior['request'])!=same_scope(e['request']) or
                        prior['source_expected']!=e['source_expected'] or prior['service']!=SERVICE or
                        prior['source_validation_errors'] or prior['source_acquisition_report']['failure_stage']!='path_validation' or
                        prior['sequence']>=seq or prior['source_acquisition_report']['valid'] or prior['errors']!=[BOUNDARY] or proof['reason']!=BOUNDARY):
                    raise ValueError('half-rate refusal or ownership does not replay')
                msgs=[]
                label_final='final' if envelope else 'half'
                for label in ('canonical',label_final):
                    v=proof[label];name=action['step']+'-'+label+'.cdr'
                    if v['file']!=name or Path(name).name!=name:raise ValueError('half-rate sidecar name differs')
                    raw=(Path(directory)/name).read_bytes();msg=deserialize_message(raw,RobotTrajectory)
                    if sha256(raw).hexdigest()!=v['raw_sha256'] or trajectory_digest(msg)!=v['fields_sha256']:
                        raise ValueError('half-rate sidecar changed')
                    msgs.append(msg)
                carry_prefix=[a for a in task['arm_timing_events'] if a['sequence']<action['sequence'] and
                              a.get('controller_commanded') and a['step'].startswith('cartesian_pre_place_transfer_stage_')]
                left=30.-sum(a.get('outside_final_duration_s',0.) for a in carry_prefix)
                if envelope:
                    from .outside_time_law import BUDGET_FIT,SHORT_TAIL,bounded_boundary,reserved_boundary
                    budget_fit=proof['policy']==BUDGET_FIT
                    remesh=proof['policy']==SHORT_TAIL
                    if (budget_fit or remesh) and not (task.get('fixed_pad_diagnostic') is True and task.get('enable_held_dispatch') is True):
                        raise ValueError('bounded boundary timing lacks guarded pad scope')
                    caps=joint_limits()*[.03,.02,1.]
                    if ('reservation' in proof)!=(reservation is not None):
                        raise ValueError('outside boundary timing reservation differs from task policy')
                    if reservation is not None:
                        slower,report=reserved_boundary(msgs[0],caps,_carry_prefix_durations(carry_prefix,action['step']))
                    else:
                        slower,report=bounded_boundary(msgs[0],caps,left,
                                                       allow_budget_fit=budget_fit,allow_short_tail=remesh)
                else:slower,report=half_rate_boundary(msgs[0],left)
                from .velocity_limited_descent import verify_start
                verify_start(action['outside_before_dispatch_feedback'],slower.joint_trajectory.points[0].positions)
                if action['step'] not in {r['step'] for r in live}:raise ValueError('half-rate handoff evidence missing')
                if (slower!=msgs[1] or any(proof[k]!=v for k,v in report.items()) or
                        not np.isfinite(e['outside_clearance']['minimum_m']) or e['outside_clearance']['minimum_m']<.005 or
                        e['outside_clearance']['samples']!=2*report['knots']-1 or
                        path_hash(msgs[0].joint_trajectory)!=prior['outside_reference']['fields_sha256'] or
                        path_hash(msgs[1].joint_trajectory)!=e['outside_reference']['returned_sha256'] or
                        proof['canonical']['fields_sha256']!=action['outside_canonical_sha256'] or
                        proof[label_final]['fields_sha256']!=action['execution_trajectory_sha256']):
                    raise ValueError('half-rate final command or time law differs')
            elif 'outside_shape_time_law' in action:
                from .outside_time_law import shape_bound
                from .shared_arm_timing import trajectory_digest
                from rclpy.serialization import deserialize_message
                from moveit_msgs.msg import RobotTrajectory
                from pathlib import Path
                proof=action['outside_shape_time_law'];msgs=[]
                if directory is None or task.get('outside_shape_timing') is not True:raise ValueError('unbound shape comparison')
                prior=events[proof['original_check']['private_prediction_sequence']-1]
                if (not re.fullmatch(DERIVATIVE_REFUSAL,proof['reason']) or prior['errors']!=[proof['reason']] or
                        prior['source_expected']!=e['source_expected'] or prior['sequence']>=seq or
                        prior['source_acquisition_report']['valid'] or prior['service']!=SERVICE):
                    raise ValueError('outside canonical refusal evidence differs')
                for label in ('canonical','proposal'):
                    v=proof[label]
                    if v['file']!=action['step']+'-'+label+'.cdr' or Path(v['file']).name!=v['file']:raise ValueError('outside sidecar name differs')
                    raw=(Path(directory)/v['file']).read_bytes();msg=deserialize_message(raw,RobotTrajectory)
                    if sha256(raw).hexdigest()!=v['raw_sha256'] or trajectory_digest(msg)!=v['fields_sha256']:
                        raise ValueError('outside time-law sidecar identity differs')
                    msgs.append(msg)
                if (any(proof[k]!=v for k,v in shape_bound(*msgs,policy=proof['policy']).items()) or proof['canonical']['fields_sha256']!=action['outside_canonical_sha256']
                        or proof['proposal']['fields_sha256']!=action['execution_trajectory_sha256'] or
                        path_hash(msgs[1].joint_trajectory)!=e['outside_reference']['returned_sha256'] or
                        path_hash(msgs[0].joint_trajectory)!=prior['outside_reference']['fields_sha256'] or
                        proof['proposal']['fields_sha256']!=action['input_trajectory_sha256'] or
                        not 0.<proof['duration_s']<=proof['remaining_s']):
                    raise ValueError('outside geometric time-law proof differs')
            elif 'outside_dilation' in action:
                d=action['outside_dilation'];prior=events[d['original_check']['private_prediction_sequence']-1]
                if (prior['sequence']>=seq or prior['service']!=SERVICE or prior['errors']!=[d['reason']] or
                        prior['source_expected']!=e['source_expected'] or d['scale']<=1. or
                        not 0.<=d['control_position_bound_rad']<=1e-9 or d['canonical_sha256']!=action['outside_canonical_sha256'] or
                        d['proposed_sha256']!=action['execution_trajectory_sha256'] or
                        abs(d['scale']*d['canonical_ns']-d['final_ns'])>.51 or d['final_ns']*1e-9>d['remaining_s']):
                    raise ValueError('outside time dilation not bound to rejected canonical path')
            elif action['outside_canonical_sha256']!=action['execution_trajectory_sha256']:
                raise ValueError('canonical timing changed without a checked dilation')
            sent.append(action['step'])
        if task['final_state']=='SUCCESS':
            expected=[f'cartesian_pre_place_transfer_stage_{i}_of_4' for i in range(1,5)]+[
                      f'cartesian_place_descent_stage_{i}_of_6' for i in range(1,7)]
            if sent!=expected or [r['step'] for r in live]!=expected:raise ValueError('outside execution coverage differs')
        return []
    except (KeyError,ValueError,IndexError,TypeError,OSError,RuntimeError) as exc:return ['outside connection: '+str(exc)]
