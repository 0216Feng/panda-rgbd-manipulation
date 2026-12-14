"""One guarded fixed lift comparison; never an acceptance profile."""
from copy import deepcopy
from hashlib import sha256
from pathlib import Path

from .carry_time_law import build_pair,time_ns,trajectory_inputs
from .command_clearance import metric_errors,response_report
from .execution_scene_readback import snapshot_errors
from .shared_arm_timing import trajectory_digest

OFF='off'
REFERENCE='reference'
SLOW='stretch_6_5'
PROFILES=(OFF,REFERENCE,SLOW)
STEP='cartesian_lift'
PHASE='ATTACHED_LIFT'
GUARD='fixed_lift_schedule_guard_v1'
PASS_REASON='fixed lift schedule actual-scene checked without retiming; not executed'


def schedules(source):
    import numpy as np
    from .outside_time_law import controls
    reference,slower,proof=build_pair(source)
    original,ts=trajectory_inputs(source)
    trial,us=trajectory_inputs(reference)
    bounds=[]
    for i in range(len(ts)-1):
        a,b=original.points[i:i+2];c,d=trial.points[i:i+2]
        old=controls(a,b,(ts[i+1]-ts[i])*1e-9)[0]
        new=controls(c,d,(us[i+1]-us[i])*1e-9)[0]
        bounds.append(float(np.max(np.abs(old-new))))
    bound=max(bounds)
    if (not np.isfinite(bound) or bound>1e-9
            or proof['maximum_reference_time_adjustment_ns']>2):
        raise ValueError('fixed lift time grid changed the original spline geometry')
    proof['reference_control_bound_rad']=bound
    return reference,slower,proof


def record_schedule(node,request,source,event,ready,failed):
    from panda_manipulation_cpp.srv import RetimeArmTrajectory
    from rclpy.serialization import serialize_message
    from .computation_budget import BudgetExceeded
    from .payload_contact_session import scene_snapshot
    from .shared_payload_contact import phase_errors

    mode=node.fixed_lift_time_profile
    try:
        if mode not in (REFERENCE,SLOW) or event['step']!=STEP or request.phase!=PHASE:
            raise ValueError('fixed lift schedule only applies to its declared phase')
        node.computation_budget.check()
        reference,slower,proof=schedules(source)
        candidate=reference if mode==REFERENCE else slower
        directory=Path(node.get_parameter('outside_timing_directory').value)
        if not directory.is_absolute() or not directory.is_dir():raise ValueError('missing timing evidence directory')
        archives={}
        for name,trajectory in (('source',source),('reference',reference),('stretch',slower)):
            f=directory/f'fixed-lift-{name}.cdr'
            raw=serialize_message(trajectory)
            with f.open('xb') as handle:handle.write(raw)
            archives[name]=dict(file=f.name,bytes_sha256=sha256(raw).hexdigest(),
                                trajectory_sha256=trajectory_digest(trajectory))
        event['fixed_lift_time_law']=dict(mode=mode,proof=proof,archives=archives,
            command_sha256=trajectory_digest(candidate),command_duration_ns=time_ns(candidate.joint_trajectory.points[-1]))
        guard=RetimeArmTrajectory.Request(arm_timing_policy=GUARD,phase=PHASE,
            command_clearance_policy='phase_world_clearance_v1',trajectory=deepcopy(candidate),
            path_constraints=deepcopy(request.path_constraints))
    except (ValueError,TypeError,KeyError,AttributeError,OSError,RuntimeError,BudgetExceeded) as error:
        failed(str(error));return

    def received(reply):
        if not node.active:return
        try:
            node.computation_budget.check()
            scope=scene_snapshot(reply.source_scope)
            clearance=response_report(reply)
            errors=snapshot_errors(event['source_expected'],scope)+phase_errors(scope,PHASE)
            errors+=metric_errors(clearance,reply.validated_samples)
            if (not reply.valid or reply.reason!=PASS_REASON or reply.arm_timing_policy!=GUARD
                    or reply.timing_phase!=PHASE or reply.timing_applied is not False
                    or (request.path_constraints.orientation_constraints and reply.path_constraints_checked is not True)
                    or not 0<=reply.wall_time_s<=6.15 or not 0<reply.validated_samples<=4096
                    or trajectory_digest(reply.trajectory)!=event['fixed_lift_time_law']['command_sha256']
                    or node.payload_contact_session.busy or node.payload_contact_session.phase!=PHASE or errors):
                raise ValueError('fixed lift exact-scene validation refused: '+reply.reason+'; '+'; '.join(errors))
            event['fixed_lift_time_law']['guard']=dict(policy=GUARD,scope=scope,clearance=clearance,
                wall_time_s=reply.wall_time_s,validated_samples=reply.validated_samples,
                command_sha256=trajectory_digest(reply.trajectory),retimed=False)
            ready(candidate)
        except (ValueError,TypeError,KeyError,AttributeError,RuntimeError,BudgetExceeded) as error:
            failed(str(error))

    node.call_place_precheck_service(node.arm_retime_client,guard,received,failed,timeout_s=7.,
                                    remove_pending_on_failure=True)


def replay(directory,task,mode):
    """Reconstruct both time laws and bind the command and its original scene proof."""
    from moveit_msgs.msg import RobotTrajectory
    from rclpy.serialization import deserialize_message
    from .shared_payload_contact import phase_errors
    if mode not in (REFERENCE,SLOW) or task.get('fixed_lift_time_profile')!=mode:
        raise ValueError('fixed lift capture mode differs')
    event,=[e for e in task['arm_timing_events'] if e['step']==STEP]
    evidence=event['fixed_lift_time_law']
    if evidence['mode']!=mode or event['phase']!=PHASE or event['controller_commanded'] is not True:
        raise ValueError('observed lift was not sent under the declared profile')
    paths={}
    for name in ('source','reference','stretch'):
        entry=evidence['archives'][name]
        if entry['file']!=f'fixed-lift-{name}.cdr':raise ValueError('unexpected lift archive path')
        raw=(directory/'outside_timing'/entry['file']).read_bytes()
        decoded=deserialize_message(raw,RobotTrajectory)
        if sha256(raw).hexdigest()!=entry['bytes_sha256'] or trajectory_digest(decoded)!=entry['trajectory_sha256']:
            raise ValueError('lift archive changed')
        paths[name]=decoded
    ref,slow,proof=schedules(paths['source'])
    if (proof!=evidence['proof'] or trajectory_digest(ref)!=trajectory_digest(paths['reference'])
            or trajectory_digest(slow)!=trajectory_digest(paths['stretch'])):
        raise ValueError('lift pair is not the declared geometry-preserving scale')
    actual=ref if mode==REFERENCE else slow
    digest=trajectory_digest(actual)
    guard=evidence['guard']
    if (digest!=evidence['command_sha256'] or digest!=guard['command_sha256']
            or digest!=event['execution_trajectory_sha256'] or guard['policy']!=GUARD
            or guard['retimed'] is not False or not 0<=guard['wall_time_s']<=6.15
            or not 0<guard['validated_samples']<=4096
            or time_ns(actual.joint_trajectory.points[-1])!=evidence['command_duration_ns']
            or snapshot_errors(event['source_expected'],guard['scope']) or phase_errors(guard['scope'],PHASE)
            or metric_errors(guard['clearance'],guard['validated_samples'])):
        raise ValueError('lift exact command or independent scene evidence differs')
    return proof,paths['source']
