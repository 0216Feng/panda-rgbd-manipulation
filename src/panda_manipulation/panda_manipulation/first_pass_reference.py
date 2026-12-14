"""Use a verified preview time law only on the same strictly monotone joint-space chord."""
import base64
import numpy as np
from rclpy.serialization import serialize_message,deserialize_message
from moveit_msgs.msg import RobotTrajectory
from .isolated_acceleration import require,check_projected
from .carry_time_law import trajectory_inputs
from .shared_arm_timing import trajectory_digest
from .projection_refusal import MAX_BYTES

SELECT_POLICY='geometry_selected_reference_v1'


def classify(reference,other):
    for traj in (reference,other):trajectory_inputs(traj,check_initial_velocity=False)
    paths=[np.array([p.positions for p in t.joint_trajectory.points]) for t in (reference,other)]
    require(reference.joint_trajectory.joint_names==other.joint_trajectory.joint_names
            and all(np.all(np.isfinite(q)) for q in paths),'joint representation differs')
    q,r=paths;start=q[0];d=q[-1]-start
    square=d@d
    require(np.isfinite(square) and square>0 and max(np.linalg.norm(q[i]-r[i]) for i in (0,-1))<1e-9,'endpoints differ')
    errors=[];monotone=True
    for points in paths:
        u=(points-start)@d/square
        require(np.all(np.isfinite(u)),'nonfinite chord coordinate')
        monotone=monotone and bool(np.all(np.diff(u)>0))
        errors.append(float(np.linalg.norm(points-start-np.outer(u,d),axis=1).max()))
    if not monotone:return 'second','nonmonotone reference',errors
    if max(errors)>=1e-9:return 'second','paths are not the same straight line',errors
    return 'first','matched monotone chord',errors


def line_error(reference,other):
    selected,reason,errors=classify(reference,other)
    require(selected=='first',reason)
    return errors



def packed(trajectory):
    raw=serialize_message(trajectory)
    require(0<len(raw)<=MAX_BYTES,'trajectory serialization outside solver bound')
    return base64.b64encode(raw).decode('ascii')


def unpacked(data):
    require(isinstance(data,str) and len(data)<=4*((MAX_BYTES+2)//3),'invalid trajectory evidence size')
    raw=base64.b64decode(data,validate=True)
    require(0<len(raw)<=MAX_BYTES,'invalid serialized trajectory length')
    return deserialize_message(raw,RobotTrajectory)


def bind(first,second,event,audit,*,select=False):
    a=trajectory_digest(first);b=trajectory_digest(second)
    require(event['phase']=='ATTACHED_TRANSFER' and event['step']=='ompl_to_pre_place' and
            event['executed'] is False and event['controller_commanded'] is False and not event['errors']
            and 'execution_trajectory_sha256' not in event and event['path_constraints_checked'] is True and
            audit['preview_passed'] is True and a==event['input_trajectory_sha256']==audit['input_trajectory_sha256']
            and b==event['retimed_trajectory_sha256'],'first-pass source or timing identity differs')
    choice,reason,errors=classify(first,second)
    require(select or choice=='first',reason)
    result=dict(policy=SELECT_POLICY if select else 'matched_straight_preview_reference_v1',first_sha256=a,second_sha256=b,
                maximum_chord_error_rad=errors,first_cdr=packed(first),second_cdr=packed(second))
    if select:result.update(selected=choice,selection_reason=reason)
    return result


def checked_selection(evidence,first,second):
    choice,reason,errors=classify(first,second)
    require(evidence['policy']==SELECT_POLICY and evidence['selected']==choice and evidence['selection_reason']==reason
            and evidence['maximum_chord_error_rad']==errors and trajectory_digest(first)==evidence['first_sha256']
            and trajectory_digest(second)==evidence['second_sha256'],'reference selection did not replay')
    return choice


def verify_selection(task):
    """Check the one pre-projection decision even if the controller never saw a command."""
    flag=task.get('select_projection_reference',False)
    events=task.get('arm_timing_events',[])
    selections=[e for e in events if e.get('first_pass_reference',{}).get('policy')==SELECT_POLICY]
    admissions=[r for r in task['computation_budget']['events'] if r['kind']=='admission' and r['label']=='geometry_selected_reference']
    if not flag:
        require(not selections and not admissions,'unrequested geometry selection')
        return None
    require(not any(task.get(k,False) for k in ('enable_first_pass_reference','enable_projection_replan','enable_acceleration_repair'))
            and len(admissions)<=1,'conflicting or repeated geometry selection')
    commanded=[e for e in events if e['phase']=='ATTACHED_TRANSFER' and e['controller_commanded']]
    if not selections:
        require(not commanded and task['final_state']!='SUCCESS','unbound selected transfer')
        return None
    event,=selections;record=event['first_pass_reference']
    first,second=[unpacked(record[k]) for k in ('first_cdr','second_cdr')]
    choice=checked_selection(record,first,second)
    require(len(admissions)==1 and admissions[0]['consumed_s']<task['computation_budget']['limit_s']
            and event['phase']=='ATTACHED_TRANSFER' and event['step']=='ompl_to_pre_place'
            and event['path_constraints_checked'] is True and event['sequence'] in range(1,len(events)+1)
            and events[event['sequence']-1] is event and (not commanded or len(commanded)==1 and commanded[0] is event)
            and task['calibrated_suffix_audit']['input_trajectory_sha256']==event['input_trajectory_sha256']==record['first_sha256']
            and list(second.joint_trajectory.points[0].velocities)==event['timing']['timing_raw_start_velocities'],
            'geometry selection or dispatch ledger differs')
    return choice


def readback(task,event,prepared):
    from .transfer_spline_projection import calibrated_rest_proof,validate_search
    evidence=event['first_pass_reference'];audit=task['calibrated_suffix_audit'];proj=event['spline_projection']
    first=unpacked(evidence['first_cdr']);second=unpacked(evidence['second_cdr'])
    if task.get('select_projection_reference'):
        require(not task.get('enable_first_pass_reference'),'conflicting reference policies')
        choice=checked_selection(evidence,first,second)
    else:
        require(task.get('enable_first_pass_reference') is True and evidence['policy']=='matched_straight_preview_reference_v1'
                and evidence['maximum_chord_error_rad']==line_error(first,second),'strict first-pass scope differs')
        choice='first'
    source=first if choice=='first' else second
    _,t=trajectory_inputs(source,check_initial_velocity=False)
    require(not task.get('enable_acceleration_repair') and not task.get('enable_projection_replan')
            and trajectory_digest(first)==evidence['first_sha256']==audit['input_trajectory_sha256']==event['input_trajectory_sha256']
            and trajectory_digest(second)==evidence['second_sha256']
            and event['timing']['timing_raw_start_velocities']==list(second.joint_trajectory.points[0].velocities)
            and proj['source_sha256']==evidence[choice+'_sha256'] and proj['source_duration_ns']==t[-1]
            and source.joint_trajectory.joint_names==prepared.joint_trajectory.joint_names
            and all(a.positions==b.positions for a,b in zip(source.joint_trajectory.points,prepared.joint_trajectory.points,strict=True))
            and (evidence['segment_hull_bound_rad']==check_projected(first,prepared) if choice=='first' else 'segment_hull_bound_rad' not in evidence),
            'first-pass command cannot be traced to the checked preview')
    validate_search(proj['search'],t[-1],proj['duration_ns'])
    return calibrated_rest_proof(list(source.joint_trajectory.points[0].velocities),t[1])
