"""Phase-based execution time-law contract; planning paths and budgets stay separate."""
from array import array
from functools import lru_cache
import hashlib
import json
from math import isfinite
import re
from copy import deepcopy

POLICY='shared_arm_timing_v1'
PHASE_SCALES={'READY_WORLD':.10,'APPROACH_WORLD':.05,'ATTACHED_LIFT':.03,
    'ATTACHED_TRANSFER':.03,'ATTACHED_DESCENT':.01,'RELEASED_CLEARANCE':.05,'FINISHED_WORLD':.10}
PARAMETERS=dict(path_tolerance=.00001,resample_dt=.02,min_angle=.000001)
RESPONSE_POLICY='strict_ompl_geometry_timing_v2'
OMPL_EDGE_FRACTION=.0001
TIME_ADAPTER='default_planning_response_adapters/AddTimeOptimalParameterization'
VALIDATE_ADAPTER='default_planning_response_adapters/ValidateSolution'
DISPLAY_ADAPTER='default_planning_response_adapters/DisplayMotionPath'


def strict_ompl_response_parameters(parameters):
    result=deepcopy(parameters);ompl=result['ompl'];adapters=ompl['response_adapters']
    if (not isinstance(adapters,list) or any(type(value) is not str for value in adapters)
            or set(adapters)-{TIME_ADAPTER,VALIDATE_ADAPTER,DISPLAY_ADAPTER}
            or adapters.count(TIME_ADAPTER)!=1 or not 1<=adapters.count(VALIDATE_ADAPTER)<=2
            or adapters.count(DISPLAY_ADAPTER)>1):
        raise ValueError('unsupported OMPL response adapters for strict timing')
    ompl['response_adapters']=[VALIDATE_ADAPTER,TIME_ADAPTER,VALIDATE_ADAPTER]+([DISPLAY_ADAPTER] if DISPLAY_ADAPTER in adapters else [])
    ompl['totg']=dict(ompl.get('totg',{}),path_tolerance=PARAMETERS['path_tolerance'],
        resample_dt=PARAMETERS['resample_dt'],min_angle_change=PARAMETERS['min_angle'])
    group=ompl.setdefault('panda_arm',{})
    fraction=group.get('longest_valid_segment_fraction',OMPL_EDGE_FRACTION)
    if type(fraction) not in (int,float) or not isfinite(fraction) or not 0<fraction<=1.:
        raise ValueError('invalid Panda OMPL edge-check fraction')
    group['longest_valid_segment_fraction']=min(fraction,OMPL_EDGE_FRACTION)
    return result


def ompl_response_timing_readback(text, *, native=False):
    marker='PANDA_NATIVE_MTC_OMPL_RESPONSE_TIMING ' if native else 'PANDA_OMPL_RESPONSE_TIMING '
    producer='native MTC' if native else 'private'
    rows=[line.split(marker,1)[1] for line in text.splitlines() if marker in line]
    try:
        if len(rows)!=1:raise ValueError(f'expected exactly one {producer} OMPL timing configuration record')
        value,_=json.JSONDecoder().raw_decode(rows[0])
        if (set(value)!={'policy','path_tolerance','resample_dt','min_angle_change','pre_validation','post_validation','display',
                'longest_valid_segment_fraction','planner_manager_group_fraction'}
                or value['policy']!=RESPONSE_POLICY or value['pre_validation'] is not True
                or value['post_validation'] is not True or type(value['display']) is not bool):
            raise ValueError('private OMPL response adapter order/configuration differs')
        for key,expected in (('path_tolerance',PARAMETERS['path_tolerance']),('resample_dt',PARAMETERS['resample_dt']),
                ('min_angle_change',PARAMETERS['min_angle'])):
            if type(value[key]) not in (int,float) or not isfinite(value[key]) or value[key]!=expected:
                raise ValueError('private OMPL response timing value differs: '+key)
        requested=value['longest_valid_segment_fraction'];effective=value['planner_manager_group_fraction']
        if (any(type(v) not in (int,float) or not isfinite(v) for v in (requested,effective))
                or not 0<effective<=requested<=OMPL_EDGE_FRACTION):
            raise ValueError('private OMPL edge-check configuration is missing or too coarse')
        return dict(verified=True,configuration=value,configuration_only=True,errors=[])
    except (ValueError,TypeError,KeyError,AttributeError) as error:
        return dict(verified=False,configuration=None,configuration_only=True,errors=['OMPL response timing: '+str(error)])


def validate_policy(policy):
    if policy not in ('none',POLICY):raise ValueError('unsupported shared arm timing policy')
    return policy


@lru_cache(maxsize=1)
def _joint_digest_types():
    from builtin_interfaces.msg import Duration, Time
    from moveit_msgs.msg import RobotTrajectory
    from std_msgs.msg import Header
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint, MultiDOFJointTrajectory

    # Future ROS message fields must be included by the generic converter.
    layout = {
        RobotTrajectory: ('joint_trajectory', 'multi_dof_joint_trajectory'),
        JointTrajectory: ('header', 'joint_names', 'points'),
        MultiDOFJointTrajectory: ('header', 'joint_names', 'points'),
        JointTrajectoryPoint: ('positions', 'velocities', 'accelerations', 'effort', 'time_from_start'),
        Header: ('stamp', 'frame_id'),
        Time: ('sec', 'nanosec'),
        Duration: ('sec', 'nanosec'),
    }
    return tuple(layout) if all(tuple(cls.get_fields_and_field_types()) == fields
                                for cls, fields in layout.items()) else None


def _trajectory_stamp(message, expected_type):
    if type(message) is not expected_type or type(message.sec) is not int or type(message.nanosec) is not int:
        return None
    return dict(sec=message.sec, nanosec=message.nanosec)


def _joint_trajectory_data(message):
    """Build the same JSON input directly for generated ROS joint-only trajectories."""
    if type(message).__module__ != 'moveit_msgs.msg._robot_trajectory':
        return None
    supported = _joint_digest_types()
    if supported is None:
        return None
    Robot, Joint, Multi, Point, Header, Time, Duration = supported
    if type(message) is not Robot:
        return None
    joint, multi = message.joint_trajectory, message.multi_dof_joint_trajectory
    if type(joint) is not Joint or type(multi) is not Multi or type(multi.points) not in (list, tuple) or multi.points:
        return None

    def section(trajectory):
        header, names = trajectory.header, trajectory.joint_names
        if (type(header) is not Header or type(header.frame_id) is not str
                or type(names) not in (list, tuple) or any(type(name) is not str for name in names)):
            return None
        stamp = _trajectory_stamp(header.stamp, Time)
        if stamp is None:
            return None
        return dict(header=dict(stamp=stamp, frame_id=header.frame_id), joint_names=list(names), points=[])

    a, b = section(joint), section(multi)
    if a is None or b is None or type(joint.points) not in (list, tuple):
        return None
    for point in joint.points:
        if type(point) is not Point:
            return None
        when = _trajectory_stamp(point.time_from_start, Duration)
        vectors = (point.positions, point.velocities, point.accelerations, point.effort)
        if when is None or any(type(values) is not array or values.typecode != 'd' for values in vectors):
            return None
        positions, velocities, accelerations, effort = (values.tolist() for values in vectors)
        a['points'].append(dict(positions=positions, velocities=velocities, accelerations=accelerations,
                                effort=effort, time_from_start=when))
    return dict(joint_trajectory=a, multi_dof_joint_trajectory=b)


def trajectory_digest(trajectory):
    data = _joint_trajectory_data(trajectory)
    if data is None:
        from rosidl_runtime_py.convert import message_to_ordereddict
        data = message_to_ordereddict(trajectory)
    return hashlib.sha256(json.dumps(data,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def response_timing_report(response):
    result={key:getattr(response,key) for key in ('arm_timing_policy','timing_phase','timing_applied',
        'timing_velocity_scaling','timing_acceleration_scaling','timing_path_tolerance',
        'timing_resample_dt','timing_min_angle','timing_raw_start_velocities','timing_raw_end_velocities')}
    for key in ('timing_raw_start_velocities','timing_raw_end_velocities'):result[key]=list(result[key])
    return result


def response_timing_errors(request,response):
    try:
        if not response.valid or not isfinite(response.wall_time_s) or not 0<=response.wall_time_s<=6.15:
            raise ValueError(response.reason or 'shared retiming response invalid')
        if not 0<response.validated_samples<=4096:raise ValueError('shared retimed path audit missing')
        if request.arm_timing_policy!=POLICY or response.arm_timing_policy!=POLICY or response.timing_phase!=request.phase:
            raise ValueError('timing policy/phase differs')
        scale=PHASE_SCALES[request.phase]
        if (response.timing_velocity_scaling!=scale or response.timing_acceleration_scaling!=scale
                or response.timing_path_tolerance!=PARAMETERS['path_tolerance']
                or response.timing_resample_dt!=PARAMETERS['resample_dt'] or response.timing_min_angle!=PARAMETERS['min_angle']):
            raise ValueError('shared time-law parameters differ')
        if response.timing_applied is not True:raise ValueError('trajectory not timed under shared law')
        start=list(response.timing_raw_start_velocities);end=list(response.timing_raw_end_velocities)
        if len(start)!=7 or len(end)!=7 or any(not isfinite(v) for v in start) or any(not isfinite(v) or abs(v)>1e-8 for v in end):
            raise ValueError('raw shared velocity arrays or terminal rest differ')
        points=response.trajectory.joint_trajectory.points
        if len(points)<2 or list(points[0].velocities)!=start or len(points[-1].velocities)!=7 or any(v!=0. for v in points[-1].velocities):
            raise ValueError('raw initial velocity changed or command terminal rest missing')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['shared arm timing: '+str(error)]


def _report_errors(report,phase):
    scale=PHASE_SCALES[phase]
    if (report['arm_timing_policy']!=POLICY or report['timing_phase']!=phase or report['timing_applied'] is not True
            or report['timing_velocity_scaling']!=scale or report['timing_acceleration_scaling']!=scale
            or report['timing_path_tolerance']!=PARAMETERS['path_tolerance']
            or report['timing_resample_dt']!=PARAMETERS['resample_dt'] or report['timing_min_angle']!=PARAMETERS['min_angle']):
        raise ValueError('execution time-law report differs')
    start=report['timing_raw_start_velocities'];end=report['timing_raw_end_velocities']
    if len(start)!=7 or len(end)!=7 or any(not isfinite(v) for v in start) or any(not isfinite(v) or abs(v)>1e-8 for v in end):
        raise ValueError('execution time-law raw boundary velocities differ')


def python_command_errors(event):
    """Audit an actual approved command without inventing an execution result."""
    try:
        if 'frozen_spline_guard' in event:
            from .calibrated_bridge_probe import validate_tail_guard
            validate_tail_guard(event)
            return []
        from .execution_scene_readback import snapshot_errors
        from .shared_payload_contact import phase_errors
        if (event['errors'] or event['controller_commanded'] is not True
                or not 0<=event['wall_time_s']<=6.15 or not 0<event['validated_samples']<=4096):
            raise ValueError('timed source path audit missing')
        _report_errors(event['timing'],event['phase'])
        if snapshot_errors(event['source_expected'],event['source_observed']):raise ValueError('retiming actual scene changed')
        if phase_errors(event['source_observed'],event['phase']):raise ValueError('retiming source contact phase differs')
        for key in ('input_trajectory_sha256','retimed_trajectory_sha256','execution_trajectory_sha256'):
            if re.fullmatch('[0-9a-f]{64}',event[key]) is None:raise ValueError('timing trajectory digest missing')
        if event['retimed_trajectory_sha256']!=event['execution_trajectory_sha256']:
            raise ValueError('actual command differs from approved retimed trajectory')
        if 'time_stretch' in event:
            from .loaded_transfer_duration import STEP,validate_schedule
            if event['step']!=STEP or event['phase']!='ATTACHED_TRANSFER':
                raise ValueError('time stretch outside the screened transfer')
            validate_schedule(event['time_stretch'],event['retimed_trajectory_sha256'],event['retimed_duration_ns'])
        if 'calibrated_time_stretch_guard' in event:
            from .loaded_transfer_duration import validate_calibrated_stretch
            validate_calibrated_stretch(event)
        if 'spline_projection' in event or 'spline_guard' in event:
            from .loaded_transfer_duration import STEP
            from .transfer_spline_projection import validate_record
            if event['step']!=STEP or event['phase']!='ATTACHED_TRANSFER' or 'time_stretch' in event:
                raise ValueError('projected spline outside guarded transfer')
            validate_record(event['spline_projection'],event['spline_guard'],event['retimed_trajectory_sha256'],event['retimed_duration_ns'])
        return []
    except (ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['Python arm command evidence: '+str(error)]


def python_readback_errors(result):
    try:
        if result['arm_timing_policy']!=POLICY:raise ValueError('Python timing policy differs')
        events=result['arm_timing_events']
        if not 1<=len(events)<=64:raise ValueError('timing command coverage missing')
        retreat_refused=False
        for index,event in enumerate(events):
            if 'projection_retry_refused' in event:
                from .projection_replan import verify_retry
                verify_retry(result)
                continue
            if 'transfer_dispatch_refusal' in event:
                from .transfer_dispatch_guard import valid_refusal
                if (event['sequence']!=index+1 or
                        not valid_refusal(event,result.get('enable_transfer_duration_guard',False))):
                    raise ValueError('invalid uncommanded transfer dispatch refusal')
                continue
            if 'home_clearance_refusal' in event:
                from .velocity_limited_descent import valid_home_clearance_refusal
                if (event['sequence']!=index+1
                        or not valid_home_clearance_refusal(event,result.get('enable_velocity_limited_descent',False)
                            or result.get('enable_continuous_loaded_descent',False))):
                    raise ValueError('invalid uncommanded home clearance refusal')
                continue
            if 'retreat_clearance_refusal' in event:
                from .velocity_limited_descent import valid_retreat_clearance_refusal
                if (retreat_refused or event['sequence']!=index+1
                        or not valid_retreat_clearance_refusal(event,result.get('enable_continuous_loaded_descent',False))
                        or (result.get('final_state')=='SUCCESS' and
                            (index+1>=len(events) or events[index+1]['step']!='ompl_retreat_fallback'))):
                    raise ValueError('invalid uncommanded retreat clearance refusal or fallback')
                retreat_refused=True
                continue
            command_errors=python_command_errors(event)
            if command_errors:raise ValueError('; '.join(command_errors))
            if (event['sequence']!=index+1 or event['errors'] or event['executed'] is not True
                    or event['controller_commanded'] is not True or event['action_status']!=4 or event['error_code']!=1
                    or 'frozen_spline_guard' not in event and
                    (not 0<=event['wall_time_s']<=6.15 or not 0<event['validated_samples']<=4096)):
                raise ValueError('timed controller result or source path audit missing')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['Python arm timing evidence: '+str(error)]


def native_readback_errors(result):
    try:
        from .shared_payload_contact import NATIVE_COMMAND_PHASES
        if result['arm_timing_policy']!=POLICY or result['execution_retiming']!=POLICY:
            raise ValueError('native timing policy differs')
        events=result['execution_events']
        timings=[(i,e) for i,e in enumerate(events) if e.get('event')=='shared_arm_timing']
        names={f'panda_joint{i}' for i in range(1,8)}
        commands=[(i,e) for i,e in enumerate(events) if e.get('event')=='controller_command' and set(e.get('joint_names',[]))==names]
        if not timings or len(timings)!=len(commands):raise ValueError('native timed arm command coverage differs')
        for (ti,timing),(ci,command) in zip(timings,commands):
            scale=PHASE_SCALES[timing['phase']]
            expected_phase=('ATTACHED_LIFT' if timing['stage']=='cartesian_grasp_probe' else
                'READY_WORLD' if timing['stage']=='native recovery retreat' else NATIVE_COMMAND_PHASES[timing['stage']])
            if (ti>=ci or timing['stage']!=command['stage'] or timing['velocity']!=scale or timing['acceleration']!=scale
                    or timing['phase']!=expected_phase
                    or any(timing[key]!=value for key,value in PARAMETERS.items())):
                raise ValueError('native command order or timing parameters differ')
            points=command['points'];start=timing['raw_start_velocities'];end=timing['raw_end_velocities']
            if (len(points)!=timing['timed_waypoints'] or len(points)<2 or len(start)!=7 or len(end)!=7
                    or list(points[0]['velocities'])!=start or list(points[-1]['velocities'])!=[0.]*7
                    or any(not isfinite(v) for v in start) or any(not isfinite(v) or abs(v)>1e-8 for v in end)
                    or abs(points[-1]['time_from_start_s']-timing['duration_s'])>2e-6):
                raise ValueError('native actual timed trajectory boundary/duration differs')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['native arm timing evidence: '+str(error)]
