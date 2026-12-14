"""Shared, live-retimed transfer geometry for a controlled grip comparison."""
from copy import deepcopy
from hashlib import sha256
from math import isfinite

from .grasp_ik_prior import canonical, envelope
from .preclose_approach import ARM

STEP = 'grip_compare_transfer_prefix'
POLICY = 'grip_compare_common_prefix_v1'
START_LIMIT_RAD = .001


def validate(value, prior):
    from .execution_scene_readback import _pose
    from .grip_compare_prior import _hash
    from .pick_plan_pipeline import PANDA_JOINT_LIMITS
    if (not isinstance(value,dict) or set(value)!={'prior_id','body'}
            or not isinstance(value['body'],dict) or value!=envelope(value['body'])):
        raise ValueError('comparison prefix envelope differs')
    body=value['body']
    if (prior is None or body['policy']!=POLICY or body['seed_prior_id']!=prior['prior_id']
            or body['joint_names']!=list(ARM) or not _hash(body['origin_result_sha256'])
            or not _hash(body['origin_command_sha256']) or body['target']['frame_id']!='panda_link0'):
        raise ValueError('comparison prefix does not match the seeded task')
    _pose(body['target'])
    rows=body['positions']
    if (not isinstance(rows,list) or not 2<=len(rows)<=128
            or any(len(q)!=7 or any(type(x) not in (int,float) or not isfinite(x)
                or not PANDA_JOINT_LIMITS[n][0]<=x<=PANDA_JOINT_LIMITS[n][1] for n,x in zip(ARM,q)) for q in rows)
            or rows[0]==rows[-1]):
        raise ValueError('comparison prefix is not bounded Panda arm geometry')
    return deepcopy(value)


def trajectory(fixture):
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    body=fixture['body']
    path=RobotTrajectory()
    path.joint_trajectory.joint_names=body['joint_names']
    for i,q in enumerate(body['positions']):
        point=JointTrajectoryPoint(positions=q)
        point.time_from_start.sec,point.time_from_start.nanosec=divmod(i*100_000_000,10**9)
        path.joint_trajectory.points.append(point)
    return path


def verify_arm(observed, expected):
    if (len(observed)!=7 or len(expected)!=7
            or any(not isfinite(a) or abs(a-b)>START_LIMIT_RAD for a,b in zip(observed,expected))):
        raise ValueError('measured arm differs from the common prefix endpoint')


def require_combined(first, second):
    if (first['duration_ns']+second['duration_ns']>40_000_000_000
            or first['joint_path_rad']+second['joint_path_rad']>4.5):
        raise ValueError('combined prefix and tail exceed original transfer limits')


def constraints(fixture):
    from rosidl_runtime_py.convert import message_to_ordereddict
    from .low_attitude_transfer import constraint
    return message_to_ordereddict(constraint(fixture['body']['target']))


def verify_command(task, event):
    """Check the same path, live retiming, held start, and previewed total bound."""
    from .calibrated_suffix import _confirmed
    from .low_attitude_transfer import FIELD
    from .shared_arm_timing import trajectory_digest
    from .transfer_spline_projection import validate_anchor_wait
    fixture=validate(task['grip_compare_prefix'],task['grip_compare_ik_prior'])
    audit=task['calibrated_suffix_audit']
    proof=audit['common_prefix']
    command=proof['prepared_command']
    points=command['joint_trajectory']['points']
    validate_anchor_wait(proof['feedback_wait'])
    verify_arm(proof['confirmation']['feedback']['positions'][:7],fixture['body']['positions'][0])
    if not 2<=len(points)<=4096 or command['joint_trajectory']['joint_names']!=list(ARM):
        raise ValueError('common prefix recorded command is not bounded Panda arm motion')
    for point,expected in zip((points[0],points[-1]),(fixture['body']['positions'][0],fixture['body']['positions'][-1])):
        if len(point['positions'])!=7 or any(abs(a-b)>1e-6 for a,b in zip(point['positions'],expected)):
            raise ValueError('common prefix retiming altered a geometric endpoint')
    if (event['step']!=STEP or event['sequence']!=proof['timing_sequence']
            or event['phase']!='ATTACHED_TRANSFER' or event['source_expected']!=audit['anchor']['source_expected']
            or event['path_constraints_checked'] is not True or event['low_attitude_constraints']!=constraints(fixture)
            or event['input_trajectory_sha256']!=trajectory_digest(trajectory(fixture))
            or event['transfer_dispatch_guard']!=proof['dispatch_guard']
            or sha256(canonical(command).encode()).hexdigest()!=event['execution_trajectory_sha256']
            or not _confirmed(audit['anchor'],proof['confirmation'])):
        raise ValueError('common prefix command lacks the identical live-checked geometry')
    forecast=audit['checks'][0][FIELD]
    require_combined(event['transfer_dispatch_guard'],
                     dict(duration_ns=forecast['duration_ns'],joint_path_rad=forecast['length_rad']))
