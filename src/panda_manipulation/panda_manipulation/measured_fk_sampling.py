"""Shared read-only FK observation from one frozen nine-joint measurement."""
from copy import deepcopy
from math import dist,isfinite
import time
from .execution_scene_readback import _pose
from .shared_hand_execution import ARM_JOINTS,JOINTS,measured_feedback
from .geometry import pose_from_dict,relative_pose

POLICY='shared_measured_fk_sampling_v2'
LEGACY_POLICY='shared_measured_fk_sampling_v1'
FRAME='panda_link0'
LINK='panda_hand'


def project_response(poses):
    if len(poses)!=2 or any(p['frame_id']!='world' for p in poses):
        raise ValueError('shared FK needs hand/base from one admitted world-frame response')
    for pose in poses:_pose(pose)
    return relative_pose(pose_from_dict(poses[1]),pose_from_dict(poses[0]),FRAME).as_dict()


def base_positions(proof,reference,sample):
    base=pose_from_dict(proof['response_poses'][1])
    if reference['frame_id']!='world' or sample['frame_id']!='world':
        raise ValueError('FK projection expects simulator world positions')
    return tuple(tuple(relative_pose(base,pose_from_dict(value),FRAME).position.as_dict().values())
        for value in (reference,sample))


def proof_errors(value,feedback,hand_pose):
    try:
        keys=('started_monotonic_s','completed_monotonic_s','joint_received_monotonic_s')
        if any(type(value[k]) not in (int,float) or not isfinite(value[k]) for k in keys):
            raise ValueError('FK sampling clocks are nonfinite')
        legacy=value['policy']==LEGACY_POLICY
        links=[LINK] if legacy else [LINK,FRAME]
        request_frame=FRAME if legacy else 'world'
        if (value['policy'] not in (POLICY,LEGACY_POLICY) or value['service']!='/compute_fk' or value['request_frame']!=request_frame
                or value['request_state_is_diff'] is not False
                or value['request_links']!=links or value['response_links']!=links or value['response_error_code']!=1
                or value['request_joint_names']!=ARM_JOINTS+JOINTS or feedback['joint_names']!=ARM_JOINTS+JOINTS
                or value['request_positions']!=feedback['positions'] or value['request_velocities']!=feedback['velocities']
                or len(feedback['positions'])!=9 or len(feedback['velocities'])!=9):
            raise ValueError('FK request/response or frozen joint binding differs')
        if (any(type(v) not in (int,float) or not isfinite(v) for v in feedback['positions']+feedback['velocities'])
                or any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(feedback['velocities']))
                or any(abs(v-.024)>.004 for v in feedback['positions'][7:])):
            raise ValueError('FK sampling needs stationary held feedback')
        started=value['started_monotonic_s'];completed=value['completed_monotonic_s']
        stamp=value['request_stamp_ns'];now=value['ros_now_ns']
        if (type(stamp) is not int or stamp<=0 or type(now) is not int or feedback.get('stamp_ns',stamp)!=stamp
                or type(value['response_stamp_ns']) is not int or value['response_stamp_ns']<0
                or not 0<=completed-started<=.15 or not 0<=completed-value['joint_received_monotonic_s']<=.15
                or not 0<=now-stamp<=150000000
                or abs(feedback['header_age_s']-(now-stamp)*1e-9)>1e-9
                or abs(feedback['receipt_age_s']-(completed-value['joint_received_monotonic_s']))>1e-9):
            raise ValueError('FK sampling original stamps/freshness/150 ms budget differ')
        response=value['response_pose']
        if not legacy:
            projected=project_response(value['response_poses'])
            if (value['response_model_frame']!='world' or len(value['response_stamps_ns'])!=2
                    or any(type(v) is not int or v<0 for v in value['response_stamps_ns'])
                    or value['response_stamp_ns']!=value['response_stamps_ns'][0]):
                raise ValueError('FK paired response frame/stamps differ')
            a=_pose(projected);b=_pose(response)
            if dist(tuple(a.position.as_dict().values()),tuple(b.position.as_dict().values()))>1e-9:
                raise ValueError('FK paired hand/base translation does not project')
            qa=a.orientation.as_dict();qb=b.orientation.as_dict()
            if min(sum((qa[k]-sign*qb[k])**2 for k in qa) for sign in (-1,1))>1e-16:
                raise ValueError('FK paired hand/base orientation does not project')
        if response['frame_id']!=FRAME or hand_pose['frame_id']!=FRAME:
            raise ValueError('FK sampling is not in the robot model frame')
        first,second=_pose(response),_pose(hand_pose)
        if dist(tuple(first.position.as_dict().values()),tuple(second.position.as_dict().values()))>1e-9:
            raise ValueError('FK response translation differs from calibration hand')
        a=first.orientation.as_dict();b=second.orientation.as_dict()
        if min(sum((a[k]-sign*b[k])**2 for k in a) for sign in (-1,1))>1e-16:
            raise ValueError('FK response orientation differs from calibration hand')
        if 'local_fk_matrix_error' in value and (type(value['local_fk_matrix_error']) not in (int,float)
                or not isfinite(value['local_fk_matrix_error']) or not 0<=value['local_fk_matrix_error']<=1e-9):
            raise ValueError('native independent local FK cross-check failed')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['measured FK sampling: '+str(error)]


def observe_fk(node,frame,complete,failed,*,after_monotonic_s=None):
    from moveit_msgs.srv import GetPositionFK
    from rclpy.clock import Clock,ClockType
    began=time.monotonic();timer=[None];pending=[None];done=[False];frozen=[None]
    client=node.precheck_fk_client
    def stop():
        done[0]=True
        if timer[0] is not None:
            timer[0].cancel();node.destroy_timer(timer[0]);timer[0]=None
        if pending[0] is not None and not pending[0].done():
            client.remove_pending_request(pending[0]);pending[0].cancel()
    def attempt():
        if done[0]:return
        if not node.active:stop();return
        value=None
        try:
            steady=time.monotonic();now=node.get_clock().now().nanoseconds
            if steady-began>.15:raise ValueError('FK sampling exceeded original 150 ms observation bound')
            if pending[0] is None:
                if frame!=FRAME:raise ValueError('shared FK requires the admitted panda_link0 model frame')
                if not client.service_is_ready():raise ValueError('shared FK service unavailable')
                message=deepcopy(node.latest_joint_state);received=node.latest_joint_state_received_monotonic_s
                feedback=measured_feedback(message,now*1e-9,steady-received)
                if (feedback['header_age_s']<0 or feedback['header_age_s']>.15 or feedback['receipt_age_s']>.15
                        or any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(feedback['velocities']))
                        or any(abs(v-.024)>.004 for v in feedback['positions'][7:])):
                    raise ValueError('shared FK source not fresh stationary held feedback')
                sample=deepcopy(node.payload_recovery_measurements.samples[-1])
                if not 0<=steady-sample['received_monotonic_s']<=.15:raise ValueError('shared FK physical sample stale')
                if after_monotonic_s is not None and (
                        received<=after_monotonic_s or sample['received_monotonic_s']<=after_monotonic_s):
                    raise ValueError('shared FK awaits joint and physical receipts after action terminal')
                request=GetPositionFK.Request();request.header.frame_id='world'
                request.header.stamp=deepcopy(message.header.stamp);request.fk_link_names=[LINK,FRAME]
                request.robot_state.is_diff=False;request.robot_state.joint_state.header=deepcopy(message.header)
                request.robot_state.joint_state.name=feedback['joint_names']
                request.robot_state.joint_state.position=feedback['positions'];request.robot_state.joint_state.velocity=feedback['velocities']
                frozen[0]=(feedback,received,sample,request)
                pending[0]=client.call_async(request)
            if pending[0].done():
                response=pending[0].result();feedback,received,sample,request=frozen[0]
                steady=time.monotonic();now=node.get_clock().now().nanoseconds
                if response is None or len(response.pose_stamped)!=2:raise ValueError('shared FK hand/base response missing')
                poses=[dict(frame_id=p.header.frame_id,position={k:float(getattr(p.pose.position,k)) for k in ('x','y','z')},
                    orientation={k:float(getattr(p.pose.orientation,k)) for k in ('x','y','z','w')}) for p in response.pose_stamped]
                hand=project_response(poses)
                stamps=[p.header.stamp.sec*1000000000+p.header.stamp.nanosec for p in response.pose_stamped]
                feedback=deepcopy(feedback);feedback['header_age_s']=(now-feedback['stamp_ns'])*1e-9
                feedback['receipt_age_s']=steady-received
                proof=dict(policy=POLICY,service='/compute_fk',request_frame='world',request_links=[LINK,FRAME],
                    request_state_is_diff=request.robot_state.is_diff,
                    request_joint_names=feedback['joint_names'],request_positions=feedback['positions'],request_velocities=feedback['velocities'],
                    request_stamp_ns=feedback['stamp_ns'],response_links=list(response.fk_link_names),response_error_code=response.error_code.val,
                    response_stamp_ns=stamps[0],response_stamps_ns=stamps,response_poses=poses,
                    response_model_frame='world',response_pose=deepcopy(hand),
                    started_monotonic_s=began,completed_monotonic_s=steady,joint_received_monotonic_s=received,ros_now_ns=now)
                errors=proof_errors(proof,feedback,hand)
                if not 0<=steady-sample['received_monotonic_s']<=.15:errors.append('physical sample became stale during FK')
                if errors:raise ValueError('; '.join(errors))
                value=dict(sampling_policy=POLICY,fk_sampling=proof,observed_monotonic_s=steady,sample=sample,
                    feedback=feedback,joint_received_monotonic_s=received,ros_now_ns=now,hand_frame=LINK,hand_pose=hand)
                stop()
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,RuntimeError) as error:
            # Before submission a real clock callback may still admit the sample.
            if pending[0] is not None or time.monotonic()-began>=.15:
                stop();failed(str(error));return
        if value is not None:
            complete(value);return
        if timer[0] is None:timer[0]=node.create_timer(.002,attempt,clock=Clock(clock_type=ClockType.STEADY_TIME))
    attempt()
