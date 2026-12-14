"""Independent SDK exercise replay; never upgrades an empty hand to a grasp."""
from copy import deepcopy
import re

from . import bounded_hand_effort as effort,hand_effort_observation as observe
from .hand_effort_sdk_probe import POLICY as CHILD_POLICY
from .shared_hand_execution import JOINTS,ARM_JOINTS
from .wrist_seed import HOME

POLICY='bounded_hand_effort_sdk_interaction_v1'
SPEC=dict(policy=POLICY,graph='control_only',exercise='bounded_effort',warmup_floor_s=30.,
    expected_hand_actions=2,maximum_child_wall_s=50.,rpc_timeout_s=1.,
    maximum_controller_age_s=.5,maximum_parameter_age_s=2.,
    parameter_restoration_required=True,actual_loaded_libraries_required=True,
    manipulation_success_claimed=False,contact_force_measured=False)
SERVICES={'/panda_hand_controller/get_parameters':'rcl_interfaces/srv/GetParameters',
    '/panda_hand_controller/set_parameters_atomically':'rcl_interfaces/srv/SetParametersAtomically',
    '/controller_manager/list_controllers':'controller_manager_msgs/srv/ListControllers'}


def exact(actual,expected):
    if type(expected) is dict:return isinstance(actual,dict) and set(actual)==set(expected) and all(exact(actual[k],v) for k,v in expected.items())
    if type(expected) is list:return isinstance(actual,list) and len(actual)==len(expected) and all(exact(a,e) for a,e in zip(actual,expected))
    if type(expected) is float:return effort.finite(actual) and actual==expected
    return type(actual) is type(expected) and actual==expected


def active_errors(value,latest):
    identity=value['identity'];sent=value['requested_monotonic_s'];received=value['received_monotonic_s']
    if (identity['name']!='panda_hand_controller' or identity['state']!='active'
            or identity['type']!='joint_trajectory_controller/JointTrajectoryController'
            or sorted(identity['claimed_interfaces'])!=sorted(joint+'/effort' for joint in JOINTS)
            or not all(effort.finite(v) for v in (sent,received,latest))
            or not 0<=sent<=received<=latest or received-sent>1. or latest-received>.5):
        return ['active controller readback differs/stale']
    return []


def actual_goal_errors(actual,goal):
    try:
        trajectory=actual['trajectory'];points=trajectory['points']
        if (trajectory['joint_names']!=JOINTS or len(points)!=2 or
                trajectory['header']!=dict(stamp=dict(sec=0,nanosec=0),frame_id='')
                or actual['goal_time_tolerance']!=dict(sec=4,nanosec=0)
                or actual['path_tolerance']!=goal['path_tolerance'] or actual['goal_tolerance']!=goal['goal_tolerance']
                or actual['multi_dof_trajectory']['joint_names'] or actual['multi_dof_trajectory']['points']
                or actual.get('component_path_tolerance',[]) or actual.get('component_goal_tolerance',[])):
            raise ValueError('actual ROS hand goal shape differs')
        for index,point in enumerate(points):
            expected=goal['points'][index]
            if (point['time_from_start']!=dict(sec=0 if index==0 else 2,nanosec=0)
                    or any(not exact(point[key],expected[key]) for key in ('positions','velocities','accelerations','effort'))):
                raise ValueError('actual ROS hand waypoint differs from declared command')
        return []
    except (KeyError,TypeError,ValueError,AttributeError) as error:return [str(error)]


def exercise_errors(report):
    try:
        if (report['policy']!=CHILD_POLICY or report['final_state']!='SUCCESS' or report['failure_reason'] is not None
                or not exact(report['effort_contract'],effort.SPEC) or not exact(report['observation_contract'],observe.SPEC)
                or report['stage']!='restore_parameters' or report['parameters_reserved'] is not True
                or report['parameters_restored'] is not True or report['linger_after_result'] is not True
                or type(report['arm_actions_sent']) is not int or report['arm_actions_sent']!=0
                or report['object_grasp_claimed'] is not False or report['contact_force_measured'] is not False
                or report['qualification'] is not False or report['pending_acceptance_at_failure'] is not False
                or not exact(report['failure_cancel'],dict(requested=False,acknowledged=False))
                or report['invalid_controller_observations']!=[] or report.get('invalid_evidence_paths')):
            raise ValueError('SDK effort exercise result/scope differs')
        started,completed=report['started_monotonic_s'],report['completed_monotonic_s']
        if not all(effort.finite(v) for v in (started,completed)) or not 0<=completed-started<=50.:
            raise ValueError('SDK exercise wall deadline differs')
        environment=report['runtime_environment']
        if (environment['ROS_LOCALHOST_ONLY']!='1' or environment['ROS_AUTOMATIC_DISCOVERY_RANGE']!='LOCALHOST'
                or not isinstance(environment['ROS_DOMAIN_ID'],str) or not isinstance(environment['GZ_PARTITION'],str)
                or not environment['GZ_PARTITION'].startswith('panda_benchmark_')):
            raise ValueError('loopback-only owned SDK environment missing')
        identity=report['input_identity']
        if (identity['package_versions']!={'joint_trajectory_controller':'4.39.0','control_toolbox':'4.10.0'}
                or identity['model_limits_verified'] is not True or set(identity['library_paths'])!={'controller','pid'}
                or not identity['files_sha256'] or any(type(v) is not str or not re.fullmatch('[0-9a-f]{64}',v)
                    for v in identity['files_sha256'].values())
                or any(path not in identity['files_sha256'] for path in identity['library_paths'].values())):
            raise ValueError('installed input/version/library identities missing')
        events=report['parameter_events']
        expected_kinds=['readback','reserve_effort_profile','readback','readback','readback','restore_effort_profile','readback']
        if [event['kind'] for event in events]!=expected_kinds:raise ValueError('parameter transactions missing/reordered/extra')
        original=events[0]['values'];updates=effort.reservation_updates(original);previous=started
        for index,event in enumerate(events):
            a,b=event['requested_monotonic_s'],event['received_monotonic_s']
            if not all(effort.finite(v) for v in (a,b)) or not previous<=a<=b<=completed or b-a>1.:
                raise ValueError('parameter RPC clocks/timeout differ')
            previous=b
            if event['kind']=='readback':
                reserved=index not in (0,6)
                if event['reserved'] is not reserved or event['errors']!=[] or effort.controller_errors(event['values'],reserved=reserved):
                    raise ValueError('effective controller parameter readback differs')
            else:
                expected=updates if index==1 else {key:original[key] for key in updates}
                if event['successful'] is not True or not exact(event['values'],expected):
                    raise ValueError('atomic effort configuration/restoration not acknowledged')
        if active_errors(report['initial_controller'],events[0]['requested_monotonic_s']):
            raise ValueError('startup controller not admitted before parameters')
        from control_msgs.msg import JointTrajectoryControllerState
        from rosidl_runtime_py.set_message import set_message_fields
        records=report['controller_observations']
        if not isinstance(records,list) or not 1<=len(records)<=4096:raise ValueError('controller observation capacity differs')
        snapshots=[]
        for record in records:
            row=record['snapshot'];message=JointTrajectoryControllerState();set_message_fields(message,deepcopy(record['raw_message']))
            replay=observe.sample(message,row['observed_ros_ns'],row['receipt_age_s'],row['observed_monotonic_s'])
            if not exact(replay,row):raise ValueError('raw SDK controller message/reconstruction changed')
            if snapshots and (not 0<row['stamp_ns']-snapshots[-1]['stamp_ns']<=150000000
                    or not 0<row['observed_monotonic_s']-snapshots[-1]['observed_monotonic_s']<=.15):
                raise ValueError('controller observation stream has gap/reorder')
            snapshots.append(row)
        initial=report['initial_zero_observation_index']
        if type(initial) is not int or not 0<=initial<len(snapshots) or any(abs(v)>1e-6 for v in snapshots[initial]['reconstructed_feedforward_n']):
            raise ValueError('initial zero-command observation missing')
        if snapshots[initial]['observed_monotonic_s']-snapshots[initial]['receipt_age_s']<events[2]['received_monotonic_s']:
            raise ValueError('initial observation predates configuration acknowledgement')
        phases=report['phases']
        if [phase['stage'] for phase in phases]!=['close_hold','open_release']:raise ValueError('effort close/open stages differ')
        uuids=[];previous_terminal=events[2]['received_monotonic_s']
        for index,(phase,target) in enumerate(zip(phases,(.024,.035))):
            sent=phase['sent_monotonic_s'];terminal=phase['terminal_monotonic_s'];verified=phase['verified_monotonic_s']
            times=[sent,phase['accepted_monotonic_s'],terminal,verified]
            if (not all(effort.finite(v) for v in times) or times!=sorted(times) or sent<previous_terminal
                    or terminal-phase['accepted_monotonic_s']>15. or verified-terminal>5. or verified>completed
                    or phase['accepted_monotonic_s']-sent>5. or phase['target_m']!=target or phase['accepted'] is not True
                    or type(phase['action_status']) is not int or phase['action_status']!=4
                    or type(phase['error_code']) is not int or phase['error_code']!=0 or phase['holding_verified'] is not True
                    or phase['action_name']!='/panda_hand_controller/follow_joint_trajectory'):
                raise ValueError('action admission/terminal/holding clocks differ')
            if active_errors(phase['active_controller'],sent):raise ValueError('dispatch controller readback invalid')
            config=phase['configuration_readback_index']
            if type(config) is not int or config!=3+index or not 0<=sent-events[config]['received_monotonic_s']<=2.:
                raise ValueError('dispatch parameter readback not bound/fresh')
            prior=phase['previous_effort_observation_index']
            if type(prior) is not int or not 0<=prior<len(snapshots):raise ValueError('prior command history index differs')
            row=snapshots[prior];old_ff=0. if index==0 else -3.
            if (row['observed_monotonic_s']>sent or not 0<=sent-row['observed_monotonic_s']+row['receipt_age_s']<=.5
                    or type(phase['sent_ros_ns']) is not int or not 0<=phase['sent_ros_ns']-row['stamp_ns']<=500000000
                    or any(abs(v-old_ff)>1e-6 for v in row['reconstructed_feedforward_n'])):
                raise ValueError('previous effort not acknowledged/fresh before dispatch')
            feedback=phase['start_feedback']
            sampled=phase['start_feedback_observed_monotonic_s']
            if (feedback['joint_names']!=ARM_JOINTS+JOINTS or not isinstance(feedback['positions'],list)
                    or not isinstance(feedback['velocities'],list) or len(feedback['positions'])!=9 or len(feedback['velocities'])!=9
                    or not all(effort.finite(v) for v in feedback['positions']+feedback['velocities'])
                    or any(abs(p-h)>.01 or abs(v)>.02 for p,h,v in zip(feedback['positions'][:7],HOME,feedback['velocities'][:7]))
                    or any(abs(v)>.002 for v in feedback['velocities'][-2:]) or not effort.finite(sampled)
                    or not phase['active_controller']['received_monotonic_s']<=sampled<=sent
                    or type(feedback['stamp_ns']) is not int or feedback['stamp_ns']<=0
                    or not 0<=phase['sent_ros_ns']-feedback['stamp_ns']<=500000000
                    or not all(effort.finite(feedback[k]) for k in ('receipt_age_s','header_age_s'))
                    or not 0<=feedback['header_age_s']<=.5 or not 0<=feedback['receipt_age_s']+sent-sampled<=.5):
                raise ValueError('dispatch measured home feedback differs')
            if any(abs(v)>1e-8 for v in row['reference_velocities_m_s']):raise ValueError('prior reference not stationary')
            goal=effort.command(feedback['positions'][-2:],target,old_ff,previous_reference=row['reference_positions_m'])
            if not exact(phase['goal'],goal) or actual_goal_errors(phase['actual_goal'],goal):
                raise ValueError('declared or actual SDK hand command changed')
            uuid=phase['goal_uuid']
            if (not isinstance(uuid,list) or len(uuid)!=16 or not any(uuid)
                    or any(type(v) is not int or not 0<=v<=255 for v in uuid)):
                raise ValueError('hand action UUID missing')
            uuids.append(uuid)
            indices=phase['hold_sample_indices']
            if (not isinstance(indices,list) or not indices or any(type(i) is not int or not 0<=i<len(snapshots) for i in indices)
                    or indices!=list(range(indices[0],indices[-1]+1))
                    or not exact(phase['hold_samples'],[snapshots[i] for i in indices])):
                raise ValueError('holding proof is not the exact owned raw-message subsequence')
            if observe.hold_errors(phase['hold_samples'],target,-3. if index==0 else 0.,
                    terminal_ros_ns=phase['terminal_ros_ns'],terminal_monotonic_s=terminal):
                raise ValueError('one-second post-terminal holding proof failed')
            if phase['hold_samples'][-1]['observed_monotonic_s']>verified:
                raise ValueError('holding verdict predates final observed sample')
            previous_terminal=verified
        if uuids[0]==uuids[1] or snapshots[initial]['observed_monotonic_s']>phases[0]['sent_monotonic_s']:
            raise ValueError('action UUID reused or initial observation is late')
        if events[5]['requested_monotonic_s']<phases[-1]['verified_monotonic_s']:
            raise ValueError('controller profile restored before verified release')
        return []
    except (KeyError,ValueError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['bounded effort SDK exercise: '+str(error)]


class EffortInteraction:
    def __init__(self,environment):
        self.environment={key:environment[key] for key in ('ROS_DOMAIN_ID','GZ_PARTITION','ROS_LOCALHOST_ONLY','ROS_AUTOMATIC_DISCOVERY_RANGE')}
        self.hand=None;self.services={};self.maps=None;self.errors=[];self.verified=False;self.maps_verified=False

    def observe_services(self,values):self.services={name:list(types) for name,types in values if name in SERVICES}

    def check_maps(self):
        if not self.verified or self.hand is None or self.maps is None:return
        try:
            identity=self.hand['input_identity'];actual=self.maps['loaded_ros_libraries']
            if self.maps['actual_process_maps'] is not True or any(actual.get(path)!=identity['files_sha256'][path]
                    for path in identity['library_paths'].values()):
                raise ValueError('actual owned SDK controller/PID libraries differ')
            self.maps_verified=True
        except (KeyError,TypeError,ValueError) as error:self.errors.append(str(error))

    def observe_maps(self,maps):self.maps=deepcopy(maps);self.check_maps()

    def observe_hand(self,report):
        if self.hand is not None:
            if report!=self.hand:self.errors.append('effort exercise terminal changed')
            return
        self.hand=deepcopy(report);self.errors.extend(exercise_errors(report))
        if report.get('runtime_environment')!=self.environment:self.errors.append('child controller isolation differs')
        self.verified=not self.errors
        if self.verified:self.check_maps()

    def ready(self,elapsed):
        return (not self.errors and self.verified and self.maps_verified and elapsed>=30.
            and all(self.services.get(name)==[kind] for name,kind in SERVICES.items()))

    def report(self):
        return dict(spec=deepcopy(SPEC),graph='control_only',exercise='bounded_effort',hand_exercise=deepcopy(self.hand),
            observed_services=deepcopy(self.services),errors=self.errors[:],observer_sends_actions=False,
            child_hand_actions_expected=2,object_pick_or_arm_motion_claimed=False,exact_full_task_graph_claimed=False,
            controller_libraries_mapped=self.maps_verified)
