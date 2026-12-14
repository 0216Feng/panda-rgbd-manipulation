"""Explicit full-task effort evidence reader; never a legacy waveform alias."""
from copy import deepcopy

from . import bounded_hand_effort as effort,hand_effort_observation as observe
from .hand_effort_runtime import ARM_STOP_RESERVATION,CLOSE_GC_POLICY,POLICY,SPEC
from .hand_effort_control import POLICY as CONFIGURATION_POLICY
from .hand_effort_exercise import exact
from .hand_effort_sdk_probe import controller_identity
from .shared_hand_execution import recovery_stages,endpoint_errors,finite


def replay_controller(value):
    from control_msgs.msg import JointTrajectoryControllerState
    from rosidl_runtime_py.set_message import set_message_fields
    message=JointTrajectoryControllerState();set_message_fields(message,deepcopy(value['raw_message']))
    row=value['snapshot']
    expected=observe.sample(message,row['observed_ros_ns'],row['receipt_age_s'],row['observed_monotonic_s'])
    if not exact(row,expected):raise ValueError('raw task controller observation/reconstruction differs')
    if 'delivery' in value:observe.validate_delivery(value['delivery'],row)
    return row


def close_gc_report(runtime):
    policy=runtime.get('close_gc_policy','none')
    if policy not in ('none',CLOSE_GC_POLICY):
        raise ValueError('unknown closed-hold GC policy')
    windows=[]
    for hold in runtime.get('events',[]):
        if hold['kind']!='terminal_hold':
            continue
        row=hold.get('automatic_gc_deferral')
        if row is None:
            if policy==CLOSE_GC_POLICY and hold['target_m']==.024 and (hold['verified'] or hold['records']):
                raise ValueError('timed closed hold lacks its GC scope')
            continue
        if policy!=CLOSE_GC_POLICY or hold['target_m']!=.024 or row['policy']!=CLOSE_GC_POLICY:
            raise ValueError('GC scope applies only to the declared closed hold')
        start,end,deadline=(row[k] for k in ('started_monotonic_s','ended_monotonic_s','deadline_monotonic_s'))
        if (not all(effort.finite(v) for v in (start,end,deadline))
                or not hold['terminal_monotonic_s']<=hold['observed_monotonic_s']<=start<=end
                or deadline!=hold['terminal_monotonic_s']+5. or start>=deadline
                or type(row['original_enabled']) is not bool or row['enabled_during'] is not False
                or row['restored_enabled'] is not row['original_enabled']
                or row['exit_reason'] not in ('verified','failure','inactive','endpoint_teardown','executor_shutdown')):
            raise ValueError('closed-hold GC scope or state restoration differs')
        if (hold['verified'] and (row['exit_reason']!='verified'
                    or not hold['verified_monotonic_s']<=end<=deadline)
                or not hold['verified'] and row['exit_reason']=='verified'
                or any(not start<=record['snapshot']['observed_monotonic_s']<=end for record in hold['records'])):
            raise ValueError('closed-hold samples or continuation do not bind the GC scope')
        windows.append(dict(hold_sequence=hold['sequence'],duration_s=end-start,
                            verified=hold['verified'],original_enabled=row['original_enabled'],
                            restored_enabled=row['restored_enabled'],exit_reason=row['exit_reason']))
    return dict(policy=policy,windows=windows)


def configuration_errors(report,*,held=False):
    from rcl_interfaces.srv import GetParameters,SetParametersAtomically
    from controller_manager_msgs.srv import ListControllers
    from rosidl_runtime_py.set_message import set_message_fields
    from rclpy.parameter import parameter_value_to_python
    events=report['events'];base=None;reserved=False;restored=False;previous=None;read_after_restore=False
    if not isinstance(events,list) or not (5 if held else 6)<=len(events)<=33:raise ValueError('configuration event capacity/order differs')
    kinds=[event['kind'] for event in events]
    tail=['stop'] if held else ['restore','read_original','stop']
    middle=kinds[4:-len(tail)]
    if (report['policy']!=CONFIGURATION_POLICY or report['state']!='STOPPED'
            or report['motion_goals_sent']!=0 or report['failure_reason'] is not None
            or kinds[:4]!=['active_controller','read_original','reserve','read_reserved']
            or kinds[-len(tail):]!=tail or len(middle)%2
            or middle!=['active_controller','read_reserved']*(len(middle)//2)):
        raise ValueError('configuration admission/recheck/restoration order differs')
    for index,event in enumerate(events):
        if type(event['sequence']) is not int or event['sequence']!=index+1:raise ValueError('configuration sequence differs')
        kind=event['kind']
        if kind=='stop':
            if index!=len(events)-1 or event['pending_rpc'] is not False:raise ValueError('configuration stopped with unresolved RPC')
            continue
        a,b=event['requested_monotonic_s'],event['received_monotonic_s']
        if (not all(effort.finite(v) for v in (a,b)) or not 0<=b-a<=1. or previous is not None and a<previous
                or event['accepted'] is not True or event['error'] is not None or event.get('duplicate_callback')):
            raise ValueError('configuration RPC evidence invalid/late')
        previous=b
        if kind=='active_controller':
            response=ListControllers.Response();set_message_fields(response,deepcopy(event['response']));controller_identity(response)
        elif kind in ('read_original','read_reserved'):
            expected_reserved=kind=='read_reserved';names=list(effort.controller_requirements(reserved=expected_reserved))
            if event['request']['names']!=names:raise ValueError('controller parameter read request differs')
            response=GetParameters.Response();set_message_fields(response,deepcopy(event['response']))
            if len(response.values)!=len(names):raise ValueError('controller parameter read response incomplete')
            values={name:parameter_value_to_python(value) for name,value in zip(names,response.values)}
            if effort.controller_errors(values,reserved=expected_reserved):raise ValueError('effective controller values differ')
            if base is None:
                if expected_reserved:raise ValueError('reservation lacks baseline')
                base=values
            if kind=='read_reserved' and not reserved:raise ValueError('reserved values precede atomic acknowledgement')
            if kind=='read_original' and restored:read_after_restore=True
        elif kind in ('reserve','restore'):
            if base is None:raise ValueError('controller write has no original readback')
            request=SetParametersAtomically.Request();set_message_fields(request,deepcopy(event['request']))
            pairs=[(value.name,parameter_value_to_python(value.value)) for value in request.parameters]
            updates=effort.reservation_updates(base)
            expected=updates if kind=='reserve' else {key:base[key] for key in updates}
            if len(pairs)!=4 or len(dict(pairs))!=4 or not exact(dict(pairs),expected):raise ValueError('controller write changed undeclared parameters')
            if event['response']['result']['successful'] is not True:raise ValueError('controller atomic write not acknowledged')
            if kind=='reserve':
                if reserved or restored:raise ValueError('controller reservation repeated')
                reserved=True
            else:
                if not reserved or restored:raise ValueError('controller restoration repeated or premature')
                restored=True
        else:raise ValueError('unrecognized controller configuration event')
    if (not reserved or restored!= (not held) or read_after_restore!= (not held) or report['pending_rpc'] is not False
            or report['reservation_applied'] is not True or report['restoration_applied'] is not (not held)):
        raise ValueError('controller configuration/restoration incomplete')


def python_readback_errors(task,*,held_probe=False,initial_open_stop=False):
    try:
        if held_probe and initial_open_stop:raise ValueError('stop prefix scopes are mutually exclusive')
        retained=held_probe or initial_open_stop
        if held_probe and not (task.get('stopped_prefix_sha256') and task['calibrated_suffix_audit'].get('stopped_prefix_probe')
                and not any(e['phase']=='ATTACHED_TRANSFER' and e['controller_commanded'] for e in task['arm_timing_events'])):
            raise ValueError('held effort comparison requires a reached admission-only probe')
        if task['final_state']!=('FAILED' if retained else 'SUCCESS') or task['gripper_execution_policy']!=POLICY or not exact(task['shared_hand_execution_contract'],SPEC):
            raise ValueError('new effort task execution contract differs')
        runtime=task['hand_effort_runtime']
        waveform=runtime.get('release_waveform',effort.LINEAR_RELEASE)
        if waveform not in effort.RELEASE_WAVEFORMS:raise ValueError('unknown task release waveform')
        if initial_open_stop and not (task.get('arm_motion_cancel_probe') is True and waveform==effort.QUINTIC_RELEASE):
            raise ValueError('bounded initial-open evidence requires the canceled arm probe')
        if (runtime['policy']!=POLICY or not exact(runtime['effort_contract'],effort.SPEC) or runtime['finished'] is not True
                or runtime['mode']!='STOPPED' or runtime['contact_force_measured'] is not False):
            raise ValueError('task effort runtime scope/terminal differs')
        close_gc_report(runtime)
        configuration_errors(runtime['configuration'],held=retained)
        identity=runtime['input_identity']
        if identity['package_versions']!={'joint_trajectory_controller':'4.39.0','control_toolbox':'4.10.0'} or identity['model_limits_verified'] is not True:
            raise ValueError('controller/PID/model input admission missing')
        events=runtime['events']
        if (not isinstance(events,list) or not 1<=len(events)<=128
                or any(type(event['sequence']) is not int or event['sequence']!=i+1 for i,event in enumerate(events))):
            raise ValueError('task effort event sequence differs')
        admissions=[event for event in events if event['kind']=='command_admission']
        holds=[event for event in events if event['kind']=='terminal_hold']
        commands=task['gripper_command_history'];results=task['gripper_execution_results'];stages=recovery_stages(task)
        if held_probe:stages=stages[:-1]
        if initial_open_stop:stages=['gripper_open']
        if ([value['stage'] for value in commands]!=stages or [value['stage'] for value in results]!=stages
                or len(admissions)!=len(commands) or len(holds)!=len(commands)):
            raise ValueError('task effort command/result/hold coverage incomplete')
        end='restoration_skipped' if retained else 'restored_after_zero'
        if [event['kind'] for event in events]!=['command_admission','terminal_hold']*len(commands)+[end]:
            raise ValueError('task effort events include failure, missing or reordered ownership')
        previous_ff=0.;last_hold=None;seen_uuids=set()
        for command,outcome,admission,hold in zip(commands,results,admissions,holds):
            measured=command['path_audit']['measured_feedback'];target=.024 if command['stage']=='gripper_closed' else .035
            for feedback in (measured,outcome['measured_feedback']):
                if (not finite(feedback['positions'],9) or not finite(feedback['velocities'],9)
                        or any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(feedback['velocities']))
                        or any(not effort.finite(feedback[k]) or not 0<=feedback[k]<=.5 for k in ('header_age_s','receipt_age_s'))
                        or type(feedback['stamp_ns']) is not int or feedback['stamp_ns']<=0):
                    raise ValueError('task hand feedback is incomplete, moving or stale')
            row=replay_controller(admission['controller']);fresh=replay_controller(admission['dispatch_readback'])
            if (admission['dispatched'] is not True or admission['target_m']!=target or admission['previous_feedforward_n']!=previous_ff
                    or any(abs(v-previous_ff)>1e-6 for v in row['reconstructed_feedforward_n']+fresh['reconstructed_feedforward_n'])
                    or row['reference_positions_m']!=fresh['reference_positions_m']
                    or any(abs(v)>1e-8 for v in row['reference_velocities_m_s']+fresh['reference_velocities_m_s'])):
                raise ValueError('hand command previous effort/reference ownership differs')
            expected=effort.command(measured['positions'][-2:],target,previous_ff,previous_reference=row['reference_positions_m'],
                quintic_release=waveform==effort.QUINTIC_RELEASE and command['stage']=='gripper_open' and previous_ff==-3.)
            if (command['execution_policy']!=POLICY or command['effort_admission_sequence']!=admission['sequence']
                    or any(not exact(command[key],value) for key,value in expected.items())
                    or not exact(admission['command'],expected) or not exact(admission['measured_feedback'],measured)):
                raise ValueError('actual task effort command differs')
            samples=effort.audit_reference_samples(measured['positions'],row['reference_positions_m'],target)
            audit=command['path_audit']
            if (command['reference_audit_policy']!=effort.REFERENCE_AUDIT_POLICY or admission['reference_audit_policy']!=effort.REFERENCE_AUDIT_POLICY
                    or not exact(admission['samples'],samples) or not exact(audit['samples'],samples)
                    or type(audit['validated_samples']) is not int or audit['validated_samples']!=len(samples)
                    or audit['success'] is not True or audit['collision_policy_modified'] is not False):
                raise ValueError('full measured/reference/target collision envelope was not verified')
            owner=admission['owner'];phases=task['payload_contact_events']
            if (type(owner['sequence']) is not int or not 1<=owner['sequence']<=len(phases)
                    or phases[owner['sequence']-1]['phase']!=owner['phase']
                    or not exact(phases[owner['sequence']-1]['expected'],owner['expected'])
                    or phases[owner['sequence']-1]['apply_acknowledged'] is not True or phases[owner['sequence']-1]['errors']):
                raise ValueError('hand audit contact phase is not the acknowledged task-owned scene')
            if (outcome['policy']!=POLICY or type(outcome['action_status']) is not int or outcome['action_status']!=4
                    or type(outcome['error_code']) is not int or outcome['error_code']!=0 or outcome['success'] is not True
                    or outcome['action_failure_promoted'] is not False or endpoint_errors(outcome['measured_feedback'],target)
                    or outcome['effort_hold_sequence']!=hold['sequence'] or hold['verified'] is not True
                    or hold['terminal_ros_ns']!=outcome['terminal_ros_ns'] or hold['terminal_monotonic_s']!=outcome['terminal_monotonic_s']):
                raise ValueError('strict hand action/endpoint/hold binding failed')
            uuid=outcome['goal_uuid']
            if not isinstance(uuid,list) or len(uuid)!=16 or not any(uuid) or any(type(v) is not int or not 0<=v<=255 for v in uuid):
                raise ValueError('hand owned goal UUID missing')
            if tuple(uuid) in seen_uuids:raise ValueError('hand owned goal UUID reused')
            seen_uuids.add(tuple(uuid))
            times=[admission['observed_monotonic_s'],row['observed_monotonic_s'],fresh['observed_monotonic_s'],
                admission['dispatch_monotonic_s'],outcome['accepted_monotonic_s'],outcome['terminal_monotonic_s'],
                hold['observed_monotonic_s'],hold['verified_monotonic_s'],outcome['completed_monotonic_s']]
            # Admission records are created just after their source observation.
            if (not all(effort.finite(value) and value>=0 for value in times)
                    or not times[1]<=times[0]<=times[2]<=times[3]<=times[4]<=times[5]<=times[6]<=times[7]<=times[8]
                    or times[3]-times[0]>5. or times[4]-times[3]>5. or times[5]-times[4]>15.
                    or times[8]-times[5]>5.):
                raise ValueError('hand admission/action/holding clocks exceed owned bounds or reorder')
            rows=[replay_controller(record) for record in hold['records']]
            previous_ff=-3. if target==.024 else 0.
            if observe.hold_errors(rows,target,previous_ff,terminal_ros_ns=hold['terminal_ros_ns'],terminal_monotonic_s=hold['terminal_monotonic_s']):
                raise ValueError('task post-terminal holding evidence failed')
            if rows[-1]['observed_monotonic_s']>hold['verified_monotonic_s']:
                raise ValueError('holding evidence postdates verified continuation')
            gc_scope=hold.get('automatic_gc_deferral')
            if gc_scope is not None and gc_scope['ended_monotonic_s']>outcome['completed_monotonic_s']:
                raise ValueError('closed-hold GC restoration postdates hand continuation')
            if last_hold is not None and admission['dispatch_monotonic_s']<last_hold:raise ValueError('hand commands overlap verified holds')
            last_hold=hold['verified_monotonic_s']
        expected_ff=-3. if held_probe else 0.
        if previous_ff!=expected_ff or runtime['holding_feedforward_n']!=expected_ff:raise ValueError('wrong final held feedforward')
        if retained and (events[-1].get('reservation_retained') is not True or task.get('shared_hand_stop_unconfirmed')
                or not 0<=runtime['maximum_observed_command_output_n']<=20.+1e-6):
            raise ValueError('held reservation, output envelope or hand terminal differs')
        if initial_open_stop and events[-1].get('reason')!=ARM_STOP_RESERVATION:
            raise ValueError('expected retained zero-effort arm-stop termination')
        return []
    except (ValueError,TypeError,KeyError,AttributeError,IndexError,OverflowError) as error:
        return ['Full-task hand effort evidence: '+str(error)]
