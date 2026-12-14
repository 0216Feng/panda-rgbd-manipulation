"""One live calibrated transfer with a private, fully checked suffix."""
from copy import deepcopy
from math import isfinite

SERVICE = '/evaluate_calibrated_suffix'
STEP = 'ompl_to_pre_place'
POLICY = 'calibrated_neutral_suffix_v1'
PHASES = [('transfer', 'ATTACHED_TRANSFER', 2),
          *((f'descent_{i}', 'ATTACHED_DESCENT', 1) for i in range(1, 7)),
          ('retreat', 'RELEASED_CLEARANCE', 2), ('home', 'FINISHED_WORLD', 2)]


def _joints(value):
    from .neutral_pre_place import _joints as checked
    return checked(value['name'], value['position'])


def _digest(value):
    return isinstance(value, str) and len(value) == 64 and set(value) <= set('0123456789abcdef')


def decode_projected_command(value):
    from moveit_msgs.msg import RobotTrajectory
    from rosidl_runtime_py.set_message import set_message_fields
    prepared=RobotTrajectory()
    set_message_fields(prepared,deepcopy(value))
    return prepared


def _confirmed(anchor, current):
    from .neutral_pre_place import ARM, FINGERS
    a, b = anchor['feedback'], current['feedback']
    if (a['joint_names'] != list(ARM + FINGERS) or b['joint_names'] != a['joint_names']
            or len(a['positions']) != 9 or len(b['positions']) != 9 or len(b['velocities']) != 9):
        return False
    return (all(current[k] == anchor[k] for k in ('source_event_sequence', 'source_expected', 'place', 'pre_place'))
            and all(0. <= b[k] <= .15 for k in ('header_age_s','receipt_age_s'))
            and 0 < a['stamp_ns'] <= b['stamp_ns']
            and all(isfinite(x) and isfinite(y) and abs(x-y) <= (.001 if i<7 else .0001)
                    for i,(x,y) in enumerate(zip(a['positions'],b['positions'])))
            and all(isfinite(v) and abs(v) <= (.02 if i<7 else .002) for i,v in enumerate(b['velocities'])))


def retryable_transfer(checks, events, anchor):
    """Only retry a typed, unsent first-stage path-limit refusal."""
    from .low_attitude_transfer import checked
    from .neutral_pre_place import FIELD, verified
    try:
        first, = checks
        sequence = first['private_prediction_sequence']
        event = events[sequence - 1]
        return (first['success'] is False and first[FIELD].get('seed_policy') is None
                and first[FIELD]['goal'] == anchor['pre_place']
                and event['source_scene_event_sequence'] == anchor['source_event_sequence']
                and event['source_expected'] == anchor['source_expected']
                and verified(first, events, calibrated=True) and checked(first, events, rejected=True))
    except (ValueError, KeyError, TypeError, IndexError):
        return False


def retry_evidence(audit, events):
    from .neutral_pre_place import FIELD, LIFT_SEED
    first = audit.get('transfer_seed_retry')
    checks = audit['checks']
    current = checks[0].get(FIELD) if checks else None
    if first is None:
        return current is None or current.get('seed_policy') is None
    if not retryable_transfer([first], events, audit['anchor']) or 'common_prefix' in audit:
        return False
    if current is None:
        return not checks and audit['preview_passed'] is False
    return (current.get('seed_policy') == LIFT_SEED
            and current['goal'] == first[FIELD]['goal']
            and current['lift_joint_names'] == first[FIELD]['lift_joint_names']
            and current['lift_joint_positions'] == first[FIELD]['lift_joint_positions']
            and (not audit['preview_passed'] and 'private_prediction_sequence' not in current
                 or first['private_prediction_sequence'] < current['private_prediction_sequence'] <= len(events)))


def verified(audit, events, *, after_transfer=False):
    """Bind the transfer command candidate and every preview to one held owner."""
    from .neutral_pre_place import ARM, FINGERS, verified as verified_ik
    from .nominal_release_clearance import STAGE, errors as clearance_errors
    from .low_attitude_transfer import FIELD as ATTITUDE, SERVICE as ATTITUDE_SERVICE, checked
    from .velocity_limited_descent import MIN_SUFFIX_CLEARANCE
    try:
        rows = audit['checks']
        phases=PHASES[1:] if after_transfer else PHASES
        prefix=[] if after_transfer else ['transfer']
        if (audit['policy'] != POLICY or (not after_transfer and not retry_evidence(audit, events)) or
                [r['stage'] for r in rows] != [*prefix, *(s for s, _, _ in PHASES[1:7]),
                                               'release_state', 'retreat', 'home']
                or any(r['success'] is not True or r['executed'] is not False for r in rows)
                or (not after_transfer and not verified_ik(rows[0], events, calibrated=True))):
            return False
        anchor = audit['anchor']
        initial = dict(zip(anchor['feedback']['joint_names'], anchor['feedback']['positions']))
        if 'common_prefix' in audit:
            if after_transfer:return False
            positions = audit['common_prefix']['endpoint']
            if len(positions) != 7 or not all(isfinite(x) for x in positions):
                return False
            initial.update(zip(ARM,positions))
        previous = initial
        index = audit['prediction_floor'] if after_transfer else 0
        if type(index) is not int or not 0<=index<len(events):return False
        for row, (stage, phase, mode) in zip((r for r in rows if r['stage'] != 'release_state'), phases):
            sequence = row['private_prediction_sequence']
            if type(sequence) is not int or not index < sequence <= len(events):
                return False
            event = events[sequence - 1]
            request = event['request']
            expected = ATTITUDE_SERVICE if stage=='transfer' and ATTITUDE in row else SERVICE
            if (event['sequence'] != sequence or event['service'] != expected
                    or event['mode'] != mode or request['mode'] != mode
                    or event['phase'] != phase or request['phase'] != phase
                    or event['source_phase'] != 'ATTACHED_TRANSFER' or request['source_phase'] != event['source_phase']
                    or event['source_scene_event_sequence'] != anchor['source_event_sequence']
                    or event['source_expected'] != anchor['source_expected'] or event['executed'] is not False
                    or event['errors'] or event['source_validation_errors'] or event['fraction'] != 1.
                    or event['source_acquisition_report']['valid'] is not True
                    or not _digest(event['calibrated_suffix_path_sha256'])):
                return False
            if expected==ATTITUDE_SERVICE and not checked(row,events):
                return False
            start = _joints(request['start_state']['joint_state'])
            if stage == 'retreat':
                if (any(start[n] != previous[n] for n in ARM) or any(start[n] != .035 for n in FINGERS)
                        or clearance_errors(event) or event[STAGE]['distance_m'] < MIN_SUFFIX_CLEARANCE):
                    return False
            elif start != previous:
                return False
            previous = _joints(event['calibrated_suffix_endpoint'])
            if stage == 'transfer' and (audit['input_trajectory_sha256'] != event['calibrated_suffix_path_sha256']
                    or audit['transfer_endpoint'] != [previous[n] for n in ARM]):
                return False
            length = row['joint_path_length_rad']
            if (type(length) not in (int, float) or not isfinite(length) or length < 0.
                    or length > {'transfer': 4.5, 'retreat': 1.5, 'home': float('inf')}.get(stage, .5)):
                return False
            if mode == 1 and not 0. < row['trajectory_quality']['duration_s'] <= 15.:
                return False
            index = sequence
        return True
    except (ValueError, KeyError, TypeError, AttributeError, IndexError):
        return False


class Execution:
    def __init__(self, node, *, publish_audit=True):
        from .placement_fallback import owned_loaded_state
        from .post_lift_refresh import selected_calibration
        from .private_loaded_reverse import execution_anchor
        session = node.payload_contact_session
        selected_calibration(session.events,node.post_lift_refresh_policy,node.post_lift_refresh_events)
        self.node = node
        self.anchor = execution_anchor(node)
        self.state, _ = owned_loaded_state(node)
        feedback = self.anchor['feedback']
        self.state.joint_state.name = feedback['joint_names']
        self.state.joint_state.position = feedback['positions']
        self.state.joint_state.velocity = []
        self.state.joint_state.effort = []
        self.audit = dict(policy=POLICY, anchor=deepcopy(self.anchor), checks=[], preview_passed=False)
        self.prefix = getattr(node,'grip_compare_prefix',None)
        if publish_audit:node.calibrated_suffix_audit = self.audit

    def start(self):
        from .private_loaded_reverse import verify_attachment
        stopped=getattr(self.node,'stopped_prefix_fixture',None)
        if stopped is not None:
            from .stopped_prefix_probe import probe
            verify_attachment(self.node,'pre_transfer_attachment_check',lambda:probe(self,stopped))
            return
        bridge=getattr(self.node,'calibrated_bridge_fixture',None)
        if bridge is not None:
            from .calibrated_bridge_probe import run
            verify_attachment(self.node,'pre_transfer_attachment_check',lambda:run(self,bridge))
        else:
            verify_attachment(self.node, 'pre_transfer_attachment_check', self.preview)

    def preview(self, *, lift_seed=False):
        from .computation_budget import BudgetExceeded
        from .loaded_path_precheck import LoadedPathPrecheck
        from .neutral_pre_place import probe
        from .private_loaded_reverse import LoadedFeedbackStale,verify_anchor
        from .shared_arm_timing import trajectory_digest
        n = self.node
        try:
            n.computation_budget.check()
            verify_anchor(n, self.anchor)
            if self.prefix:
                from .grip_compare_prefix import verify_arm
                positions=self.prefix['body']['positions']
                verify_arm(self.anchor['feedback']['positions'][:7],positions[0])
                self.audit['common_prefix']=dict(fixture_id=self.prefix['prior_id'],endpoint=positions[-1][:])
        except LoadedFeedbackStale as error:
            from .preview_joint_refresh import FIELD,refresh
            self.audit['preview_joint_refusal']=deepcopy(error.observation)
            if getattr(n,'enable_release_first_pre_place',False) and not self.prefix and FIELD not in self.audit:
                refresh(self,error,lambda:self.preview(lift_seed=lift_seed),
                        lambda why:n.finish_failed('calibrated suffix preview start: '+why))
            else:
                n.finish_failed('calibrated suffix preview start: '+str(error))
            return
        except (ValueError, KeyError, TypeError, AttributeError, BudgetExceeded) as error:
            n.finish_failed('calibrated suffix preview start: ' + str(error))
            return

        def completed(passed, checks, reason):
            self.audit.update(checks=checks, preview_reason=reason)
            if not n.active:
                return
            if not passed:
                if (not lift_seed and 'projection_replan' not in self.audit and not self.prefix and not getattr(n,'grip_compare_ik_prior',None)
                        and getattr(n,'enable_low_attitude_transfer',False)
                        and retryable_transfer(checks, n.private_prediction_events, self.anchor)):
                    self.audit['transfer_seed_retry'] = deepcopy(checks[0])
                    self.audit['checks'] = []
                    self.preview(lift_seed=True)
                    return
                n.finish_failed('calibrated suffix preview: ' + reason)
                return
            try:
                n.computation_budget.check()
                self.audit['confirmed_anchor'] = verify_anchor(n, self.anchor)
                trajectory = trial.trajectories['transfer']
                self.audit['input_trajectory_sha256'] = trajectory_digest(trajectory)
                self.audit['transfer_endpoint'] = list(trajectory.joint_trajectory.points[-1].positions)
                if 'projection_replan' in self.audit:
                    from .projection_replan import duplicate_path
                    if duplicate_path(self.audit,self.audit['input_trajectory_sha256']):
                        self.audit['duplicate_transfer_rejected']=True
                        raise ValueError('single replan reproduced the refused input trajectory')
                if not verified(self.audit, n.private_prediction_events):
                    raise ValueError('preview source or connected path evidence differs')
                self.audit['preview_passed'] = True
            except (ValueError, KeyError, TypeError, AttributeError, BudgetExceeded) as error:
                n.finish_failed('calibrated suffix dispatch: ' + str(error))
                return
            self.tail=(trajectory,trial.trajectory_starts['transfer'])
            if self.prefix:
                from .grip_compare_prefix import STEP as PREFIX,trajectory as make_prefix
                n.handle_successful_trajectory(PREFIX,None,make_prefix(self.prefix),
                    'common_prefix_whole_suffix_prevalidated',self.after_prefix,self.state)
            else:
                self.dispatch_tail()

        trial = LoadedPathPrecheck(n, n.candidate, self.state, completed, calibrated_suffix=True)
        trial.state = deepcopy(self.state)
        if self.prefix:
            from .neutral_pre_place import ARM
            q=dict(zip(ARM,self.audit['common_prefix']['endpoint']))
            joints=trial.state.joint_state
            joints.position=[q.get(n,p) for n,p in zip(joints.name,joints.position)]
        trial.place, trial.pre_place = deepcopy(self.anchor['place']), deepcopy(self.anchor['pre_place'])
        self.audit['checks'] = trial.checks
        if lift_seed:
            probe(trial, lift_seed=True)
        else:
            probe(trial)

    def dispatch_tail(self):
        n=self.node
        trajectory,start=self.tail
        n.current_start_state=n.end_state_from_trajectory(trajectory)
        n.handle_successful_trajectory(STEP,'pre_place_pose',trajectory,
            'calibrated_whole_suffix_prevalidated',self.after_transfer,start)

    def after_prefix(self):
        from .private_loaded_reverse import verify_attachment
        verify_attachment(self.node,'common_prefix_attachment_check',self.confirm_prefix_endpoint)

    def confirm_prefix_endpoint(self):
        from .grip_compare_prefix import verify_arm
        from .private_loaded_reverse import execution_anchor
        try:
            current=execution_anchor(self.node)
            verify_arm(current['feedback']['positions'][:7],self.audit['common_prefix']['endpoint'])
            if any(current[k]!=self.anchor[k] for k in ('source_expected','source_event_sequence','place','pre_place')):
                raise ValueError('common prefix changed the held owner or calibrated goal')
            self.audit['tail_anchor']=deepcopy(current)
            self.anchor=current
        except (ValueError,KeyError,TypeError,AttributeError) as error:
            self.node.finish_failed('common prefix endpoint: '+str(error))
            return
        self.dispatch_tail()

    def await_retimed(self, event, trajectory, ready, failed):
        from .carry_time_law import geometry_digest
        from .computation_budget import BudgetExceeded
        from .private_loaded_reverse import verify_anchor
        from .neutral_pre_place import ARM
        from .transfer_spline_projection import await_guarded_anchor
        from .grip_compare_prefix import STEP as PREFIX, require_combined, trajectory as make_prefix
        from .shared_arm_timing import trajectory_digest
        from .low_attitude_transfer import FIELD
        prefix=event['step']==PREFIX
        proof=self.audit.get('common_prefix')
        expected_digest=trajectory_digest(make_prefix(self.prefix)) if prefix else self.audit['input_trajectory_sha256']
        expected_end=proof['endpoint'] if prefix else self.audit['transfer_endpoint']
        path = trajectory.joint_trajectory
        endpoint = list(path.points[-1].positions)
        if (self.audit['preview_passed'] is not True or event['input_trajectory_sha256'] != expected_digest
                or list(path.joint_names) != list(ARM) or len(endpoint) != 7 or
                any(not isfinite(a) or abs(a-b) > 1e-6 for a,b in zip(endpoint,expected_end))):
            raise ValueError('retimed calibrated transfer changed the previewed endpoint')
        if prefix:
            forecast=self.audit['checks'][0][FIELD]
            require_combined(event['transfer_dispatch_guard'],
                             dict(duration_ns=forecast['duration_ns'],joint_path_rad=forecast['length_rad']))
        elif proof:
            require_combined(proof['dispatch_guard'],event['transfer_dispatch_guard'])

        def accepted():
            try:
                current=verify_anchor(self.node, self.anchor)
                if prefix:
                    from rosidl_runtime_py.convert import message_to_ordereddict
                    proof.update(confirmation=current,timing_sequence=event['sequence'],
                        dispatch_guard=deepcopy(event['transfer_dispatch_guard']),
                        prepared_command=message_to_ordereddict(trajectory))
                else:
                    self.audit['retimed_confirmation'] = current
                    self.audit['retimed_endpoint'] = endpoint
                    self.audit['arm_timing_sequence'] = event['sequence']
                    if getattr(self.node,'loaded_transfer_watch_policy','none')!='none':
                        self.audit['transfer_command_geometry_sha256'] = geometry_digest(trajectory)
                    if 'spline_projection' in event:
                        from rosidl_runtime_py.convert import message_to_ordereddict
                        self.audit['projected_transfer_command'] = message_to_ordereddict(trajectory)
                    if getattr(self.node,'grip_compare_ik_prior',None) is not None:
                        from rosidl_runtime_py.convert import message_to_ordereddict
                        self.audit['grip_compare_prepared_command'] = message_to_ordereddict(trajectory)
            except (ValueError, KeyError, TypeError, AttributeError, BudgetExceeded) as error:
                failed(str(error))
                return
            ready(trajectory)

        record,key=(proof,'feedback_wait') if prefix else (self.audit,'retimed_feedback_wait')
        record[key]={}
        await_guarded_anchor(self.node,self.anchor,record[key],accepted,failed)

    def schedule_retimed(self, event, trajectory, constraints, ready, failed):
        from .computation_budget import BudgetExceeded
        from .loaded_transfer_duration import MAXIMUM_DURATION_NS, command_schedule
        from .shared_arm_timing import trajectory_digest
        from .transfer_dispatch_guard import record_path
        from .transfer_spline_projection import project_async, verify_async
        node = self.node

        def verify_candidate(candidate, proof, *, projected):
            if not node.active:return
            duration=proof['duration_ns' if projected else 'command_duration_ns']
            if duration>MAXIMUM_DURATION_NS:
                failed('calibrated timing exceeds the unchanged 40 second transfer limit');return

            def guarded(guard):
                if not node.active:return
                try:
                    refusals=record_path(event,candidate)
                    if refusals:
                        failed('; '.join(refusals));return
                    if projected:
                        source_digest=(event['acceleration_repair']['corrected_sha256'] if 'acceleration_repair' in event
                                       else event['first_pass_reference'][event['first_pass_reference'].get('selected','first')+'_sha256'] if 'first_pass_reference' in event
                                       else trajectory_digest(trajectory))
                        if proof['source_sha256']!=source_digest:
                            raise ValueError('projection source differs from admitted reference')
                        event.update(spline_projection=proof,spline_guard=guard,projection_reference_sha256=source_digest)
                    else:
                        event.update(time_stretch=proof,calibrated_time_stretch_guard=guard,
                                     unstretched_trajectory_sha256=trajectory_digest(trajectory))
                    event['retimed_duration_ns']=duration
                    self.await_retimed(event,candidate,ready,failed)
                except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
                    failed(str(error))

            verify_async(node,candidate,constraints,event['source_expected'],guarded,failed)

        if getattr(node,'enable_flat_transfer_spline_projection',False):
            select=getattr(node,'select_projection_reference',False)
            if getattr(node,'enable_first_pass_reference',False) or select:
                try:
                    node.computation_budget.admit('geometry_selected_reference' if select else 'matched_straight_preview_reference')
                    from .first_pass_reference import bind,check_projected
                    first=self.tail[0]
                    if (not node.active or self is not node.private_loaded_execution or node.arm_timing_events[-1] is not event
                            or any(e['stage']==STEP for e in node.arm_action_deadline_events)):
                        raise ValueError('first-pass command already attempted or no longer owned')
                    evidence=bind(first,trajectory,event,self.audit,select=select)
                    choice=evidence.get('selected','first')
                    event['first_pass_reference']=evidence
                    def first_checked(candidate,proof):
                        try:
                            if choice=='first':evidence['segment_hull_bound_rad']=check_projected(first,candidate)
                            node.computation_budget.check()
                        except (ValueError,TypeError,RuntimeError) as error:
                            failed(str(error));return
                        verify_candidate(candidate,proof,projected=True)
                    project_async(node,first if choice=='first' else trajectory,first_checked,failed,calibrated_rest=True)
                except (ImportError,OSError,KeyError,ValueError,TypeError,RuntimeError) as error:
                    failed(str(error))
                return
            def refused(reason):
                from .projection_refusal import PREFIX,record
                try:
                    if reason.startswith(PREFIX):
                        event['projection_refused_reference']=record(event,trajectory,reason)
                except (OSError,ValueError,KeyError,TypeError,RuntimeError) as error:
                    event['projection_refusal_capture_error']=str(error)
                if 'projection_refused_reference' in event and getattr(node,'enable_acceleration_repair',False):
                    try:
                        node.computation_budget.admit('isolated_acceleration_reconstruction')
                        from .isolated_acceleration import prepare,check_projected
                        if (not node.active or self is not node.private_loaded_execution or node.arm_timing_events[-1] is not event
                                or any(e['stage']==STEP for e in node.arm_action_deadline_events)
                                or any(e.get('controller_commanded') or 'acceleration_repair' in e
                                       for e in node.arm_timing_events if e['phase']=='ATTACHED_TRANSFER')):
                            raise ValueError('repair ownership, command or attempt count differs')
                        corrected,receipt=prepare(trajectory,event)
                        event['acceleration_repair']=receipt
                        del event['projection_refused_reference']
                        def checked(candidate,proof):
                            try:
                                receipt['projected_segment_hull_bound_rad']=check_projected(corrected,candidate)
                                node.computation_budget.check()
                            except (RuntimeError,ValueError,TypeError) as error:
                                failed(str(error));return
                            verify_candidate(candidate,proof,projected=True)
                        project_async(node,corrected,checked,failed,calibrated_rest=True)
                        return
                    except (ImportError,OSError,KeyError,TypeError,ValueError,RuntimeError) as error:
                        event['acceleration_repair_refusal']=str(error)
                if 'projection_refused_reference' in event and getattr(node,'enable_projection_replan',False):
                    from .projection_replan import retry
                    try:
                        if retry(self,event,reason):return
                    except (OSError,ValueError,KeyError,TypeError,IndexError,RuntimeError) as error:
                        event['projection_replan_rejection']=str(error)
                failed(reason)
            project_async(node,trajectory,lambda candidate,proof:verify_candidate(candidate,proof,projected=True),refused,
                          calibrated_rest=True)
        elif getattr(node,'enable_flat_transfer_time_stretch',False):
            candidate,proof=command_schedule(trajectory,True)
            verify_candidate(candidate,proof,projected=False)
        else:
            self.await_retimed(event,trajectory,ready,failed)

    def after_transfer(self):
        from .private_loaded_reverse import verify_attachment
        verify_attachment(self.node,'post_transfer_attachment_check',self.confirm_endpoint)

    def confirm_endpoint(self):
        from .velocity_limited_descent import measured_state, verify_start
        n = self.node
        try:
            _, feedback = measured_state(n)
            verify_start(feedback,self.audit['transfer_endpoint'])
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            n.finish_failed('calibrated pre-place endpoint: ' + str(error))
            return
        self.audit['measured_transfer_endpoint'] = feedback
        n.after_pre_place()


def readback_errors(task, enabled):
    try:
        if task.get('select_projection_reference') or any(e.get('first_pass_reference',{}).get('policy')=='geometry_selected_reference_v1'
                for e in task.get('arm_timing_events',[])):
            from .first_pass_reference import verify_selection
            verify_selection(task)
        if task.get('enable_acceleration_repair') or any('acceleration_repair' in e for e in task.get('arm_timing_events',[])):
            from .isolated_acceleration import verify_repair
            verify_repair(task)
        if task.get('enable_projection_replan') or (task.get('calibrated_suffix_audit') or {}).get('projection_replan'):
            from .projection_replan import verify_retry
            verify_retry(task)
        if task.get('enable_calibrated_suffix',False) is not enabled:
            raise ValueError('requested and effective options differ')
        if enabled:
            from .post_lift_refresh import readback_errors as refresh_errors
            errors = refresh_errors(task)
            if errors:
                raise ValueError('; '.join(errors))
        audit = task.get('calibrated_suffix_audit')
        events = task.get('private_prediction_events',[])
        previews = [e for e in events if e.get('service') == SERVICE]
        if not enabled and (audit is not None or previews):
            raise ValueError('unrequested calibrated preview')
        if audit is None:
            if previews or enabled and task.get('final_state')=='SUCCESS':
                raise ValueError('calibrated preview missing')
            return []
        if 'bridge_probe' in audit:
            from .calibrated_bridge_probe import verify_record
            verify_record(task,audit)
            return []
        from .grip_compare_prefix import STEP as PREFIX, require_combined, validate, verify_command, verify_arm
        fixture=task.get('grip_compare_prefix')
        all_commands=[e for e in task.get('arm_timing_events',[]) if e['phase']=='ATTACHED_TRANSFER'
                      and e.get('controller_commanded')]
        prefixes=[e for e in all_commands if e['step']==PREFIX]
        commands=[e for e in all_commands if e['step']!=PREFIX]
        from .preview_joint_refresh import FIELD as REFRESH,validate as validate_refresh
        if REFRESH in audit:
            if task.get('enable_release_first_pre_place') is not True or fixture:
                raise ValueError('unexpected measured preview refresh')
            validate_refresh(audit[REFRESH],audit['anchor'])
            if audit[REFRESH]['outcome']!='VERIFIED' and (audit['preview_passed'] or all_commands):
                raise ValueError('unverified preview refresh advanced to transfer')
        if (not retry_evidence(audit, events) or 'transfer_seed_retry' in audit and (
                fixture or task.get('grip_compare_ik_prior') or task.get('enable_low_attitude_transfer') is not True)):
            raise ValueError('calibrated pre-place seed retry evidence differs')
        if not audit['preview_passed']:
            if all_commands or task.get('final_state')=='SUCCESS':
                raise ValueError('unchecked calibrated transfer was commanded')
            return []
        if not verified(audit,events):
            raise ValueError('calibrated preview source or connected path evidence differs')
        if fixture:
            proof=audit['common_prefix']
            if (validate(fixture,task['grip_compare_ik_prior'])['prior_id']!=proof['fixture_id']
                    or fixture['body']['positions'][-1]!=proof['endpoint'] or len(prefixes)>1):
                raise ValueError('common transfer prefix evidence differs')
            if prefixes:
                verify_command(task,prefixes[0])
            if commands:
                prefix,=prefixes
                if (prefix['executed'] is not True or prefix['sequence']>=commands[0]['sequence']
                        or audit['common_prefix_attachment_check']['passed'] is not True):
                    raise ValueError('tail was dispatched without the completed prefix')
                verify_arm(audit['tail_anchor']['feedback']['positions'][:7],proof['endpoint'])
                require_combined(prefix['transfer_dispatch_guard'],commands[0]['transfer_dispatch_guard'])
        elif prefixes or 'common_prefix' in audit:
            raise ValueError('unexpected comparison prefix')
        if commands:
            from .transfer_dispatch_guard import rejection_reasons
            from .transfer_spline_projection import validate_anchor_wait
            validate_anchor_wait(audit['retimed_feedback_wait'])
            command,=commands
            if task.get('enable_flat_transfer_time_stretch') is True:
                from .loaded_transfer_duration import validate_calibrated_stretch, validate_calibrated_stretch_scope
                validate_calibrated_stretch_scope(calibrated=True,low_attitude=task.get('enable_low_attitude_transfer'),
                    watch=task.get('loaded_transfer_watch_policy'),clock=task.get('loaded_transfer_pose_clock'),
                    clearance=command['clearance']['policy'],fixed_prefix=fixture is not None)
                validate_calibrated_stretch(command)
                if audit['transfer_command_geometry_sha256']!=command['time_stretch']['geometry_sha256']:
                    raise ValueError('calibrated stretch geometry identity differs')
            elif 'time_stretch' in command or 'calibrated_time_stretch_guard' in command:
                raise ValueError('unrequested calibrated time stretch')
            if task.get('enable_flat_transfer_spline_projection') is True:
                from .carry_time_law import geometry_digest
                from .loaded_transfer_duration import validate_calibrated_stretch_scope
                from .shared_arm_timing import trajectory_digest
                from .transfer_spline_projection import calibrated_rest_proof, validate_record
                validate_calibrated_stretch_scope(calibrated=True,low_attitude=task.get('enable_low_attitude_transfer'),
                    watch=task.get('loaded_transfer_watch_policy'),clock=task.get('loaded_transfer_pose_clock'),
                    clearance=command['clearance']['policy'],fixed_prefix=fixture is not None)
                projection=command['spline_projection']
                validate_record(projection,command['spline_guard'],command['retimed_trajectory_sha256'],command['retimed_duration_ns'])
                prepared=decode_projected_command(audit['projected_transfer_command'])
                rest=projection['calibrated_rest']
                if task.get('enable_first_pass_reference') or task.get('select_projection_reference') or 'first_pass_reference' in command:
                    from .first_pass_reference import readback
                    expected_rest=readback(task,command,prepared)
                else:
                    expected_rest=calibrated_rest_proof(command['timing']['timing_raw_start_velocities'],rest['first_interval_ns'])
                if (projection['source_sha256']!=command['projection_reference_sha256']
                        or audit['transfer_command_geometry_sha256']!=projection['geometry_sha256']
                        or geometry_digest(prepared)!=projection['geometry_sha256']
                        or trajectory_digest(prepared)!=projection['command_sha256']
                        or any(prepared.joint_trajectory.points[0].velocities)
                        or rest!=expected_rest
                        or command.get('path_constraints_checked') is not True):
                    raise ValueError('calibrated projection source or geometry identity differs')
            elif any(key in command for key in ('spline_projection','spline_guard','projection_reference_sha256')):
                raise ValueError('unrequested calibrated spline projection')
            if (command['step']!=STEP or command['sequence']!=audit['arm_timing_sequence']
                    or command['input_trajectory_sha256']!=audit['input_trajectory_sha256']
                    or command['source_expected']!=audit['anchor']['source_expected']
                    or audit['pre_transfer_attachment_check']['passed'] is not True
                    or not _confirmed(audit.get('tail_anchor',audit['anchor']),audit['retimed_confirmation'])
                    or len(audit['retimed_endpoint']) != 7
                    or any(not isfinite(a) or abs(a-b) > 1e-6 for a,b in
                           zip(audit['retimed_endpoint'],audit['transfer_endpoint']))
                    or rejection_reasons(command['transfer_dispatch_guard'])):
                raise ValueError('controller transfer differs from the checked preview')
        if task.get('final_state')=='SUCCESS':
            from .velocity_limited_descent import verify_start
            if len(commands)!=1 or not audit['post_transfer_attachment_check']['passed']:
                raise ValueError('calibrated transfer completion proof missing')
            verify_start(audit['measured_transfer_endpoint'],audit['transfer_endpoint'])
        return []
    except (KeyError, TypeError, ValueError, AttributeError, IndexError) as error:
        return ['calibrated suffix: '+str(error)]
