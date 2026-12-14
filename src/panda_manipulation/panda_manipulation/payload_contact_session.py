"""Bounded read/merge/apply/read admission for the Python physical pipeline."""
from copy import deepcopy
from math import isfinite
import time

import yaml

from .shared_payload_contact import POLICY as CONTACT_POLICY, PHASES, TARGET, phase_acm, phase_errors, transition
from .execution_scene_readback import _snapshot, snapshot_errors
from .start_scene_admission import identity


def scene_snapshot(scene):
    from rosidl_runtime_py.convert import message_to_ordereddict
    return scene_dict_snapshot(message_to_ordereddict(scene))


def scene_dict_snapshot(value):
    value = deepcopy(value)
    result = dict(world=dict(collision_objects=[obj for obj in value['world']['collision_objects'] if obj['id'] == TARGET]),
                  robot_state=dict(attached_collision_objects=value['robot_state']['attached_collision_objects']),
                  allowed_collision_matrix=value['allowed_collision_matrix'])
    objects = result['world']['collision_objects'] + [body['object'] for body in result['robot_state']['attached_collision_objects']]
    # rosidl converts ROS char to a one-character string, unlike native YAML.
    for obj in objects:
        if not isinstance(obj['operation'], str) or len(obj['operation']) != 1:
            raise ValueError('unexpected ROS collision operation representation')
        obj['operation'] = ord(obj['operation'])
    return result


def ros_scene_fields(snapshot):
    result = deepcopy(snapshot)
    objects = result['world']['collision_objects'] + [body['object'] for body in result['robot_state']['attached_collision_objects']]
    for obj in objects:
        if type(obj['operation']) is not int or not 0 <= obj['operation'] <= 3:
            raise ValueError('invalid collision operation')
        obj['operation'] = bytes([obj['operation']])
    return result


HOME_ACK_POLICY = 'guarded_finished_scene_home_ack_v1'
FULL_SCENE_COMPONENTS = 1023
MAX_HOME_HANDOFF_S = .15


def home_ack_applies(fixed_pad, held, contact_policy, return_home=True):
    return fixed_pad is True and held is True and contact_policy == CONTACT_POLICY and return_home is True


def project_home_static(raw):
    """Preserve all obstacle geometry; omit only the per-publication stamp."""
    if (raw['is_diff'] is not False or raw['robot_state']['is_diff'] is not False
            or not raw['robot_model_name'] or raw['world']['octomap']['octomap']['data']):
        raise ValueError('Home requires a full authoritative scene without an unaccounted octomap')
    objects = raw['world']['collision_objects']
    ids = [obj['id'] for obj in objects]
    if not 2 <= len(ids) <= 64 or len(set(ids)) != len(ids) or any(not name for name in ids):
        raise ValueError('Home scene object inventory is missing or duplicated')
    static = []
    for obj in sorted(objects, key=lambda value: value['id']):
        if obj['id'] == TARGET:
            continue
        shape = deepcopy(obj)
        shape['header'].pop('stamp', None)
        static.append(shape)
    if not {'table', 'obstacle_block'} <= {obj['id'] for obj in static}:
        raise ValueError('Home scene lacks the table or obstacle')
    return dict(robot_model_name=raw['robot_model_name'], collision_objects=static,
                padding=sorted(raw['link_padding'], key=lambda r: r['link_name']),
                scale=sorted(raw['link_scale'], key=lambda r: r['link_name']))


def admitted_home_static(admission):
    if admission['verified'] is not True or admission['motion_commanded'] is not False:
        raise ValueError('Home scene requires the verified initial admission')
    try:
        return project_home_static(yaml.safe_load(admission['raw_scene_yaml']))
    except yaml.YAMLError as error:
        raise ValueError('invalid original Home scene readback YAML') from error


def observe_home_scene(raw, expected_static, now):
    observed = project_home_static(raw)
    if observed != expected_static or not isfinite(now):
        raise ValueError('Home scene static geometry/model differs from initial admission')
    return dict(policy=HOME_ACK_POLICY, requested_components=FULL_SCENE_COMPONENTS,
                static_scene=observed, static_sha256=identity(observed), observed_monotonic_s=now)


def bind_home_plan(event, now):
    ack = event.get('home_scene_ack', {})
    if (event['phase'] != 'FINISHED_WORLD' or event['apply_acknowledged'] is not True or event['errors']
            or ack.get('policy') != HOME_ACK_POLICY or 'plan_requested_monotonic_s' in ack
            or not 0 <= now - ack['observed_monotonic_s'] <= MAX_HOME_HANDOFF_S):
        raise ValueError('Home plan has no fresh unused FINISHED_WORLD readback')
    ack['plan_requested_monotonic_s'] = now


def home_ack_errors(result):
    policy = result.get('home_scene_ack_policy', 'none')
    try:
        events = result.get('payload_contact_events', [])
        acks = [e for e in events if 'home_scene_ack' in e]
        if policy == 'none' and not acks:
            return []
        if policy != HOME_ACK_POLICY or not home_ack_applies(result.get('fixed_pad_diagnostic'), result.get('enable_held_dispatch'),
                                           result.get('payload_contact_policy'), result.get('return_home_after_success')):
            raise ValueError('unguarded Home scene acknowledgment')
        finished = [event for event in events if event['phase'] == 'FINISHED_WORLD']
        if result['final_state'] == 'SUCCESS' and (not finished or acks != finished):
            raise ValueError('Home scene acknowledgment lacks a final scene readback')
        if not acks:
            return []
        expected = admitted_home_static(result['start_scene_admission'])
        budget_admissions = [e['monotonic_s'] for e in result['computation_budget']['events']
                             if e['kind'] == 'admission' and e['label'] == '/move_action']
        matched_requests = set()
        for event in acks:
            ack = event['home_scene_ack']
            if (event['phase'] != 'FINISHED_WORLD' or event['apply_acknowledged'] is not True
                    or ack['policy'] != HOME_ACK_POLICY or ack['requested_components'] != FULL_SCENE_COMPONENTS
                    or ack['static_scene'] != expected or ack['static_sha256'] != identity(expected)
                    or snapshot_errors(event['expected'], event['observed'])
                    or phase_errors(event['observed'], 'FINISHED_WORLD')):
                raise ValueError('Home scene acknowledgment changed after capture')
            stamp = ack['observed_monotonic_s']
            requested = ack.get('plan_requested_monotonic_s')
            if not isfinite(stamp) or (requested is not None and not 0 <= requested-stamp <= MAX_HOME_HANDOFF_S):
                raise ValueError('Home scene acknowledgment freshness differs')
            if result['final_state'] == 'SUCCESS':
                match = next((i for i, t in enumerate(budget_admissions)
                              if requested is not None and 0 <= t-requested <= MAX_HOME_HANDOFF_S
                              and i not in matched_requests), None)
                if match is None:
                    raise ValueError('Home scene acknowledgment does not bind a budgeted planning request')
                matched_requests.add(match)
        return []
    except (KeyError, ValueError, TypeError, AttributeError, IndexError, yaml.YAMLError) as error:
        return ['Home scene acknowledgment: ' + str(error)]


class PayloadContactSession:
    def __init__(self, node, read_client, apply_client):
        self.node, self.read_client, self.apply_client = node, read_client, apply_client
        self.phase = None
        self.expected = None
        self.events = []
        self.busy = False

    def rollback_failed_lift(self, evidence, next_callback, refresh):
        """Only the explicit measured rollback entry point bypasses nominal order."""
        from .payload_recovery import admission_errors
        errors = admission_errors(evidence)
        if self.phase != 'ATTACHED_LIFT' or errors or not callable(refresh):
            self.node.finish_failed('shared payload rollback: ' + '; '.join(
                errors or ['rollback requires verified attached-lift phase and live evidence refresh']))
            return
        self.update('APPROACH_WORLD', next_callback, recovery=deepcopy(evidence), recovery_refresh=refresh)

    def calibrate_attachment(self, evidence, next_callback, refresh):
        from .attachment_calibration import proposal_errors
        errors=proposal_errors(evidence)
        if self.phase!='ATTACHED_LIFT' or self.expected is None or errors or not callable(refresh):
            self.node.finish_failed('owned attachment calibration: '+ '; '.join(
                errors or ['verified attached-lift owner and observation refresh required']))
            return
        self.update('ATTACHED_LIFT',next_callback,calibration=deepcopy(evidence),calibration_refresh=refresh)

    def update(self, phase, next_callback, *, recovery=None, recovery_refresh=None,
               calibration=None, calibration_refresh=None):
        from moveit_msgs.msg import PlanningSceneComponents
        from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
        from rosidl_runtime_py.set_message import set_message_fields
        from tf2_ros import TransformException

        if not self.node.active:
            return
        if self.busy or len(self.events) >= 64:
            self.node.finish_failed('shared payload contacts: concurrent or oversized phase update')
            return
        self.busy = True
        started = time.monotonic()
        home_ack = phase == 'FINISHED_WORLD' and getattr(self.node, 'home_scene_ack_enabled', False)
        event = dict(sequence=len(self.events) + 1, phase=phase, apply_acknowledged=False,
                     expected=None, observed=None, errors=[], elapsed_s=0.0)
        if recovery is not None:
            event['recovery'] = deepcopy(recovery)
        if calibration is not None:
            event['calibration']=deepcopy(calibration)
            event['started_monotonic_s']=started
        self.events.append(event)

        def fail(reason):
            event['errors'].append(str(reason))
            event['elapsed_s'] = time.monotonic() - started
            self.busy = False
            if self.node.active:
                self.node.finish_failed(f'shared payload contacts {phase}: {reason}')

        def scope(scene):
            return scene_snapshot(scene)

        def request():
            value = GetPlanningScene.Request()
            value.components.components = (PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
                                           PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                           PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
            return value

        def finish_verified(observation=None):
            if not self.node.active:
                self.busy = False
                return
            errors=[]
            if calibration is not None:
                from .attachment_calibration import unchanged_errors,event_errors
                event['calibration_after']=deepcopy(observation)
                errors+=unchanged_errors(calibration,observation)
                # Elapsed time includes asynchronous freshness alignment.
                event['completed_monotonic_s']=time.monotonic()
                event['elapsed_s']=event['completed_monotonic_s']-started
                errors+=event_errors(event,self.expected)
            if recovery is not None:
                try:
                    from .payload_recovery import admitted_world_pose, unchanged_release_errors
                    event['recovery_after'] = deepcopy(recovery_refresh())
                    admitted_world_pose(event['recovery_after'], time.monotonic())
                    errors.extend(unchanged_release_errors(event['recovery'], event['recovery_after']))
                except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
                    errors.append(str(error))
            elapsed = (event['completed_monotonic_s']-started if calibration is not None else
                       time.monotonic()-started)
            if elapsed > 6.15:
                errors.append('phase update exceeded total wall budget')
            if errors:
                fail('; '.join(errors))
                return
            self.phase, self.expected, self.busy = phase, event['expected'], False
            event['elapsed_s'] = elapsed
            next_callback()

        def verified(response):
            if not self.node.active:
                self.busy=False
                return
            try:
                event['observed']=scope(response.scene)
                errors=snapshot_errors(event['expected'],event['observed'])+phase_errors(event['observed'],phase)
                if errors:
                    fail('; '.join(errors))
                    return
                if home_ack:
                    from rosidl_runtime_py.convert import message_to_ordereddict
                    event['home_scene_ack'] = observe_home_scene(message_to_ordereddict(response.scene),
                                                                 self.node.home_admitted_static, time.monotonic())
                if (phase == 'READY_WORLD' and event['sequence'] == 1
                        and getattr(self.node, 'enable_scene_ranked_pregrasp', False)):
                    from .scene_ranked_pregrasp import OBSERVATION, observe
                    event[OBSERVATION] = observe(self.node, response.scene)
                if calibration is not None:
                    calibration_refresh(finish_verified,fail)
                else:
                    finish_verified()
            except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
                fail(error)

        def applied(response):
            if not self.node.active:
                self.busy = False
                return
            if not response.success:
                fail('scene update was not acknowledged')
                return
            event['apply_acknowledged'] = True
            readback = request()
            if home_ack:
                readback.components.components = FULL_SCENE_COMPONENTS
            self.node.call_place_precheck_service(self.read_client, readback, verified, fail, timeout_s=2.0)

        def read(response):
            nonlocal recovery
            if not self.node.active:
                self.busy = False
                return
            try:
                if recovery is None:
                    transition(self.phase, phase)
                else:
                    from .payload_recovery import admitted_world_pose, unchanged_release_errors
                    if self.phase != 'ATTACHED_LIFT' or phase != 'APPROACH_WORLD':
                        raise ValueError('measured rollback phase order differs')
                    refreshed = deepcopy(recovery_refresh())
                    errors = unchanged_release_errors(recovery, refreshed)
                    if errors:
                        raise ValueError('; '.join(errors))
                    admitted_world_pose(refreshed, time.monotonic())
                    recovery = refreshed
                    event['recovery'] = deepcopy(recovery)
                before = scope(response.scene)
                if self.expected is not None:
                    errors = snapshot_errors(self.expected, before)
                    if errors:
                        raise ValueError('scene changed outside phase owner: ' + '; '.join(errors))
                elif before['robot_state']['attached_collision_objects']:
                    raise ValueError('another task owns an attached object')
                elif before['world']['collision_objects']:
                    _snapshot(before)
                event['before'] = deepcopy(before)
                if calibration is not None:
                    if recovery is not None or self.phase!='ATTACHED_LIFT' or phase!='ATTACHED_LIFT':
                        raise ValueError('calibration cannot change ownership or recovery phase')
                    def fresh_before(observation):
                        if not self.node.active:
                            self.busy=False
                            return
                        from .attachment_calibration import unchanged_errors
                        errors=unchanged_errors(calibration,observation)
                        if errors:fail('; '.join(errors));return
                        event['calibration_before']=deepcopy(observation)
                        apply_expected(before)
                    calibration_refresh(fresh_before,fail)
                else:
                    apply_expected(before)
            except (ValueError, KeyError, TypeError, AttributeError, IndexError, TransformException) as error:
                fail(error)

        def apply_expected(before):
            try:
                expected = self.expected_scene(before, phase, recovery=recovery,calibration=calibration)
                errors = phase_errors(expected, phase)
                if errors:
                    raise ValueError('; '.join(errors))
                event['expected'] = expected
                fields = ros_scene_fields(expected)
                update = ApplyPlanningScene.Request()
                update.scene.is_diff = True
                update.scene.robot_state.is_diff = True
                if calibration is None:
                    set_message_fields(update.scene.allowed_collision_matrix, deepcopy(expected['allowed_collision_matrix']))
                from moveit_msgs.msg import CollisionObject, AttachedCollisionObject
                if PHASES[phase][0]:
                    # MoveIt attaches before applying world diffs and removes the
                    # old world owner itself. A second REMOVE returns false.
                    attachment = AttachedCollisionObject()
                    set_message_fields(attachment, fields['robot_state']['attached_collision_objects'][0])
                    update.scene.robot_state.attached_collision_objects = [attachment]
                else:
                    obj = CollisionObject()
                    set_message_fields(obj, fields['world']['collision_objects'][0])
                    update.scene.world.collision_objects = [obj]
                    if self.phase is not None and PHASES[self.phase][0]:
                        removal = AttachedCollisionObject(link_name='panda_hand')
                        removal.object.id, removal.object.operation = TARGET, CollisionObject.REMOVE
                        update.scene.robot_state.attached_collision_objects = [removal]
                self.node.call_place_precheck_service(self.apply_client, update, applied, fail, timeout_s=2.0)
            except (ValueError, KeyError, TypeError, AttributeError, IndexError, TransformException) as error:
                fail(error)

        self.node.call_place_precheck_service(self.read_client, request(), read, fail, timeout_s=2.0)

    def expected_scene(self, before, phase, *, recovery=None,calibration=None):
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import CollisionObject, AttachedCollisionObject
        from shape_msgs.msg import SolidPrimitive
        from rclpy.time import Time
        from .geometry import compose_pose
        from .execution_scene_readback import _pose

        if calibration is not None:
            from .attachment_calibration import calibrated_scene
            if self.phase!='ATTACHED_LIFT' or phase!='ATTACHED_LIFT' or recovery is not None:
                raise ValueError('calibration is restricted to the current attached-lift phase')
            return calibrated_scene(before,calibration)
        result = deepcopy(before)
        result['allowed_collision_matrix'] = phase_acm(before['allowed_collision_matrix'], phase)
        attached = PHASES[phase][0]
        if self.phase is not None and PHASES[self.phase][0] == attached:
            # Retain the frozen box transform across contact-only changes.
            return result
        candidate = self.node.candidate
        if recovery is not None:
            from .payload_recovery import admitted_scene_pose
            pose_data = admitted_scene_pose(recovery)
            frame = 'world'
        else:
            data = candidate['object_in_hand_pose'] if attached else (
                candidate['desired_place_object_pose'] if self.phase is not None and PHASES[self.phase][0]
                else candidate['object_pose'])
            spec = _pose(data)
            frame = data['frame_id']
            if attached:
                if frame != 'panda_hand':
                    raise ValueError('candidate attachment frame differs')
            elif frame != 'world':
                transform = self.node.tf_buffer.lookup_transform('world', frame, Time()).transform
                raw = dict(position=dict(x=transform.translation.x, y=transform.translation.y, z=transform.translation.z),
                           orientation=dict(x=transform.rotation.x, y=transform.rotation.y,
                                            z=transform.rotation.z, w=transform.rotation.w))
                spec = compose_pose(_pose(raw), spec, 'world')
                frame = 'world'
            pose_data = spec.as_dict()
        pose = Pose()
        for axis in ('x', 'y', 'z'):
            setattr(pose.position, axis, float(pose_data['position'][axis]))
        for axis in ('x', 'y', 'z', 'w'):
            setattr(pose.orientation, axis, float(pose_data['orientation'][axis]))
        obj = CollisionObject(id=TARGET, operation=CollisionObject.ADD)
        obj.header.frame_id = frame
        obj.pose = pose
        identity = Pose()
        identity.orientation.w = 1.0
        shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.05, 0.05, 0.08])
        obj.primitives, obj.primitive_poses = [shape], [identity]
        from moveit_msgs.msg import PlanningScene
        geometry = PlanningScene()
        geometry.world.collision_objects = [] if attached else [obj]
        geometry.robot_state.attached_collision_objects = [AttachedCollisionObject(
            link_name='panda_hand', object=obj, touch_links=[])] if attached else []
        raw = scene_snapshot(geometry)
        result['world'], result['robot_state'] = raw['world'], raw['robot_state']
        return result
