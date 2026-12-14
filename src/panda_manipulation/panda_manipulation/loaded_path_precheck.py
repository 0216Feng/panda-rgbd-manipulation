"""Read-only, request-local nominal pick/place path lookahead."""

from copy import deepcopy
from math import isfinite
from types import SimpleNamespace

from .geometry import compose_pose, pose_from_dict
from .placement_precheck import placement_precheck_request

TIGHT_TRANSFER_GOAL = 'tight_nominal_transfer_goal_v1'
TRANSFER_GOAL_POSITION_M = .0005
TRANSFER_GOAL_ORIENTATION_RAD = .005


def valid_nominal_transfer_fallback(report, events):
    """Prove the unsent OMPL alternative retained the rejected Cartesian request's goal and scene."""
    from .open_reverse_branch import geometric_rejection
    try:
        prior=report['cartesian_transfer_refusal']
        first=prior['private_prediction_sequence']
        second=report['private_prediction_sequence']
        if (report['stage']!='transfer' or prior['stage']!='transfer'
                or prior['success'] is not False or prior['executed'] is not False
                or report['executed'] is not False
                or prior['nominal_payload_attached'] is not True or report['nominal_payload_attached'] is not True
                or type(first) is not int or type(second) is not int or not 1<=first<second<=len(events)
                or not geometric_rejection(events,prior,1,'ATTACHED_TRANSFER')):
            return False
        old,new=events[first-1],events[second-1]
        a,b=old['request'],new['request']
        goal,=b['motion_plan_request']['goal_constraints']
        position,=goal['position_constraints']
        orientation,=goal['orientation_constraints']
        target,=a['waypoints']
        pose,=position['constraint_region']['primitive_poses']
        policy=report.get('nominal_transfer_goal_policy')
        if policy not in (None,TIGHT_TRANSFER_GOAL):
            return False
        tolerance=.04
        if policy==TIGHT_TRANSFER_GOAL:
            sphere,=position['constraint_region']['primitives']
            if sphere['type']!=2 or sphere['dimensions']!=[TRANSFER_GOAL_POSITION_M]:
                return False
            tolerance=TRANSFER_GOAL_ORIENTATION_RAD
        return (old['sequence']==first and new['sequence']==second and new['mode']==b['mode']==2
                and new['phase']==b['phase']=='ATTACHED_TRANSFER' and new['executed'] is False
                and old['source_phase']==a['source_phase']==new['source_phase']==b['source_phase']=='APPROACH_WORLD'
                and old['source_expected']==new['source_expected']
                and a['start_state']==b['start_state'] and a['payload']==b['payload']
                and pose==target and orientation['orientation']==target['orientation']
                and position['header']['frame_id']==orientation['header']['frame_id']==a['header']['frame_id']
                and position['link_name']==orientation['link_name']=='panda_hand'
                and all(orientation[f'absolute_{axis}_axis_tolerance']==tolerance for axis in 'xyz'))
    except (ValueError, KeyError, TypeError, AttributeError, IndexError):
        return False


def advance_predicted_state(state, trajectory):
    """Carry fingers and attached geometry across arm-only trajectory endpoints."""
    path = trajectory.joint_trajectory
    if not path.points or not path.joint_names:
        raise ValueError("planned path has no joint endpoint")
    values = list(path.points[-1].positions)
    if len(path.joint_names) != len(values) or not all(isfinite(v) for v in values):
        raise ValueError("invalid planned joint endpoint")
    advanced = deepcopy(state)
    positions = dict(zip(advanced.joint_state.name, advanced.joint_state.position))
    positions.update(zip(path.joint_names, values))
    advanced.joint_state.name = list(positions)
    advanced.joint_state.position = list(positions.values())
    advanced.joint_state.velocity = []
    advanced.joint_state.effort = []
    advanced.is_diff = True
    return advanced


class LoadedPathPrecheck:
    """Drive existing MoveIt APIs; no execution or global-scene publisher exists here."""

    def __init__(self, node, candidate, contact_state, complete, *, velocity_limited_descent=False,
                 calibrated_suffix=False):
        self.node = node
        self.candidate = deepcopy(candidate)
        self.complete = complete
        self.checks = []
        self.finished = False
        self.released_object = None
        self.state = None
        self.contact_state = contact_state
        self.trajectories = {}
        self.trajectory_starts = {}
        self.calibrated_suffix = calibrated_suffix
        self.velocity_limited_descent = velocity_limited_descent or getattr(node,'enable_continuous_loaded_descent',False)

    def finish(self, passed, reason):
        if self.finished:
            return
        self.finished = True
        self.complete(passed, self.checks, reason)

    def start(self):
        n = self.node
        try:
            request = placement_precheck_request(
                self.candidate, self.contact_state, n.precheck_target_dimensions,
                n.group_name, n.end_effector_link, n.gripper_closed_position,
                n.place_object_clearance_m,
                shared_contract=getattr(n, "shared_grasp_contract", None),
                payload_contact_policy=getattr(n, "payload_contact_policy", "legacy"),
                object_pose_goal=getattr(n,'owned_attachment_calibration_policy','none')=='python_owned_attachment_pose_calibration_v2',
            )
            self.state = request.ik_request.robot_state
            goal = request.ik_request.pose_stamped
            self.place = {
                "frame_id": goal.header.frame_id,
                "position": {k: getattr(goal.pose.position, k) for k in ("x", "y", "z")},
                "orientation": {k: getattr(goal.pose.orientation, k) for k in ("x", "y", "z", "w")},
            }
            self.pre_place = deepcopy(self.place)
            self.pre_place["position"]["z"] += max(0.05, n.pre_place_height_offset)
            self.cartesian("lift", self.candidate["lift_pose"], self.transfer)
        except (ValueError, KeyError, TypeError) as exc:
            self.finish(False, f"lookahead input invalid: {exc}")

    def record(self, stage):
        report = {"stage": stage, "executed": False, "success": False,
                  "nominal_payload_attached": self.released_object is None}
        self.checks.append(report)
        return report

    def reject(self, report, reason):
        report["reason"] = reason
        self.finish(False, f"{report['stage']}: {reason}")

    def accept(self, report, trajectory, next_stage, limit=None):
        from .pick_plan_pipeline import joint_path_length
        try:
            rows = [list(point.positions) for point in trajectory.joint_trajectory.points]
            length = joint_path_length(rows)
            report['joint_path_length_rad']=length
            if not isfinite(length) or (limit is not None and length > limit):
                if isfinite(length) and limit is not None:
                    report['quality_rejection']=dict(kind='joint_path_length',value=length,limit=limit)
                    report['quality_path_witness']=dict(joint_names=list(trajectory.joint_trajectory.joint_names),positions=rows)
                self.reject(report, f"path length {length:.3f}rad exceeds limit {limit}")
                return
            if self.calibrated_suffix or getattr(self.node,'loaded_reverse_branch_policy','none')!='none':
                self.trajectory_starts[report['stage']]=deepcopy(self.state)
                self.trajectories[report['stage']]=deepcopy(trajectory)
            self.state = advance_predicted_state(self.state, trajectory)
        except (ValueError, TypeError) as exc:
            self.reject(report, str(exc))
            return
        report.update(success=True, joint_path_length_rad=length)
        next_stage()

    def cartesian(self, stage, target, next_stage):
        from .carry_prefix_lift_branch import fixture_for
        n = self.node
        report = self.record(stage)
        fixture = fixture_for(n, self.candidate, stage)
        is_descent = stage.startswith("descent_")
        from .loaded_placement_margin import required,grade,observation
        margin_required=required(n,stage)
        request = n.make_cartesian_request(
            target, n.cartesian_retry_max_step, start_state_override=deepcopy(self.state),
            step_name=(f"cartesian_place_descent_stage_{stage.split('_')[-1]}" if is_descent
                       else "cartesian_to_place" if stage == "transfer" else "cartesian_lift"),
        )
        request.avoid_collisions = True
        if is_descent and getattr(n,'enable_continuous_loaded_descent',False):
            next_index=int(stage.split('_')[-1])
            for following in self.descent_stages[next_index:next_index+2]:
                if following['frame_id']!=request.header.frame_id:
                    self.reject(report,'continuous descent horizon frame differs')
                    return
                request.waypoints.append(n.to_pose(following))

        def result(response):
            fraction = float(response.fraction)
            required = 1. if fixture is not None else max(0.98, n.cartesian_min_fraction)
            report.update(fraction=fraction, required_fraction=required,
                          moveit_error_code=int(response.error_code.val))
            if response.error_code.val != 1 or not isfinite(fraction) or fraction < required:
                self.reject(report, "collision-checked Cartesian path incomplete")
                return
            if fixture is not None:
                from .carry_prefix_lift_branch import FIELD, proof, rejection_for, verify_scope
                try:
                    verify_scope(fixture,getattr(n,'start_scene_admission',None) or {},self.candidate['candidate_id'])
                    report[FIELD] = proof(fixture, self.candidate, report, n.private_prediction_events)
                except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
                    n.finish_failed('private nominal lift branch evidence: '+str(error))
                    return
                if not report[FIELD]['passed']:
                    self.reject(report, rejection_for(fixture))
                    return
            if margin_required:
                report['loaded_goal_margin']=grade(response.goal_clearance)
                if not report['loaded_goal_margin']['passed']:
                    value=report['loaded_goal_margin']
                    self.reject(report,f"nominal loaded goal margin={value['measurement']['distance_m']:.6f}m "
                                f"below required={value['required_margin_m']:.6f}m")
                    return
            if is_descent:
                from .pick_plan_pipeline import (
                    joint_trajectory_quality_metrics, place_descent_trajectory_quality_error,
                )
                trajectory = response.solution.joint_trajectory
                metrics = joint_trajectory_quality_metrics(
                    list(trajectory.joint_names), list(trajectory.points))
                report["trajectory_quality"] = metrics
                quality_error = place_descent_trajectory_quality_error(
                    f"cartesian_place_descent_stage_{stage.split('_')[-1]}", metrics,
                    n.place_descent_max_trajectory_duration_s,
                    n.place_descent_max_joint_path_length_rad)
                if quality_error is not None:
                    if metrics["duration_s"] > n.place_descent_max_trajectory_duration_s:
                        from .open_reverse_branch import record_descent_duration_refusal
                        record_descent_duration_refusal(n, report, trajectory)
                    self.reject(report, quality_error)
                    return
            self.accept(report, response.solution, next_stage,
                        n.place_descent_max_joint_path_length_rad if is_descent
                        else n.place_transfer_max_joint_path_length if stage == "transfer" else None)

        if getattr(n, 'payload_contact_policy', 'legacy') != 'legacy':
            from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
            from .payload_prediction import prediction_request, call_prediction
            query = prediction_request(n, self.state, self.state.attached_collision_objects[0].object,
                                       'ATTACHED_DESCENT' if is_descent else
                                       'ATTACHED_TRANSFER' if stage == 'transfer' else 'ATTACHED_LIFT',
                                       EvaluatePayloadPrediction.Request.CARTESIAN, cartesian=request)
            query.measure_palm_goal_clearance=margin_required
            def predicted(value):
                if fixture is not None and value.fraction == 1.:
                    from .carry_prefix_lift_branch import record_endpoint
                    try:
                        record_endpoint(n.private_prediction_events, report, value)
                    except (ValueError, KeyError, TypeError, AttributeError) as error:
                        n.finish_failed('private nominal lift endpoint evidence: '+str(error))
                        return
                result(SimpleNamespace(fraction=value.fraction, solution=value.trajectory,
                    error_code=value.error_code, goal_clearance=observation(value) if margin_required else None))
            options = {'velocity_limited': True} if is_descent and self.velocity_limited_descent else {}
            if self.calibrated_suffix:
                options['calibrated_suffix'] = True
            def rejected(reason):
                if stage=='transfer' and getattr(n,'enable_transfer_duration_guard',False):
                    from .open_reverse_branch import geometric_rejection
                    if geometric_rejection(n.private_prediction_events,report,1,'ATTACHED_TRANSFER'):
                        report['reason']=reason
                        self.checks.pop()
                        self.plan('transfer',target,next_stage,n.place_transfer_max_joint_path_length,
                                  cartesian_refusal=report)
                        return
                self.reject(report,reason)
            call_prediction(n, query, report, predicted, rejected, **options)
        else:
            n.call_place_precheck_service(n.cartesian_client, request, result,
                                         lambda reason: self.reject(report, reason))

    def transfer(self):
        if getattr(self.node,'online_outside_connection',False):
            from .outside_route import nominal
            nominal(self);return
        if not self.calibrated_suffix and getattr(self.node,'enable_release_first_pre_place',False):
            from .release_first_pre_place import start
            start(self);return
        if getattr(self.node,'loaded_reverse_branch_policy','none')!='none':
            self.private_reverse_place_branch()
            return
        if (getattr(self.node,'enable_low_attitude_transfer',False)
                or (getattr(self.node,'enable_neutral_pre_place',False)
                    and self.candidate.get('tilted_grasp_standoff_m')==.004)):
            from .neutral_pre_place import probe
            probe(self)
            return
        if self.node.use_cartesian_pre_place_transfer:
            self.cartesian("transfer", self.pre_place,
                           self.descent)
            return
        if (getattr(self.node, 'payload_contact_policy', 'legacy') == 'legacy' and
                abs(float(self.candidate.get("grasp_pitch_offset_deg", 0.0))) > 0):
            self.reverse_place_branch()
            return
        self.plan("transfer", self.pre_place, self.descent,
                  self.node.place_transfer_max_joint_path_length)

    def private_reverse_place_branch(self):
        from .private_loaded_reverse import Probe
        from .pick_plan_pipeline import rank_reverse_joint_branches
        report=self.record('private_reverse_place_branch')
        report['probe_audit_index']=len(self.node.loaded_reverse_probe_audits)
        def completed(checks):
            report['seed_checks']=checks
            branches=rank_reverse_joint_branches(self.state,checks)[:3]
            if not branches:
                self.reject(report,'no valid private loaded reverse descent branch');return
            report['attempts']=[]
            self.check_place_branch(branches,0,report)
        Probe(self.node,self.state,self.place,self.pre_place,'nominal_precheck',completed,
              candidate_id=self.candidate['candidate_id']).start()

    def reverse_place_branch(self):
        from .reverse_approach_probe import ReverseApproachProbe
        from .pick_plan_pipeline import normalized_joint_limit_margin, rank_reverse_joint_branches
        candidate = deepcopy(self.candidate)
        candidate["grasp_pose"] = deepcopy(self.place)
        candidate["pre_grasp_pose"] = deepcopy(self.pre_place)
        report = self.record("reverse_place_branch")

        def completed(checks):
            report["seed_checks"] = checks
            branches = rank_reverse_joint_branches(self.state, checks)[:3]
            if not branches:
                self.reject(report, "no valid loaded reverse descent branch")
                return
            report["attempts"] = []
            self.check_place_branch(branches, 0, report)

        ReverseApproachProbe(self.node, candidate, deepcopy(self.state),
                             normalized_joint_limit_margin, completed,
                             collect_all=True).start()

    def check_place_branch(self, branches, index, report):
        if self.finished:
            return
        if index >= len(branches):
            reasons = "; ".join(
                f"seed={attempt['seed_index']}: {attempt['reason']}"
                for attempt in report["attempts"])
            self.reject(report, "all bounded loaded placement branches failed; " + reasons)
            return
        branch = branches[index]
        attempt = {"seed_index": branch["seed_index"], "executed": False,
                   "success": False,
                   "loaded_state_max_joint_delta_rad": branch["loaded_state_max_joint_delta_rad"]}
        report["attempts"].append(attempt)
        initial = self.state.joint_state

        def completed(passed, checks, reason):
            if self.finished:
                return
            attempt.update(success=passed, checks=checks, reason=reason)
            if not passed:
                if getattr(self.node,'loaded_reverse_branch_policy','none')!='none':
                    from .private_loaded_reverse import typed_suffix_failure
                    if not typed_suffix_failure(self.node,checks,binding=(initial.name,initial.position,branch)):
                        self.node.finish_failed('private nominal suffix failed without typed geometry/quality evidence');return
                self.check_place_branch(branches, index + 1, report)
                return
            report.update(success=True, selected_seed_index=branch["seed_index"])
            self.selected_trial=trial
            self.checks.extend(checks)
            self.state = deepcopy(trial.state)
            self.released_object = deepcopy(trial.released_object)
            self.finish(True, reason)

        # Every branch starts from the same loaded lift endpoint. Failed
        # descent/release states must not seed the next nominal trial.
        trial = LoadedPathPrecheck(self.node, self.candidate, self.contact_state, completed)
        trial.state = deepcopy(self.state)
        trial.place, trial.pre_place = deepcopy(self.place), deepcopy(self.pre_place)
        positions = dict(zip(branch["pre_grasp_joint_names"], branch["pre_grasp_joint_positions"]))
        trial.plan("transfer", trial.pre_place, trial.descent,
                   self.node.place_transfer_max_joint_path_length,
                   joint_target=[positions[f"panda_joint{i}"] for i in range(1, 8)])

    def descent(self):
        from .pick_plan_pipeline import interpolated_place_descent_poses
        self.descent_stages = interpolated_place_descent_poses(
            self.pre_place, self.place, self.node.place_descent_stage_count
        )
        self.descend_stage(0)

    def descend_stage(self, index):
        if index == len(self.descent_stages):
            self.release()
            return
        self.cartesian(f"descent_{index + 1}", self.descent_stages[index],
                       lambda: self.descend_stage(index + 1))

    def plan(self, stage, target, next_stage, limit=None, joint_target=None, trajectory_proposal=None,
             cartesian_refusal=None, neutral_pre_place=None):
        from moveit_msgs.action import MoveGroup
        from .loaded_transfer_length_bound import GOAL_TOLERANCE_RAD
        n = self.node
        report = self.record(stage)
        if cartesian_refusal is not None:
            report['cartesian_transfer_refusal']=deepcopy(cartesian_refusal)
            report['nominal_transfer_goal_policy']=TIGHT_TRANSFER_GOAL
        if neutral_pre_place is not None:
            from .neutral_pre_place import FIELD, TIGHT_GOAL_TOLERANCE_RAD
            report[FIELD]=deepcopy(neutral_pre_place)
        goal = MoveGroup.Goal()
        if joint_target is not None:
            tolerance=GOAL_TOLERANCE_RAD if neutral_pre_place is None else TIGHT_GOAL_TOLERANCE_RAD
            goal.request = n.make_joint_motion_plan_request(
                joint_target, deepcopy(self.state), n.grasp_prevalidation_planner_id(), tolerance)
        elif stage == "home":
            goal.request = n.make_home_motion_plan_request()
            goal.request.start_state = deepcopy(self.state)
        else:
            goal.request = n.make_motion_plan_request(
                n.to_pose_stamped(target), deepcopy(self.state), True,
                n.grasp_prevalidation_planner_id(),
                orientation_tolerance=TRANSFER_GOAL_ORIENTATION_RAD if cartesian_refusal is not None else .04,
            )
            if cartesian_refusal is not None:
                constraint=goal.request.goal_constraints[0].position_constraints[0]
                constraint.constraint_region.primitives[0].dimensions=[TRANSFER_GOAL_POSITION_M]
        from .loaded_transfer_orientation import apply
        low_attitude=stage=='transfer' and getattr(n,'enable_low_attitude_transfer',False)
        try:
            orientation=apply(n,stage,goal.request,target)
            if orientation is not None:report['loaded_transfer_orientation']=orientation
            if low_attitude:
                from .low_attitude_transfer import constraint
                if joint_target is None or neutral_pre_place is None:
                    raise ValueError('low-attitude transfer requires a fresh neutral joint goal')
                goal.request.path_constraints=constraint(target)
        except (ValueError,KeyError,TypeError,AttributeError) as error:
            n.finish_failed('loaded transfer orientation admission: '+str(error));return
        if getattr(n, 'payload_contact_policy', 'legacy') != 'legacy':
            from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
            from .payload_prediction import prediction_request, call_prediction
            phase = ('FINISHED_WORLD' if stage == 'home' else
                     'RELEASED_CLEARANCE' if stage == 'retreat' else 'ATTACHED_TRANSFER')
            payload = (self.released_object if self.released_object is not None else
                       self.state.attached_collision_objects[0].object)
            query = prediction_request(n, self.state, payload, phase,
                                       EvaluatePayloadPrediction.Request.PLAN, plan=goal.request)
            if stage == 'retreat' and (getattr(n,'enable_continuous_loaded_descent',False) or getattr(n,'model_palm_clearance',False)):
                query.measure_release_start_clearance = True
            if (stage == 'transfer' and joint_target is not None
                    and getattr(n,'loaded_reverse_branch_policy','none')=='private_loaded_reverse_seed_v1'):
                from .loaded_transfer_length_bound import FIELD, exceeds, request_witness
                from .computation_budget import BudgetExceeded
                try:
                    n.computation_budget.check()
                    proof=request_witness(query.motion_plan_request,query.start_state,joint_target,limit)
                except (ValueError,KeyError,TypeError,AttributeError,OverflowError,BudgetExceeded) as error:
                    n.finish_failed('private transfer length-bound admission: '+str(error));return
                if exceeds(proof):
                    report[FIELD]=proof
                    self.reject(report, f"joint-goal length lower bound {proof['lower_bound_rad']:.3f}rad exceeds limit {limit}")
                    return
            def predicted(value):
                if low_attitude:
                    from .low_attitude_transfer import FIELD, refusals, checked
                    event=n.private_prediction_events[report['private_prediction_sequence']-1]
                    report[FIELD]=deepcopy(event[FIELD])
                    reasons=refusals(report[FIELD])
                    if reasons:
                        self.reject(report,'; '.join(reasons))
                        return
                    if not checked(report,n.private_prediction_events):
                        n.finish_failed('low-attitude transfer proof differs from its timed request')
                        return
                if cartesian_refusal is not None and not valid_nominal_transfer_fallback(report,n.private_prediction_events):
                    n.finish_failed('nominal transfer fallback does not preserve the refused request')
                    return
                if neutral_pre_place is not None:
                    from .neutral_pre_place import verified
                    if not verified(report,n.private_prediction_events,calibrated=self.calibrated_suffix):
                        n.finish_failed('neutral pre-place transfer lost its checked IK or lift state')
                        return
                report['moveit_error_code'] = int(value.error_code.val)
                trajectory=value.trajectory
                if trajectory_proposal is not None:
                    try:
                        trajectory=trajectory_proposal(trajectory,report)
                    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
                        n.finish_failed('transfer geometric hint proposal: '+str(error));return
                self.accept(report, trajectory, next_stage, limit)

            options = {'calibrated_suffix': True} if self.calibrated_suffix else {}
            if low_attitude:
                options['low_attitude'] = True
            call_prediction(n, query, report, predicted, lambda reason: self.reject(report, reason), **options)
            return
        goal.planning_options = n.make_planning_options()
        goal.planning_options.plan_only = True
        scene = goal.planning_options.planning_scene_diff
        scene.is_diff = True
        scene.robot_state = deepcopy(self.state)
        scene.robot_state.is_diff = True
        if self.released_object is not None:
            scene.world.collision_objects = [deepcopy(self.released_object)]

        def response(wrapper):
            report["moveit_error_code"] = int(wrapper.result.error_code.val)
            if wrapper.status != 4 or wrapper.result.error_code.val != 1:
                self.reject(report, "plan-only action failed: "
                            f"status={wrapper.status}, code={wrapper.result.error_code.val}")
                return
            self.accept(report, wrapper.result.planned_trajectory, next_stage, limit)

        def accepted(handle):
            if not handle.accepted:
                self.reject(report, "plan-only goal rejected")
                return
            adapter = SimpleNamespace(service_is_ready=lambda: True,
                                      call_async=lambda _: handle.get_result_async())
            def failed(reason):
                handle.cancel_goal_async()
                self.reject(report, reason)
            n.call_place_precheck_service(adapter, None, response, failed,
                                         timeout_s=max(10.0, n.allowed_planning_time + 5.0))

        adapter = SimpleNamespace(service_is_ready=n.move_client.server_is_ready,
                                  call_async=n.move_client.send_goal_async)
        n.call_place_precheck_service(adapter, goal, accepted,
                                     lambda reason: self.reject(report, reason))

    def release(self):
        from moveit_msgs.srv import GetPositionFK
        n = self.node
        report = self.record("release_state")
        request = GetPositionFK.Request()
        request.header.frame_id = self.place["frame_id"]
        request.fk_link_names = [n.end_effector_link]
        request.robot_state = deepcopy(self.state)

        def response(value):
            if value.error_code.val != 1 or len(value.pose_stamped) != 1:
                self.reject(report, "planned release endpoint FK failed")
                return
            stamped = value.pose_stamped[0]
            if stamped.header.frame_id != self.place["frame_id"]:
                self.reject(report, "unexpected release FK frame")
                return
            actual_hand = {
                "frame_id": stamped.header.frame_id,
                "position": {k: getattr(stamped.pose.position, k) for k in ("x", "y", "z")},
                "orientation": {k: getattr(stamped.pose.orientation, k) for k in ("x", "y", "z", "w")},
            }
            report.update(success=True, actual_hand_pose=actual_hand,
                          release_finger_position_m=n.gripper_open_position,
                          nominal_released_object_pose=compose_pose(
                              pose_from_dict(actual_hand),
                              pose_from_dict(self.candidate["object_in_hand_pose"]),
                              self.place["frame_id"]).as_dict())
            self.apply_release(actual_hand)

        n.call_place_precheck_service(n.precheck_fk_client, request, response,
                                     lambda reason: self.reject(report, reason))

    def apply_release(self, actual_hand):
        from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
        n = self.node
        placed = compose_pose(pose_from_dict(actual_hand),
                              pose_from_dict(self.candidate["object_in_hand_pose"]),
                              self.place["frame_id"])
        payload = next(body for body in self.state.attached_collision_objects
                       if body.object.id == "target_cube")
        self.released_object = deepcopy(payload.object)
        self.released_object.header.frame_id = placed.frame_id
        # Canonical calibrated payloads store the local pose in object.pose.
        # The released world primitive already contains that transform.
        from geometry_msgs.msg import Pose
        self.released_object.pose=Pose()
        self.released_object.pose.orientation.w=1.
        self.released_object.primitive_poses = [n.to_pose(placed.as_dict())]
        self.released_object.operation = CollisionObject.ADD
        remove = AttachedCollisionObject()
        remove.link_name = n.end_effector_link
        remove.object.id = "target_cube"
        remove.object.operation = CollisionObject.REMOVE
        self.state.attached_collision_objects = [
            body for body in self.state.attached_collision_objects if body.object.id != "target_cube"
        ] + ([remove] if getattr(n, 'payload_contact_policy', 'legacy') == 'legacy' else [])
        for index, name in enumerate(self.state.joint_state.name):
            if name in ("panda_finger_joint1", "panda_finger_joint2"):
                self.state.joint_state.position[index] = n.gripper_open_position
        retreat = deepcopy(self.pre_place)
        retreat["position"]["z"] = max(retreat["position"]["z"],
                                        self.place["position"]["z"] + n.release_clearance_height)
        self.plan("retreat", retreat, self.home, n.release_retreat_max_joint_path_length)

    def home(self):
        self.plan("home", None, lambda: self.finish(True, "nominal loaded path and release recovery checked"))
