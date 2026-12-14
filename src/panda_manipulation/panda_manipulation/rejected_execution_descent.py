"""Bounded, read-only endpoint observations after an actual descent rejection."""

from copy import deepcopy
from math import isfinite
from time import monotonic


def measured_scene_state(scene_state, measured):
    names = list(measured.joint_state.name)
    positions = list(measured.joint_state.position)
    required = {f"panda_joint{i}" for i in range(1, 8)} | {
        "panda_finger_joint1", "panda_finger_joint2"}
    if (len(names) != len(positions) or len(set(names)) != len(names)
            or not required.issubset(names) or not all(isfinite(p) for p in positions)):
        raise ValueError("complete finite measured arm/finger seed required")
    state = deepcopy(scene_state)
    state.joint_state = deepcopy(measured.joint_state)
    state.joint_state.velocity = []
    state.joint_state.effort = []
    state.is_diff = False
    return state


class RejectedExecutionDescent:
    """No scene writes, recovery, execution actions or alternate-home seeds."""

    def __init__(self, node, step, target, original_reason, complete):
        self.node = node
        self.target = deepcopy(target)
        self.complete = complete
        self.finished = False
        self.report = dict(
            diagnostic="rejected_execution_descent_endpoint", step=step,
            original_failure_reason=original_reason, executed=False,
            collision_policy_modified=False, endpoint_only=True,
            scene_transactionally_locked=False, service_timeout_s=2.0,
            maximum_service_calls=3, measured_seed_max_age_s=0.5,
            target_hand_pose=deepcopy(target))

    def finish(self, reason):
        if self.finished:
            return
        self.finished = True
        self.report["reason"] = reason
        self.complete(deepcopy(self.report))

    def call(self, client, request, callback):
        if self.finished:
            return

        def received(response):
            if self.finished:
                return
            try:
                callback(response)
            except (ValueError, TypeError, KeyError, AttributeError) as exc:
                self.finish(f"diagnostic response invalid: {exc}")

        self.node.call_place_precheck_service(
            client, request, received, self.finish, timeout_s=2.0)

    def start(self):
        from moveit_msgs.msg import PlanningSceneComponents, RobotState
        from moveit_msgs.srv import GetPlanningScene
        try:
            joint = getattr(self.node, "latest_joint_state", None)
            received = getattr(self.node, "latest_joint_state_received_monotonic_s", None)
            if joint is None or received is None:
                raise ValueError("measured seed unavailable; no home fallback")
            age = monotonic() - received
            self.report["measured_seed_age_s"] = age if isfinite(age) else None
            if not isfinite(age) or not 0.0 <= age <= 0.5:
                raise ValueError("measured seed receipt age outside 0..0.5 seconds")
            measured = RobotState()
            measured.joint_state = deepcopy(joint)
            self.report["measured_joint_stamp"] = dict(
                sec=joint.header.stamp.sec, nanosec=joint.header.stamp.nanosec,
                frame_id=joint.header.frame_id)
            # Validate before any observation and freeze this seed for all calls.
            self.measured = measured_scene_state(measured, measured)
            self.report["measured_joint_names"] = list(self.measured.joint_state.name)
            self.report["measured_joint_positions"] = list(self.measured.joint_state.position)
            request = GetPlanningScene.Request()
            request.components.components = (
                PlanningSceneComponents.ROBOT_STATE
                | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
                | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
                | PlanningSceneComponents.TRANSFORMS
                | PlanningSceneComponents.LINK_PADDING_AND_SCALING)
            self.call(self.node.precheck_scene_client, request, self.scene_received)
        except (ValueError, TypeError, KeyError, AttributeError) as exc:
            self.finish(f"diagnostic input invalid: {exc}")

    def scene_received(self, response):
        from moveit_msgs.srv import GetPositionIK
        from rosidl_runtime_py.convert import message_to_ordereddict
        scene = response.scene
        self.state = measured_scene_state(scene.robot_state, self.measured)
        self.report["scene_snapshot"] = dict(
            name=scene.name,
            attached_objects=[message_to_ordereddict(o) for o in self.state.attached_collision_objects],
            world_objects=[message_to_ordereddict(o) for o in scene.world.collision_objects],
            allowed_collision_matrix=message_to_ordereddict(scene.allowed_collision_matrix),
            transforms=[message_to_ordereddict(t) for t in scene.fixed_frame_transforms],
            link_padding=[message_to_ordereddict(p) for p in scene.link_padding],
            link_scale=[message_to_ordereddict(s) for s in scene.link_scale])
        request = GetPositionIK.Request()
        request.ik_request.group_name = self.node.group_name
        request.ik_request.ik_link_name = self.node.end_effector_link
        request.ik_request.robot_state = deepcopy(self.state)
        request.ik_request.pose_stamped = self.node.to_pose_stamped(self.target)
        request.ik_request.timeout.sec = 1
        # This IK is only an observation; never send it to an execution action.
        request.ik_request.avoid_collisions = False
        self.call(self.node.diagnostic_ik_client, request, self.ik_received)

    def ik_received(self, response):
        from moveit_msgs.srv import GetStateValidity
        self.report["ik_error_code"] = int(response.error_code.val)
        if response.error_code.val != 1:
            self.finish("no endpoint IK from the measured seed within diagnostic timeout")
            return
        solution = response.solution.joint_state
        names, positions = list(solution.name), list(solution.position)
        if (not names or len(names) != len(positions) or len(set(names)) != len(names)
                or not all(isfinite(p) for p in positions)):
            raise ValueError("invalid endpoint IK joint values")
        required_arm = {f"panda_joint{i}" for i in range(1, 8)}
        if not required_arm.issubset(names):
            raise ValueError("endpoint IK omitted arm joints")
        seed = dict(zip(self.state.joint_state.name, self.state.joint_state.position))
        # IK must not overwrite the measured finger aperture or attachments.
        seed.update((name, position) for name, position in zip(names, positions) if name in required_arm)
        state = deepcopy(self.state)
        state.joint_state.name = list(seed)
        state.joint_state.position = list(seed.values())
        request = GetStateValidity.Request()
        request.robot_state = state
        request.group_name = ""  # Check the full robot, fingers and attached payload.
        self.report.update(ik_joint_names=list(state.joint_state.name),
                           ik_joint_positions=list(state.joint_state.position),
                           validity_group="full_robot")
        self.call(self.node.diagnostic_validity_client, request, self.validity_received)

    def validity_received(self, response):
        self.report["endpoint_valid"] = bool(response.valid)
        self.report["contacts"] = [dict(
            body_1=c.contact_body_1, body_2=c.contact_body_2,
            depth_m=float(c.depth) if isfinite(c.depth) else None)
            for c in response.contacts]
        self.finish("endpoint valid; intermediate-path rejection remains unresolved"
                    if response.valid else
                    "endpoint IK invalid under live scene; inspect contact pairs, not a path-cause proof")
