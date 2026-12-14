"""Independent, bounded observations of execution-owned attached geometry."""

from copy import deepcopy
import hashlib
import json
from math import acos, isfinite, sqrt
from time import monotonic

from .geometry import compose_pose, pose_distance, pose_from_dict
from .target_object_manager import TOUCH_LINKS


POSITION_TOLERANCE_M = 1e-6
ORIENTATION_TOLERANCE_RAD = 1e-5
SERVICE_TIMEOUT_S = 2.0
SETTLE_S = 0.5
MAXIMUM_REQUESTS = 256
REQUIRED_PHASES = {"lift", "descent"}


def checked_pose(data, frame):
    values = [data["position"][axis] for axis in ("x", "y", "z")]
    rotation = [data["orientation"][axis] for axis in ("x", "y", "z", "w")]
    if not all(type(v) in (int, float) and isfinite(v) for v in values + rotation):
        raise ValueError("finite numeric pose required")
    if abs(sqrt(sum(v * v for v in rotation)) - 1.0) > 1e-4:
        raise ValueError("unit quaternion required")
    if data.get("frame_id", frame) != frame:
        raise ValueError("attachment pose must be expressed in panda_hand")
    return pose_from_dict(dict(data, frame_id=frame))


def compare_attachment(scene, expected):
    """Compose CollisionObject.pose and primitive pose; never assume either is identity."""
    objects = scene["robot_state"]["attached_collision_objects"]
    matching = [a for a in objects if a["object"]["id"] == "target_cube"]
    if len(matching) != 1:
        raise ValueError("exactly one attached target_cube required")
    attached = matching[0]
    obj = attached["object"]
    if attached["link_name"] != "panda_hand" or obj["header"]["frame_id"] != "panda_hand":
        raise ValueError("unexpected attachment link/frame")
    if sorted(attached["touch_links"]) != sorted(TOUCH_LINKS):
        raise ValueError("unexpected touch links")
    if (len(obj["primitives"]) != 1 or len(obj["primitive_poses"]) != 1
            or obj.get("meshes") or obj.get("planes") or obj.get("subframe_names")):
        raise ValueError("single box attachment required")
    primitive = obj["primitives"][0]
    if primitive["type"] != 1 or len(primitive["dimensions"]) != 3:
        raise ValueError("target box dimensions required")
    dimensions = primitive["dimensions"]
    if any(not isfinite(v) or abs(v - size) > 1e-9
           for v, size in zip(dimensions, (.05, .05, .08))):
        raise ValueError("unexpected target box dimensions")
    actual = compose_pose(checked_pose(obj["pose"], "panda_hand"),
                          checked_pose(obj["primitive_poses"][0], "panda_hand"), "panda_hand")
    nominal = checked_pose(expected, "panda_hand")
    dot = sum(a * b for a, b in zip(actual.orientation.as_dict().values(),
                                   nominal.orientation.as_dict().values()))
    position_error = pose_distance(actual, nominal)
    orientation_error = 2.0 * acos(min(1.0, abs(dot)))
    duplicate_world_object = any(o["id"] == "target_cube"
                                 for o in scene["world"]["collision_objects"])
    return dict(match=(position_error <= POSITION_TOLERANCE_M
                       and orientation_error <= ORIENTATION_TOLERANCE_RAD
                       and not duplicate_world_object),
                position_error_m=position_error, orientation_error_rad=orientation_error,
                duplicate_world_object=duplicate_world_object, actual_pose=actual.as_dict(),
                attachment=deepcopy(attached),
                allowed_collision_matrix=deepcopy(scene["allowed_collision_matrix"]))


def loaded_phase(step):
    if "place_descent" in step:
        return "descent"
    if step == "cartesian_lift":
        return "lift"
    if "to_place" in step or "pre_place_transfer" in step:
        return "transfer"
    return "attached"


class AttachmentReadback:
    """One task per observer; superseded asynchronous samples cannot count as proof."""

    def __init__(self):
        self.candidate = None
        self.candidate_generation = 0
        self.epoch = 0
        self.changed_at = 0.0
        self.step = ""
        self.mode = ""
        self.attached = False
        self.pending = None
        self.requests = 0
        self.records = []
        self.errors = []
        self.terminal = None

    def on_candidate(self, candidate, now):
        try:
            checked_pose(candidate["object_in_hand_pose"], "panda_hand")
            if not isinstance(candidate["candidate_id"], str):
                raise ValueError("candidate id required")
            json.dumps(candidate, allow_nan=False)
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            self.errors.append(f"invalid execution candidate: {exc}")
            self.candidate = None
        else:
            self.candidate = deepcopy(candidate)
        self.candidate_generation += 1
        self.epoch += 1
        self.changed_at = now

    def on_state(self, state, now):
        self.step, self.mode = str(state.get("step", "")), str(state.get("mode", ""))
        if self.step == "object_attached":
            self.attached = True
        elif self.step in {"object_released", "object_collision_cleared",
                           "grasp_candidate_prevalidation_restore", "gripper_recovery_open"}:
            self.attached = False
        self.epoch += 1
        self.changed_at = now

    def begin(self, now):
        if (self.terminal is not None or self.pending is not None or not self.attached
                or self.candidate is None or now - self.changed_at < SETTLE_S):
            return None
        if self.requests >= MAXIMUM_REQUESTS:
            if "request limit reached" not in self.errors:
                self.errors.append("request limit reached")
            return None
        self.requests += 1
        self.pending = dict(request_id=self.requests, epoch=self.epoch,
                            candidate_generation=self.candidate_generation,
                            candidate_id=self.candidate["candidate_id"],
                            expected_pose=deepcopy(self.candidate["object_in_hand_pose"]),
                            candidate_sha256=hashlib.sha256(json.dumps(
                                self.candidate, sort_keys=True, allow_nan=False).encode()).hexdigest(),
                            step=self.step, mode=self.mode, phase=loaded_phase(self.step),
                            started_monotonic_s=now)
        return deepcopy(self.pending)

    def complete(self, token, scene, now, error=None):
        if self.pending is None or self.pending["request_id"] != token["request_id"]:
            return None
        record = deepcopy(self.pending)
        self.pending = None
        record["response_elapsed_s"] = now - record.pop("started_monotonic_s")
        superseded = record["epoch"] != self.epoch
        record["superseded"] = superseded
        if superseded:
            record.update(final_state="UNOBSERVED", reason="candidate or phase changed during scene read")
        elif error is not None or not 0.0 <= record["response_elapsed_s"] <= SERVICE_TIMEOUT_S:
            record.update(final_state="FAILED", reason=error or "scene read timed out")
        else:
            try:
                comparison = compare_attachment(scene, record["expected_pose"])
                record.update(comparison, final_state="SUCCESS" if comparison["match"] else "FAILED",
                              reason="geometry matches" if comparison["match"] else "attachment geometry mismatch")
            except (ValueError, KeyError, TypeError, AttributeError) as exc:
                record.update(final_state="FAILED", reason=f"invalid live scene: {exc}")
        if record["final_state"] == "FAILED":
            self.errors.append(f"{record['step']}: {record['reason']}")
        self.records.append(record)
        return record

    def expire(self, now):
        if self.pending and now - self.pending["started_monotonic_s"] >= SERVICE_TIMEOUT_S:
            return self.complete(self.pending, None, now, "scene read timed out")
        return None

    def result(self):
        phases = {r["phase"] for r in self.records if r["final_state"] == "SUCCESS"}
        errors = list(self.errors)
        missing = sorted(REQUIRED_PHASES - phases)
        if missing:
            errors.append("missing live attachment phases: " + ", ".join(missing))
        if self.terminal != "SUCCESS":
            errors.append("pipeline did not succeed")
        if self.pending:
            errors.append("scene read still pending")
        return dict(audit="execution_attachment_readback", final_state="FAILED" if errors else "SUCCESS",
                    errors=errors, pipeline_state=self.terminal, phases=sorted(phases),
                    requests=self.requests, records=deepcopy(self.records),
                    candidate_generations=self.candidate_generation, maximum_requests=MAXIMUM_REQUESTS,
                    service_timeout_s=SERVICE_TIMEOUT_S, settle_s=SETTLE_S,
                    position_tolerance_m=POSITION_TOLERANCE_M,
                    orientation_tolerance_rad=ORIENTATION_TOLERANCE_RAD,
                    execution_modified=False, collision_policy_modified=False,
                    scene_transactionally_locked=False, path_collision_proof=False)


def main(args=None):
    from .ros_helpers import require_ros2
    rclpy = require_ros2()
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rosidl_runtime_py.convert import message_to_ordereddict
    from std_msgs.msg import String

    class Observer(Node):
        def __init__(self):
            super().__init__("attachment_readback_observer")
            self.audit = AttachmentReadback()
            self.finished = False
            self.future = None
            self.client = self.create_client(GetPlanningScene, "/get_planning_scene")
            durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.publisher = self.create_publisher(String, "/attachment_readback_result", durable)
            self.create_subscription(String, "/active_grasp_candidate", self.on_candidate, 10)
            self.create_subscription(String, "/pick_demo_state", self.on_state, 10)
            self.create_subscription(String, "/pick_plan_result", self.on_result, durable)
            self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.next_request_at = 0.0

        def on_candidate(self, message):
            try:
                self.audit.on_candidate(json.loads(message.data), monotonic())
            except (ValueError, TypeError) as exc:
                self.audit.errors.append(f"invalid candidate JSON: {exc}")

        def on_state(self, message):
            try:
                self.audit.on_state(json.loads(message.data), monotonic())
            except (ValueError, TypeError, AttributeError) as exc:
                self.audit.errors.append(f"invalid state JSON: {exc}")

        def on_result(self, message):
            try:
                state = json.loads(message.data).get("final_state")
                if state in ("SUCCESS", "FAILED"):
                    self.audit.terminal = state
            except (ValueError, TypeError, AttributeError) as exc:
                self.audit.errors.append(f"invalid terminal JSON: {exc}")

        def received(self, future, token):
            try:
                scene = message_to_ordereddict(future.result().scene)
                self.audit.complete(token, scene, monotonic())
            except Exception as exc:
                self.audit.complete(token, None, monotonic(), f"scene service failed: {exc}")

        def tick(self):
            if self.finished:
                return
            now = monotonic()
            expired = self.audit.expire(now)
            if expired and self.future is not None:
                self.future.cancel()
            if self.audit.terminal is not None and self.audit.pending is None:
                self.finished = True
                report = self.audit.result()
                message = String(data=json.dumps(report, allow_nan=False, sort_keys=True))
                self.publisher.publish(message)
                self.get_logger().info("Attachment readback: " + message.data)
                return
            if now < self.next_request_at:
                return
            token = self.audit.begin(now)
            if token is None:
                return
            self.next_request_at = now + 0.5
            if not self.client.service_is_ready():
                self.audit.complete(token, None, now, "scene service unavailable")
                return
            request = GetPlanningScene.Request()
            request.components.components = (PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
                                             | PlanningSceneComponents.WORLD_OBJECT_NAMES
                                             | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
            try:
                self.future = self.client.call_async(request)
                self.future.add_done_callback(lambda future: self.received(future, token))
            except Exception as exc:
                self.audit.complete(token, None, monotonic(), f"scene request failed: {exc}")

    rclpy.init(args=args)
    node = Observer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()
