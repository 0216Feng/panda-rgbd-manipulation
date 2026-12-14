"""Hybrid pick plan pipeline: OMPL global plans plus Cartesian approach."""

from __future__ import annotations

from copy import deepcopy
import json
from math import acos, ceil, cos, isfinite, radians, sin, sqrt
import os
import time
from typing import Dict, List, Optional, Tuple
from types import SimpleNamespace

from .geometry import (
    PoseSpec,
    Quaternion,
    Vector3,
    compose_pose,
    quaternion_from_euler,
    quaternion_multiply,
    pose_from_dict,
    relative_pose,
    rotate_vector,
)
from .grasp import tilted_grasp_candidate
from .grasp_scoring import score_grasp_candidate
from .moveit_plan_only_adapter import selected_candidate
from .panda_kinematics import panda_translational_manipulability
from .placement_precheck import placement_object_goal
from .ros_helpers import require_ros2
from .shared_grasp_candidates import POLICY as SHARED_GRASP_POLICY, controlled_shared_payload, validate_shared_payload
from .shared_nominal_geometry import POLICY as NOMINAL_GEOMETRY_POLICY, SPEC as NOMINAL_GEOMETRY_SPEC, validate_policy as validate_geometry_policy
from .controlled_target_snapshot import load_snapshot,live_guard_record
from .shared_hand_policy import POLICY as SHARED_HAND_POLICY, validate_goals as validate_hand_goals
from .shared_hand_execution import (
    POLICY as SHARED_HAND_EXECUTION, SPEC as HAND_EXECUTION_SPEC,
    command as shared_hand_command, measured_feedback as shared_hand_feedback,
    audit_samples as shared_hand_samples, endpoint_errors as shared_hand_endpoint_errors,
)
from .hand_cancellation import CancellationObservation,uuid_values
from .hand_effort_runtime import POLICY as HAND_EFFORT_EXECUTION,SPEC as HAND_EFFORT_EXECUTION_SPEC,ObservationPending
from .hand_stop_feedback import PROBE_SPEC as HAND_CANCEL_PROBE_SPEC, probe_motion_feedback
from .payload_recovery import RecoveryMeasurements
from .shared_recovery import POLICY as PAYLOAD_RECOVERY_POLICY, SPEC as PAYLOAD_RECOVERY_SPEC, RecoveryObservation, measured_candidate, probe_measurement
from .shared_numeric_limits import SPEC as NUMERIC_LIMITS_SPEC
from .arm_action_deadlines import SPEC as ARM_DEADLINE_SPEC
from .arm_stop_feedback import PROBE_SPEC as ARM_MOTION_PROBE_SPEC


PANDA_JOINT_LIMITS = {
    "panda_joint1": (-2.8973, 2.8973),
    "panda_joint2": (-1.7628, 1.7628),
    "panda_joint3": (-2.8973, 2.8973),
    "panda_joint4": (-3.0718, -0.0698),
    "panda_joint5": (-2.8973, 2.8973),
    "panda_joint6": (-0.0175, 3.7525),
    "panda_joint7": (-2.8973, 2.8973),
    "panda_finger_joint1": (0.0, 0.04),
    "panda_finger_joint2": (0.0, 0.04),
}
PANDA_ARM_JOINTS = [f"panda_joint{index}" for index in range(1, 8)]
PANDA_FINGER_JOINTS = ["panda_finger_joint1", "panda_finger_joint2"]
SERVO_HALT_STATUS_CODES = {-1, 2, 5, 6}


def merge_joint_positions(names, positions, prior_names=(), prior_positions=()):
    """Compose joint-only overrides without dropping uncommanded variables."""
    combined = {}
    for batch_names, batch_positions in (
        (prior_names, prior_positions), (names, positions)
    ):
        if len(batch_names) != len(batch_positions) or len(set(batch_names)) != len(batch_names):
            raise ValueError("joint names/positions must be unique and equally sized")
        for name, value in zip(batch_names, batch_positions):
            if not isinstance(name, str) or not name or not isfinite(float(value)):
                raise ValueError("joint overrides must have named finite positions")
            combined[name] = float(value)
    return list(combined), list(combined.values())


def virtual_gripper_samples(names, positions, target, max_step_m=0.001):
    """Sample both fingers while retaining an explicit complete Panda state."""
    names, positions = merge_joint_positions(names, positions)
    state = dict(zip(names, positions))
    missing = set(PANDA_ARM_JOINTS + PANDA_FINGER_JOINTS) - state.keys()
    if missing:
        raise ValueError(f"virtual gripper requires all nine Panda joints: {sorted(missing)}")
    target = float(target)
    if not isfinite(target) or not 0.0 <= target <= 0.04:
        raise ValueError("finger target must be finite and within [0, 0.04] m")
    if not isfinite(max_step_m) or not 0.0 < max_step_m <= 0.001:
        raise ValueError("finger sampling step must be within (0, 0.001] m")
    for name, (lower, upper) in PANDA_JOINT_LIMITS.items():
        if not lower <= state[name] <= upper:
            raise ValueError(f"virtual start joint is outside bounds: {name}")
    starts = [state[name] for name in PANDA_FINGER_JOINTS]
    intervals = max(1, ceil(max(abs(target - value) for value in starts) / max_step_m))
    samples = []
    for index in range(intervals + 1):
        sample = dict(state)
        for name, start in zip(PANDA_FINGER_JOINTS, starts):
            sample[name] = target if index == intervals else start + (target - start) * index / intervals
        samples.append([sample[name] for name in names])
    return names, samples


def bounded_servo_velocity(
    remaining_distance_m: float,
    speed_mps: float,
    command_period_s: float,
    position_tolerance_m: float,
) -> float:
    """Return a signed Servo speed that cannot overshoot in one command period."""
    remaining = float(remaining_distance_m)
    tolerance = max(0.0, float(position_tolerance_m))
    if abs(remaining) <= tolerance:
        return 0.0
    period = max(1e-4, float(command_period_s))
    speed = max(0.0, float(speed_mps))
    magnitude = min(speed, abs(remaining) / period)
    return magnitude if remaining > 0.0 else -magnitude


def servo_collision_limited_endpoint_acceptable(
    remaining_distance_m: float,
    stage_index: int,
    stage_count: int,
    collision_deceleration_seen: bool,
    acceptance_m: float,
) -> bool:
    """Accept only a final downward stage safely limited near scene collision."""
    return (
        bool(collision_deceleration_seen)
        and int(stage_count) > 0
        and int(stage_index) == int(stage_count) - 1
        and float(remaining_distance_m) < 0.0
        and abs(float(remaining_distance_m)) <= max(0.0, float(acceptance_m))
    )


def servo_halt_allows_cartesian_fallback(
    status_code: Optional[int],
    enabled: bool,
) -> bool:
    """Allow measured-state replanning only for a Servo singularity halt."""
    return bool(enabled) and status_code == 2


def servo_fault_injection_due(
    fault_type: str,
    target_stage_number: int,
    current_stage_index: int,
    elapsed_s: float,
    delay_s: float,
) -> bool:
    """Return whether an explicitly configured watchdog fault is now due."""
    return (
        str(fault_type).strip().lower() in {"contact_loss", "payload_drift"}
        and int(target_stage_number) == int(current_stage_index) + 1
        and float(elapsed_s) >= max(0.0, float(delay_s))
    )


def parse_joint_positions_csv(value: str) -> List[float]:
    """Parse one complete finite Panda arm joint vector from a launch value."""
    tokens = [token.strip() for token in str(value).split(",") if token.strip()]
    if not tokens:
        return []
    if len(tokens) != len(PANDA_ARM_JOINTS):
        raise ValueError(
            f"expected {len(PANDA_ARM_JOINTS)} arm joints, got {len(tokens)}"
        )
    positions = [float(token) for token in tokens]
    if not all(isfinite(position) for position in positions):
        raise ValueError("joint replay positions must all be finite")
    return positions


def ordered_joint_positions(
    joint_names: List[str],
    joint_positions: List[float],
    expected_names: List[str] = PANDA_ARM_JOINTS,
) -> Optional[List[float]]:
    """Order a trajectory endpoint by Panda joint name."""
    positions = {
        str(name): float(position)
        for name, position in zip(joint_names, joint_positions)
        if isfinite(float(position))
    }
    if any(name not in positions for name in expected_names):
        return None
    return [positions[name] for name in expected_names]


def max_joint_position_delta(
    first: List[float],
    second: List[float],
) -> Optional[float]:
    """Return the maximum paired joint delta for complete equal-size vectors."""
    if not first or len(first) != len(second):
        return None
    return max(abs(float(a) - float(b)) for a, b in zip(first, second))


def rank_reverse_joint_branches(
    start_state: RobotState,
    reports: List[Dict[str, object]],
) -> List[Dict[str, object]]:
    """Prefer valid reverse branches closest to the measured loaded state."""
    current = ordered_joint_positions(
        list(start_state.joint_state.name), list(start_state.joint_state.position))
    if current is None:
        return []
    ranked = []
    for report in reports:
        if not bool(report.get("reverse_valid", False)):
            continue
        target = ordered_joint_positions(
            list(report.get("pre_grasp_joint_names", [])),
            list(report.get("pre_grasp_joint_positions", [])))
        distance = max_joint_position_delta(current, target or [])
        if distance is None or not isfinite(distance):
            continue
        item = deepcopy(report)
        item["loaded_state_max_joint_delta_rad"] = distance
        ranked.append(item)
    return sorted(
        ranked,
        key=lambda item: (
            float(item["loaded_state_max_joint_delta_rad"]),
            -float(item.get("joint_limit_margin", 0.0)),
            int(item.get("seed_index", 0)),
        ),
    )


def joint_trajectory_quality_metrics(
    joint_names: List[str],
    points: List[object],
) -> Dict[str, object]:
    """Summarize timing and continuity of a planned joint trajectory."""
    metrics: Dict[str, object] = {
        "point_count": len(points),
        "joint_count": len(joint_names),
        "duration_s": 0.0,
        "min_segment_duration_s": None,
        "max_joint_step_rad": 0.0,
        "max_joint_step_joint": None,
        "max_implied_velocity_rad_s": 0.0,
        "max_implied_velocity_joint": None,
        "max_reported_velocity_rad_s": 0.0,
        "joint_path_length_rad": 0.0,
        "endpoint_joint_displacement_rad": 0.0,
        "joint_path_tortuosity": None,
        "terminal_max_abs_velocity_rad_s": None,
        "terminal_max_abs_acceleration_rad_s2": None,
    }
    if not points:
        return metrics

    def point_time_s(point: object) -> float:
        stamp = point.time_from_start
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    times = [point_time_s(point) for point in points]
    metrics["duration_s"] = times[-1]
    min_segment_duration_s: Optional[float] = None
    max_joint_step = 0.0
    max_joint_step_joint: Optional[str] = None
    max_implied_velocity = 0.0
    max_implied_velocity_joint: Optional[str] = None
    max_reported_velocity = 0.0

    for index, point in enumerate(points):
        velocities = list(getattr(point, "velocities", []))
        for velocity in velocities[: len(joint_names)]:
            magnitude = abs(float(velocity))
            if isfinite(magnitude):
                max_reported_velocity = max(max_reported_velocity, magnitude)
        if index == 0:
            continue
        segment_duration = times[index] - times[index - 1]
        if segment_duration > 0.0:
            min_segment_duration_s = (
                segment_duration
                if min_segment_duration_s is None
                else min(min_segment_duration_s, segment_duration)
            )
        previous_positions = list(getattr(points[index - 1], "positions", []))
        positions = list(getattr(point, "positions", []))
        count = min(len(joint_names), len(previous_positions), len(positions))
        for joint_index in range(count):
            step = abs(float(positions[joint_index]) - float(previous_positions[joint_index]))
            if not isfinite(step):
                continue
            if step > max_joint_step:
                max_joint_step = step
                max_joint_step_joint = joint_names[joint_index]
            if segment_duration > 0.0:
                implied_velocity = step / segment_duration
                if implied_velocity > max_implied_velocity:
                    max_implied_velocity = implied_velocity
                    max_implied_velocity_joint = joint_names[joint_index]

    terminal = points[-1]
    position_rows = [
        [float(value) for value in list(getattr(point, "positions", []))]
        for point in points
    ]
    complete_rows = [
        row[: len(joint_names)]
        for row in position_rows
        if len(row) >= len(joint_names)
    ]
    path_length = joint_path_length(complete_rows)
    endpoint_displacement = 0.0
    if len(complete_rows) >= 2:
        endpoint_displacement = sqrt(
            sum(
                (end - start) ** 2
                for start, end in zip(complete_rows[0], complete_rows[-1])
            )
        )
    terminal_velocities = [
        abs(float(value))
        for value in list(getattr(terminal, "velocities", []))
        if isfinite(float(value))
    ]
    terminal_accelerations = [
        abs(float(value))
        for value in list(getattr(terminal, "accelerations", []))
        if isfinite(float(value))
    ]
    metrics.update(
        {
            "min_segment_duration_s": min_segment_duration_s,
            "max_joint_step_rad": max_joint_step,
            "max_joint_step_joint": max_joint_step_joint,
            "max_implied_velocity_rad_s": max_implied_velocity,
            "max_implied_velocity_joint": max_implied_velocity_joint,
            "max_reported_velocity_rad_s": max_reported_velocity,
            "joint_path_length_rad": path_length,
            "endpoint_joint_displacement_rad": endpoint_displacement,
            "joint_path_tortuosity": (
                path_length / endpoint_displacement
                if endpoint_displacement > 1e-9
                else None
            ),
            "terminal_max_abs_velocity_rad_s": (
                max(terminal_velocities) if terminal_velocities else None
            ),
            "terminal_max_abs_acceleration_rad_s2": (
                max(terminal_accelerations) if terminal_accelerations else None
            ),
        }
    )
    return metrics


def summarize_cpp_trajectory_metrics(
    messages: List[Dict[str, object]],
) -> Dict[str, object]:
    """Aggregate C++ metrics without recomputing the trajectory in Python."""
    aggregates = [
        message.get("aggregate")
        for message in messages
        if isinstance(message, dict)
        and message.get("schema_version") == 1
        and isinstance(message.get("aggregate"), dict)
    ]
    trajectory_metrics = [
        metric
        for message in messages
        if isinstance(message, dict)
        and message.get("schema_version") == 1
        for metric in message.get("metrics", [])
        if isinstance(metric, dict)
    ]

    def finite_values(items: List[object], key: str) -> List[float]:
        values = []
        for item in items:
            if not isinstance(item, dict):
                continue
            value = item.get(key)
            if value is None:
                continue
            try:
                number = float(value)
            except (TypeError, ValueError):
                continue
            if isfinite(number):
                values.append(number)
        return values

    path_lengths = finite_values(aggregates, "joint_path_length_rad")
    smoothness = finite_values(
        aggregates,
        "integrated_squared_acceleration",
    )
    max_steps = finite_values(aggregates, "max_joint_step_rad")
    margins = finite_values(
        trajectory_metrics,
        "min_normalized_joint_limit_margin",
    )
    return {
        "message_count": len(aggregates),
        "trajectory_segment_count": len(trajectory_metrics),
        "joint_path_length_rad": sum(path_lengths),
        "max_joint_step_rad": max(max_steps) if max_steps else None,
        "integrated_squared_acceleration": sum(smoothness),
        "min_normalized_joint_limit_margin": min(margins) if margins else None,
    }


def place_descent_trajectory_quality_error(
    step_name: str,
    metrics: Dict[str, object],
    max_duration_s: float,
    max_joint_path_length_rad: float,
) -> Optional[str]:
    """Reject pathological contact-zone paths before physical execution."""
    is_descent = step_name in {
        "cartesian_place_descent",
        "cartesian_place_correction",
    } or step_name.startswith("cartesian_place_descent_stage_")
    if not is_descent:
        return None
    duration_s = float(metrics.get("duration_s", 0.0))
    path_length = float(metrics.get("joint_path_length_rad", 0.0))
    if duration_s > max_duration_s:
        return (
            f"duration={duration_s:.3f}s exceeds contact-zone limit "
            f"{max_duration_s:.3f}s"
        )
    if path_length > max_joint_path_length_rad:
        return (
            f"joint_path_length={path_length:.3f}rad exceeds contact-zone "
            f"limit {max_joint_path_length_rad:.3f}rad"
        )
    return None


def rigid_payload_translation_error(
    actual_target_position: Tuple[float, float, float],
    hand_pose_data: Dict[str, object],
    object_in_hand_pose_data: Dict[str, object],
    measurement_frame_translation: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> float:
    """Compare Gazebo target truth with the full hand-to-object transform."""
    hand_pose = pose_from_dict(hand_pose_data)
    expected = compose_pose(
        hand_pose,
        pose_from_dict(object_in_hand_pose_data),
        hand_pose.frame_id,
    )
    return translation_distance(
        (
            float(actual_target_position[0])
            - expected.position.x
            - measurement_frame_translation[0],
            float(actual_target_position[1])
            - expected.position.y
            - measurement_frame_translation[1],
            float(actual_target_position[2])
            - expected.position.z
            - measurement_frame_translation[2],
        )
    )


def payload_compensated_place_pose(
    desired_object_pose_data: Dict[str, object],
    object_in_hand_pose_data: Dict[str, object],
) -> Dict[str, object]:
    """Shift the hand goal so the rigidly held object reaches the desired pose."""
    desired = pose_from_dict(desired_object_pose_data)
    local_object = pose_from_dict(object_in_hand_pose_data)
    zero_origin_hand = PoseSpec(
        desired.frame_id,
        Vector3(0.0, 0.0, 0.0),
        desired.orientation,
    )
    rotated_offset = compose_pose(
        zero_origin_hand,
        local_object,
        desired.frame_id,
    ).position
    compensated = deepcopy(desired_object_pose_data)
    position = compensated["position"]
    position["x"] = desired.position.x - rotated_offset.x
    position["y"] = desired.position.y - rotated_offset.y
    position["z"] = desired.position.z - rotated_offset.z
    return compensated


def object_aligned_place_pose(desired_object_pose_data, object_in_hand_pose_data):
    """Solve base_T_hand = base_T_object_goal * inverse(hand_T_object)."""
    from .execution_scene_readback import _pose
    _pose(desired_object_pose_data)
    _pose(object_in_hand_pose_data)
    if (desired_object_pose_data.get('frame_id') not in ('world','panda_link0')
            or object_in_hand_pose_data.get('frame_id')!='panda_hand'):
        raise ValueError('object-aligned placement requires base/world and panda_hand frames')
    desired=pose_from_dict(desired_object_pose_data)
    local=pose_from_dict(object_in_hand_pose_data)
    origin=PoseSpec(local.frame_id,Vector3(0.,0.,0.),Quaternion(0.,0.,0.,1.))
    inverse_local=relative_pose(local,origin,'object')
    return compose_pose(desired,inverse_local,desired.frame_id).as_dict()


def cube_symmetric_hand_goal(hand_data, object_in_hand_data, yaw_degrees):
    """Rotate about the placed object's center, retaining its world position."""
    if not isfinite(yaw_degrees) or abs(yaw_degrees / 90 - round(yaw_degrees / 90)) > 1e-9:
        raise ValueError("cube symmetry requires a finite multiple of 90 degrees")
    hand = pose_from_dict(hand_data)
    local = pose_from_dict(object_in_hand_data)
    placed_object = compose_pose(hand, local, hand.frame_id)
    rotated = deepcopy(hand_data)
    rotated["position"] = placed_object.position.as_dict()
    rotated["orientation"] = quaternion_multiply(
        quaternion_from_euler(0.0, 0.0, radians(yaw_degrees)), hand.orientation
    ).normalized().as_dict()
    return payload_compensated_place_pose(rotated, object_in_hand_data)


def staged_place_feedback_poses(
    hand_pose_data: Dict[str, object],
    correction: Tuple[float, float, float],
    recovery_height_m: float,
) -> Tuple[Dict[str, object], Dict[str, object], Dict[str, object]]:
    """Build lift, suspended translation and descent goals for place recovery."""
    raised = translated_pose_dict(
        hand_pose_data,
        (0.0, 0.0, max(0.0, recovery_height_m)),
    )
    translated = translated_pose_dict(
        hand_pose_data,
        (
            correction[0],
            correction[1],
            correction[2] + max(0.0, recovery_height_m),
        ),
    )
    corrected = translated_pose_dict(hand_pose_data, correction)
    return raised, translated, corrected


def interpolated_place_descent_poses(
    start_pose_data: Dict[str, object],
    goal_pose_data: Dict[str, object],
    stage_count: int,
) -> List[Dict[str, object]]:
    """Split a place descent into equal Cartesian translation stages."""
    start = pose_from_dict(start_pose_data)
    goal = pose_from_dict(goal_pose_data)
    if start.frame_id != goal.frame_id:
        raise ValueError("place descent poses must use the same frame")
    count = max(1, int(stage_count))
    stages: List[Dict[str, object]] = []
    for index in range(1, count + 1):
        ratio = index / count
        stage = deepcopy(goal_pose_data)
        stage["position"] = {
            "x": start.position.x + (goal.position.x - start.position.x) * ratio,
            "y": start.position.y + (goal.position.y - start.position.y) * ratio,
            "z": start.position.z + (goal.position.z - start.position.z) * ratio,
        }
        stages.append(stage)
    return stages


def anchored_place_descent_poses(
    start_pose_data: Dict[str, object],
    goal_pose_data: Dict[str, object],
    measured_start_position: Tuple[float, float, float],
    stage_count: int,
) -> Tuple[List[Dict[str, object]], Tuple[float, float, float]]:
    """Translate the full descent line to the measured pre-place position."""
    start = pose_from_dict(start_pose_data)
    offset = tuple(
        float(measured) - float(nominal)
        for measured, nominal in zip(
            measured_start_position,
            (start.position.x, start.position.y, start.position.z),
        )
    )
    anchored_start = translated_pose_dict(start_pose_data, offset)
    anchored_goal = translated_pose_dict(goal_pose_data, offset)
    return (
        interpolated_place_descent_poses(
            anchored_start,
            anchored_goal,
            stage_count,
        ),
        offset,
    )


def place_descent_stage_number(step_name: Optional[str]) -> Optional[int]:
    """Extract the one-based stage number from a staged descent step name."""
    prefix = "cartesian_place_descent_stage_"
    if not step_name or not step_name.startswith(prefix):
        return None
    token = step_name[len(prefix):].split("_of_", 1)[0]
    try:
        stage_number = int(token)
    except ValueError:
        return None
    return stage_number if stage_number > 0 else None


def place_descent_stage_motion_diagnostic(
    before_object: Tuple[float, float, float],
    after_object: Tuple[float, float, float],
    before_hand: Tuple[float, float, float],
    after_hand: Tuple[float, float, float],
) -> Dict[str, float]:
    """Separate end-effector tracking motion from payload slip during descent."""
    object_delta = tuple(after - before for before, after in zip(before_object, after_object))
    hand_delta = tuple(after - before for before, after in zip(before_hand, after_hand))
    relative_delta = tuple(
        object_value - hand_value
        for object_value, hand_value in zip(object_delta, hand_delta)
    )
    return {
        "dx_m": object_delta[0],
        "dy_m": object_delta[1],
        "dz_m": object_delta[2],
        "horizontal_motion_m": sqrt(
            object_delta[0] * object_delta[0]
            + object_delta[1] * object_delta[1]
        ),
        "total_motion_m": translation_distance(object_delta),
        "hand_dx_m": hand_delta[0],
        "hand_dy_m": hand_delta[1],
        "hand_dz_m": hand_delta[2],
        "hand_horizontal_motion_m": sqrt(
            hand_delta[0] * hand_delta[0] + hand_delta[1] * hand_delta[1]
        ),
        "payload_relative_dx_m": relative_delta[0],
        "payload_relative_dy_m": relative_delta[1],
        "payload_relative_dz_m": relative_delta[2],
        "payload_relative_horizontal_m": sqrt(
            relative_delta[0] * relative_delta[0]
            + relative_delta[1] * relative_delta[1]
        ),
        "payload_relative_motion_m": translation_distance(relative_delta),
    }


def place_descent_stage_path_is_safe(
    diagnostic: Dict[str, float],
    max_horizontal_motion_m: float,
) -> bool:
    """Check the hand path; rigid payload drift is verified in the hand frame."""
    return (
        float(diagnostic["hand_horizontal_motion_m"])
        <= max(0.0, float(max_horizontal_motion_m))
    )


def calibrated_object_in_hand_pose(
    hand_pose_data: Dict[str, object],
    nominal_object_pose_data: Dict[str, object],
    actual_target_world_position: Tuple[float, float, float],
    reference_target_world_position: Tuple[float, float, float],
) -> Dict[str, object]:
    """Estimate the measured hand-to-object transform after a verified grasp."""
    hand_pose = pose_from_dict(hand_pose_data)
    nominal_object = pose_from_dict(nominal_object_pose_data)
    measured_position = target_position_in_measurement_frame(
        actual_target_world_position,
        reference_target_world_position,
        nominal_object_pose_data,
    )
    measured_object = PoseSpec(
        nominal_object.frame_id,
        Vector3(*measured_position),
        nominal_object.orientation,
    )
    return relative_pose(
        hand_pose,
        measured_object,
        "panda_hand",
    ).as_dict()


def target_position_in_measurement_frame(
    actual_target_world_position: Tuple[float, float, float],
    reference_target_world_position: Tuple[float, float, float],
    nominal_object_pose_data: Dict[str, object],
) -> Tuple[float, float, float]:
    """Map simulator world truth into the candidate's robot measurement frame."""
    nominal_object = pose_from_dict(nominal_object_pose_data)
    nominal_position = (
        nominal_object.position.x,
        nominal_object.position.y,
        nominal_object.position.z,
    )
    world_from_measurement_frame = tuple(
        reference - nominal
        for reference, nominal in zip(
            reference_target_world_position,
            nominal_position,
        )
    )
    return tuple(
        actual - frame_offset
        for actual, frame_offset in zip(
            actual_target_world_position,
            world_from_measurement_frame,
        )
    )


def clamp_near_joint_limits(
    names: List[str],
    positions: List[float],
    tolerance: float = 0.002,
    margin: float = 1e-6,
) -> List[float]:
    """Clamp only tiny simulator drift beyond the Panda's declared limits."""
    clamped = list(positions)
    for index, (name, value) in enumerate(zip(names, positions)):
        limits = PANDA_JOINT_LIMITS.get(name)
        if limits is None:
            continue
        lower, upper = limits
        if value < lower and lower - value <= tolerance:
            clamped[index] = lower + margin
        elif value > upper and value - upper <= tolerance:
            clamped[index] = upper - margin
    return clamped


def contact_limited_gripper_outcome(
    step_name: str,
    pose_key: Optional[str],
    finger_positions: List[float],
) -> Optional[str]:
    """Recognize useful contact after a trajectory goal-tolerance violation."""
    if len(finger_positions) != 2:
        return None
    if any(position < -0.002 or position > 0.042 for position in finger_positions):
        return None
    if abs(finger_positions[0] - finger_positions[1]) > 0.004:
        return None
    opening = sum(finger_positions)
    position_text = ", ".join(f"{position:.4f}" for position in finger_positions)
    if step_name == "gripper_closed" and opening <= 0.065:
        return f"contact_limited_grasp, fingers=[{position_text}], opening={opening:.4f}m"
    release_or_recovery = (
        step_name == "gripper_recovery_open"
        or (step_name == "gripper_open" and pose_key == "place_pose")
    )
    if release_or_recovery and opening >= 0.035:
        return f"contact_limited_release, fingers=[{position_text}], opening={opening:.4f}m"
    return None


def measured_gripper_endpoint_outcome(
    target_position: float,
    finger_positions: List[float],
    tolerance_m: float,
) -> Optional[str]:
    """Accept a controller timeout only when both fingers reached the command."""
    if len(finger_positions) != 2:
        return None
    if any(position < -0.002 or position > 0.042 for position in finger_positions):
        return None
    tolerance_m = max(0.0, tolerance_m)
    max_error = max(
        abs(position - target_position) for position in finger_positions
    )
    if max_error > tolerance_m:
        return None
    position_text = ", ".join(f"{position:.4f}" for position in finger_positions)
    return (
        "measured_endpoint_after_controller_timeout, "
        f"target={target_position:.4f}m, max_error={max_error:.4f}m, "
        f"fingers=[{position_text}], opening={sum(finger_positions):.4f}m"
    )


def measured_arm_endpoint_outcome(
    joint_names: List[str],
    target_positions: List[float],
    current_positions: List[float],
    tolerance_rad: float,
    minimum_joint_limit_margin: float,
) -> Optional[str]:
    """Recognize a near endpoint without accepting a joint-limit solution."""
    if (
        len(joint_names) != len(target_positions)
        or len(joint_names) != len(current_positions)
        or not joint_names
    ):
        return None
    target_margin = normalized_joint_limit_margin(joint_names, target_positions)
    if target_margin < max(0.0, minimum_joint_limit_margin):
        return None
    max_error = max(
        abs(current - target)
        for current, target in zip(current_positions, target_positions)
    )
    if max_error > max(0.0, tolerance_rad):
        return None
    worst_index = max(
        range(len(joint_names)),
        key=lambda index: abs(current_positions[index] - target_positions[index]),
    )
    return (
        "measured_endpoint_after_control_failed, "
        f"max_error={max_error:.4f}rad at {joint_names[worst_index]}, "
        f"joint_limit_margin={target_margin:.4f}"
    )


def quaternion_angular_distance(
    first: Tuple[float, float, float, float],
    second: Tuple[float, float, float, float],
) -> float:
    """Return the shortest angular distance between two quaternions."""
    if len(first) != 4 or len(second) != 4:
        return float("inf")
    if not all(isfinite(value) for value in (*first, *second)):
        return float("inf")
    first_norm = sqrt(sum(value * value for value in first))
    second_norm = sqrt(sum(value * value for value in second))
    if first_norm <= 1e-12 or second_norm <= 1e-12:
        return float("inf")
    dot = abs(
        sum(left * right for left, right in zip(first, second))
        / (first_norm * second_norm)
    )
    return 2.0 * acos(max(-1.0, min(1.0, dot)))


def gripper_close_stalled(
    step_name: str,
    target_position: float,
    start_positions: List[float],
    current_positions: List[float],
    minimum_movement_m: float,
) -> bool:
    """Return whether a close command timed out without moving either finger."""
    if step_name != "gripper_closed":
        return False
    if len(start_positions) != 2 or len(current_positions) != 2:
        return False
    if target_position >= min(start_positions):
        return False
    movement = max(
        abs(current - start)
        for start, current in zip(start_positions, current_positions)
    )
    return movement < max(0.0, minimum_movement_m)


def finger_asymmetry_correction(
    finger_positions: List[float],
    orientation: Dict[str, float],
    correction_gain: float,
    minimum_asymmetry_m: float,
    maximum_correction_m: float,
) -> Tuple[float, float, float]:
    """Convert unequal finger contact into a bounded grasp-center correction."""
    if len(finger_positions) != 2:
        return (0.0, 0.0, 0.0)
    asymmetry = finger_positions[0] - finger_positions[1]
    if abs(asymmetry) < max(0.0, minimum_asymmetry_m):
        return (0.0, 0.0, 0.0)
    local_y = 0.5 * asymmetry * max(0.0, correction_gain)
    limit = max(0.0, maximum_correction_m)
    local_y = max(-limit, min(limit, local_y))

    x = float(orientation.get("x", 0.0))
    y = float(orientation.get("y", 0.0))
    z = float(orientation.get("z", 0.0))
    w = float(orientation.get("w", 1.0))
    norm = sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-9:
        return (0.0, 0.0, 0.0)
    x, y, z, w = (value / norm for value in (x, y, z, w))

    # Rotate the local vector (0, local_y, 0) by the grasp quaternion.
    return (
        2.0 * (x * y - z * w) * local_y,
        (1.0 - 2.0 * (x * x + z * z)) * local_y,
        2.0 * (y * z + x * w) * local_y,
    )


def physical_grasp_verified(
    initial_z: Optional[float],
    current_z: Optional[float],
    minimum_delta_m: float,
) -> bool:
    return (
        initial_z is not None
        and current_z is not None
        and current_z - initial_z >= minimum_delta_m
    )


def release_object_motion(
    reference_pose: Tuple[float, float, float],
    settled_pose: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Return horizontal, vertical, and 3D object motion during release."""
    dx = float(settled_pose[0]) - float(reference_pose[0])
    dy = float(settled_pose[1]) - float(reference_pose[1])
    dz = float(settled_pose[2]) - float(reference_pose[2])
    return (sqrt(dx * dx + dy * dy), abs(dz), sqrt(dx * dx + dy * dy + dz * dz))


def matching_contact_collision_names(
    contacts: object,
    collision_token: str,
) -> List[str]:
    """Return collision names matching a token in a Gazebo contact message."""
    token = str(collision_token).strip()
    if not token:
        return []
    names = set()
    for contact in getattr(contacts, "contacts", []):
        for field_name in ("collision1", "collision2"):
            collision = getattr(contact, field_name, None)
            name = str(getattr(collision, "name", ""))
            if token in name:
                names.add(name)
    return sorted(names)


def bilateral_contact_is_recent(
    last_contact_ns: Dict[str, Optional[int]],
    now_ns: int,
    maximum_age_s: float,
) -> bool:
    """Require recent target contact from both fingertip sensors."""
    maximum_age_ns = int(max(0.0, maximum_age_s) * 1_000_000_000)
    return all(
        timestamp is not None
        and 0 <= now_ns - timestamp <= maximum_age_ns
        for timestamp in (
            last_contact_ns.get("left"),
            last_contact_ns.get("right"),
        )
    )


def translated_pose_dict(
    pose: Dict[str, object],
    translation: Tuple[float, float, float],
) -> Dict[str, object]:
    translated = {
        "frame_id": pose["frame_id"],
        "position": dict(pose["position"]),
        "orientation": dict(pose["orientation"]),
    }
    for axis, delta in zip(("x", "y", "z"), translation):
        translated["position"][axis] = float(translated["position"][axis]) + delta
    return translated


def pre_place_height_candidate(nominal, place, attempt, step):
    """Diversify clearance without changing the final placement or orientation."""
    candidate = deepcopy(nominal)
    if not isfinite(step) or step < 0:
        raise ValueError("pre-place height step must be finite and nonnegative")
    offsets = (0.0, 1.0, -1.0, 2.0)
    candidate["position"]["z"] = max(
        float(place["position"]["z"]) + 0.05,
        float(nominal["position"]["z"]) + offsets[(attempt - 1) % 4] * step,
    ) if step else float(nominal["position"]["z"])
    return candidate


def equivalent_grasp_candidate(
    candidate: Dict[str, object],
    yaw_offset_degrees: float,
    rotate_pick_path: bool = False,
) -> Dict[str, object]:
    """Rotate a cube-equivalent hand pose and, optionally, its pick-side path."""
    rotated = deepcopy(candidate)
    yaw_radians = radians(float(yaw_offset_degrees))
    yaw_rotation = quaternion_from_euler(0.0, 0.0, yaw_radians)
    pose_keys = ["pre_grasp_pose", "grasp_pose", "lift_pose"]
    if candidate.get("cube_symmetric_placement", False):
        pose_keys.extend(["place_pose", "pre_place_pose", "retreat_pose"])
    for pose_key in pose_keys:
        pose = rotated.get(pose_key)
        if not isinstance(pose, dict):
            continue
        orientation = pose.get("orientation")
        if not isinstance(orientation, dict):
            continue
        original = Quaternion(
            float(orientation.get("x", 0.0)),
            float(orientation.get("y", 0.0)),
            float(orientation.get("z", 0.0)),
            float(orientation.get("w", 1.0)),
        ).normalized()
        pose["orientation"] = quaternion_multiply(
            yaw_rotation,
            original,
        ).normalized().as_dict()

    object_pose = rotated.get("object_pose")
    grasp_pose = rotated.get("grasp_pose")
    if rotate_pick_path and isinstance(object_pose, dict):
        anchor = object_pose.get("position")
        if isinstance(anchor, dict):
            cosine = cos(yaw_radians)
            sine = sin(yaw_radians)
            anchor_x = float(anchor["x"])
            anchor_y = float(anchor["y"])
            for pose_key in ("pre_grasp_pose", "grasp_pose", "lift_pose"):
                pose = rotated.get(pose_key)
                if not isinstance(pose, dict) or not isinstance(
                    pose.get("position"), dict
                ):
                    continue
                position = pose["position"]
                delta_x = float(position["x"]) - anchor_x
                delta_y = float(position["y"]) - anchor_y
                position["x"] = anchor_x + cosine * delta_x - sine * delta_y
                position["y"] = anchor_y + sine * delta_x + cosine * delta_y
        grasp_pose = rotated.get("grasp_pose")
    if isinstance(object_pose, dict) and isinstance(grasp_pose, dict):
        if candidate.get("grasp_pitch_offset_deg", 0.0):
            # A pitched hand has an XY offset. Yaw must rotate that offset too.
            local = pose_from_dict(candidate["object_in_hand_pose"])
            offset = rotate_vector(local.position, pose_from_dict(grasp_pose).orientation)
            delta = {
                axis: float(object_pose["position"][axis]) - getattr(offset, axis)
                - float(grasp_pose["position"][axis]) for axis in ("x", "y", "z")
            }
            for key in ("pre_grasp_pose", "grasp_pose", "lift_pose"):
                for axis in ("x", "y", "z"):
                    rotated[key]["position"][axis] += delta[axis]
        rotated["object_in_hand_pose"] = relative_pose(
            pose_from_dict(grasp_pose),
            pose_from_dict(object_pose),
            "panda_hand",
        ).as_dict()
    rotated["orientation_yaw_offset_deg"] = float(yaw_offset_degrees)
    return rotated


def translation_distance(translation: Tuple[float, float, float]) -> float:
    return sqrt(sum(value * value for value in translation))


def joint_path_length(position_rows: List[List[float]]) -> float:
    """Return cumulative Euclidean joint-space path length in radians."""
    return sum(
        sqrt(sum((current - previous) ** 2 for previous, current in zip(first, second)))
        for first, second in zip(position_rows, position_rows[1:])
    )


def normalized_joint_limit_margin(
    names: List[str],
    positions: List[float],
) -> float:
    """Return the smallest normalized distance from an arm joint limit."""
    margins = []
    for name, value in zip(names, positions):
        if name.startswith("panda_finger_joint"):
            continue
        limits = PANDA_JOINT_LIMITS.get(name)
        if limits is None:
            continue
        lower, upper = limits
        half_range = 0.5 * (upper - lower)
        if half_range <= 0.0:
            continue
        margin = min(float(value) - lower, upper - float(value)) / half_range
        margins.append(max(0.0, min(1.0, margin)))
    return min(margins) if margins else 0.0


def grasp_candidate_prevalidation_score(
    cartesian_fraction: float,
    joint_limit_margin: float,
    joint_path_length_rad: float,
    planning_time_s: float,
    yaw_offset_deg: float,
    translational_isotropy: float = 0.0,
    minimum_obstacle_clearance_m: float = 0.0,
    scene_clearance_reference_m: float = 0.2,
) -> float:
    """Score feasible grasps using path, clearance, and kinematic quality."""
    return score_grasp_candidate(
        {
            "cartesian_fraction": cartesian_fraction,
            "joint_limit_margin": joint_limit_margin,
            "translational_isotropy": translational_isotropy,
            "minimum_obstacle_clearance_m": minimum_obstacle_clearance_m,
            "scene_clearance_reference_m": scene_clearance_reference_m,
            "joint_path_length_rad": joint_path_length_rad,
            "planning_time_s": planning_time_s,
            "yaw_offset_deg": yaw_offset_deg,
        }
    )


def grasp_candidate_report(result: Dict[str, object]) -> Dict[str, object]:
    """Keep diagnostics separate from internal poses and ROS trajectories."""
    return {
        key: value
        for key, value in result.items()
        if key not in {"candidate", "pre_grasp_trajectory"}
    }


def grasp_candidate_prevalidation_feasible(
    error_code: int,
    cartesian_fraction: float,
    minimum_fraction: float,
    joint_limit_margin: float,
    minimum_joint_limit_margin: float,
) -> bool:
    """Require both a complete contact path and executable joint clearance."""
    return (
        error_code == 1
        and cartesian_fraction >= minimum_fraction
        and joint_limit_margin >= minimum_joint_limit_margin
    )


def joint_margin_eligible_fallback_candidates(
    candidates: List[Dict[str, object]],
    minimum_joint_limit_margin: float,
) -> List[Dict[str, object]]:
    """Keep bounded recovery away from a joint limit when a safer branch exists."""
    eligible = [
        candidate
        for candidate in candidates
        if float(candidate.get("joint_limit_margin", 0.0))
        >= float(minimum_joint_limit_margin)
    ]
    return eligible


def grasp_candidate_clearance_eligible(
    candidate: Dict[str, object], minimum_clearance_m: float,
) -> bool:
    """Never recover a colliding or below-margin grasp candidate."""
    if bool(candidate.get("scene_clearance_collision", False)):
        return False
    if minimum_clearance_m <= 0.0:
        return True
    if candidate.get("scene_clearance_available") is not True:
        return False
    try:
        clearance = float(candidate["minimum_obstacle_clearance_m"])
    except (KeyError, TypeError, ValueError):
        return False
    return isfinite(clearance) and clearance >= minimum_clearance_m


def normalize_planner_ids(
    planner_ids: List[str],
    planner_ids_csv: str,
    fallback_planner_id: str,
) -> List[str]:
    """Normalize ROS array or launch-friendly CSV planner configuration."""
    candidates = planner_ids_csv.split(",") if planner_ids_csv.strip() else planner_ids
    normalized = list(
        dict.fromkeys(str(planner).strip() for planner in candidates if str(planner).strip())
    )
    return normalized or [fallback_planner_id]


def main(args: List[str] | None = None) -> None:
    rclpy = require_ros2()
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from control_msgs.msg import JointTolerance
    from geometry_msgs.msg import Pose, PoseStamped, TransformStamped, TwistStamped
    from moveit_msgs.action import ExecuteTrajectory, MoveGroup
    from moveit_msgs.msg import Constraints, DisplayTrajectory, JointConstraint, MotionPlanRequest
    from moveit_msgs.msg import OrientationConstraint, PlanningSceneComponents
    from moveit_msgs.msg import PlanningOptions
    from moveit_msgs.msg import PositionConstraint, RobotState, ServoStatus
    from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionFK, GetPositionIK, GetPlanningScene, GetStateValidity, ServoCommandType
    from rclpy.clock import Clock, ClockType
    from .placement_precheck import placement_precheck_request, target_box_dimensions
    from .loaded_path_precheck import LoadedPathPrecheck
    from .rejected_execution_descent import RejectedExecutionDescent
    from .reverse_approach_probe import ReverseApproachProbe
    from .reverse_branch_connection import connect_reverse_branch
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from ros_gz_interfaces.msg import Contacts
    from sensor_msgs.msg import JointState
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger
    from tf2_ros import Buffer, TransformException, TransformListener
    from trajectory_msgs.msg import JointTrajectoryPoint
    from panda_manipulation_cpp.srv import EvaluateTrajectoryClearance

    class PickPlanPipeline(Node):
        def __init__(self) -> None:
            super().__init__("pick_plan_pipeline")
            self.declare_parameter("move_action_name", "/move_action")
            self.declare_parameter("execute_trajectory_action_name", "/execute_trajectory")
            self.declare_parameter(
                "arm_controller_action_name",
                "/panda_arm_controller/follow_joint_trajectory",
            )
            self.declare_parameter("cartesian_service_name", "/compute_cartesian_path")
            self.declare_parameter("planning_group", "panda_arm")
            self.declare_parameter("end_effector_link", "panda_hand")
            self.declare_parameter("planning_pipeline_id", "ompl")
            self.declare_parameter("planner_id", "RRTConnectkConfigDefault")
            self.declare_parameter(
                "planner_ids",
                ["RRTConnectkConfigDefault"],
            )
            self.declare_parameter("planner_ids_csv", "")
            self.declare_parameter("allowed_planning_time", 8.0)
            self.declare_parameter("planning_attempts", 20)
            self.declare_parameter("ompl_velocity_scaling_factor", 0.1)
            self.declare_parameter("ompl_invalid_plan_retries", 0)
            self.declare_parameter("recovery_ompl_retries", 1)
            self.declare_parameter(
                "recovery_planner_id",
                "RRTConnectkConfigDefault",
            )
            self.declare_parameter("position_tolerance", 0.04)
            self.declare_parameter("use_fixed_home_start", True)
            self.declare_parameter("validate_plan_only_gripper", False)
            self.declare_parameter("plan_only_initial_finger_position", 0.04)
            self.declare_parameter("pre_grasp_orientation_tolerance", 0.75)
            self.declare_parameter("recovery_orientation_tolerance", 0.04)
            self.declare_parameter("recovery_orientation_tolerance_step", 0.03)
            self.declare_parameter(
                "equivalent_grasp_yaw_offsets_deg",
                [90.0, -90.0, 180.0],
            )
            self.declare_parameter("rotate_equivalent_grasp_approach", False)
            self.declare_parameter("restrict_grasp_yaw_to_nominal", False)
            self.declare_parameter("force_grasp_yaw_offset", False)
            self.declare_parameter('loaded_transfer_watch_policy','none')
            self.declare_parameter('loaded_start_alignment_policy','none')
            self.declare_parameter('loaded_hold_probe_policy','none')
            self.declare_parameter('carry_prefix_fixture_file','')
            self.declare_parameter('carry_prefix_fixture_sha256','')
            self.declare_parameter('enable_carry_prefix_join',False)
            self.declare_parameter('carry_prefix_execution_role','none')
            self.declare_parameter('loaded_transfer_pose_clock','receipt')
            self.declare_parameter('loaded_transfer_pose_world_file','')
            self.declare_parameter('finger_contact_profile','stock')
            self.declare_parameter('enable_flat_transfer_duration_screen',False)
            self.declare_parameter('enable_flat_transfer_time_stretch',False)
            self.declare_parameter('enable_flat_transfer_spline_projection',False)
            self.declare_parameter('enable_projection_replan',False)
            self.declare_parameter('enable_acceleration_repair',False)
            self.declare_parameter('enable_first_pass_reference',False)
            self.declare_parameter('select_projection_reference',False)
            self.declare_parameter('transfer_geometric_hint_file','')
            self.declare_parameter('transfer_geometric_hint_sha256','')
            self.declare_parameter('enable_geometric_hint_lift_screen',False)
            self.declare_parameter('enable_velocity_limited_descent',False)
            self.declare_parameter('enable_continuous_loaded_descent',False)
            self.declare_parameter('enable_tilted_grasp_standoff',False)
            self.declare_parameter('center_pad_case','none')
            self.declare_parameter('stopped_prefix_spec_json','')
            self.declare_parameter('enable_neutral_pre_place',False)
            self.declare_parameter('enable_lazy_pregrasp',False)
            self.declare_parameter('enable_calibrated_suffix',False)
            self.declare_parameter('calibrated_bridge_fixture_json','')
            self.declare_parameter('enable_low_attitude_transfer',False)
            self.declare_parameter('enable_reachable_pre_place',False)
            self.declare_parameter('enable_release_first_pre_place',False)
            self.declare_parameter('enable_transfer_duration_guard',False)
            self.declare_parameter("forced_grasp_yaw_offset_deg", 0.0)
            self.declare_parameter("enable_grasp_candidate_prevalidation", False)
            self.declare_parameter(
                "stop_after_grasp_candidate_prevalidation",
                False,
            )
            self.declare_parameter("enable_grasp_candidate_clearance_scoring", True)
            self.declare_parameter(
                "grasp_candidate_clearance_service_name",
                "/evaluate_trajectory_clearance",
            )
            self.declare_parameter("grasp_candidate_clearance_reference_m", 0.20)
            self.declare_parameter("grasp_candidate_min_obstacle_clearance_m", 0.0)
            self.declare_parameter(
                "grasp_candidate_clearance_excluded_world_objects",
                ["table"],
            )
            self.declare_parameter("enable_place_endpoint_precheck", False)
            self.declare_parameter("enable_loaded_path_precheck", False)
            self.declare_parameter("grasp_pitch_offset_deg", 0.0)
            self.declare_parameter("grasp_candidate_policy", "legacy")
            self.declare_parameter('task_geometry_policy', 'legacy')
            self.declare_parameter('controlled_target_snapshot_file','')
            self.declare_parameter('prefer_local_controlled_candidates', False)
            self.declare_parameter('local_candidate_place_x', 0.45)
            self.declare_parameter('local_candidate_place_y', -0.16)
            self.declare_parameter('local_candidate_place_z', 0.041)
            self.declare_parameter('start_scene_admission_policy','none')
            self.declare_parameter('verify_workcell_fk',False)
            self.declare_parameter('outside_branch_proposals',False)
            self.declare_parameter('center_stock_pinch',False)
            self.declare_parameter('model_palm_clearance',False)
            self.declare_parameter('online_outside_connection',False)
            self.declare_parameter('outside_shape_timing',False)
            self.declare_parameter('outside_release_midpoints',False)
            self.declare_parameter('stock_pitch_compensation',False)
            self.declare_parameter('settled_transfer_handoff',False)
            self.declare_parameter('require_scene_handoff',False)
            self.declare_parameter('bound_transfer_derivatives',False)
            self.declare_parameter('use_scene_origin',False)
            self.declare_parameter('diagnose_late_held_state',False)
            self.declare_parameter('enable_held_dispatch',False)
            self.declare_parameter('compact_held_read',False)
            self.declare_parameter('batched_held_tail',False)
            self.declare_parameter('slow_checked_carry',False)
            self.declare_parameter('fixed_lift_time_profile','off')
            self.declare_parameter('fixed_pad_diagnostic',False)
            self.declare_parameter('fixed_pad_scene','')
            self.declare_parameter('stop_pad_urdf_sha256','')
            self.declare_parameter('held_gc_boundary',False)
            self.declare_parameter('hand_executor_witness',False)
            self.declare_parameter('held_executor_witness',False)
            self.declare_parameter('defer_close_hold_gc',False)
            self.hand_executor_trace=None
            self.held_executor_trace=None
            self.declare_parameter('fresh_handoff_entry',False)
            self.declare_parameter('outside_timing_directory','')
            self.declare_parameter('admission_description_sha256','')
            self.declare_parameter('admission_semantic_sha256','')
            self.declare_parameter('admission_world_sha256','')
            self.declare_parameter('admission_fk_xml','')
            self.declare_parameter('numeric_limits_policy','none')
            self.declare_parameter('pregrasp_probe_policy','none')
            self.declare_parameter('arm_action_deadline_policy','none')
            self.declare_parameter('command_clearance_policy','none')
            self.declare_parameter('arm_motion_cancel_probe',False)
            self.declare_parameter('computation_budget_policy','none')
            self.declare_parameter('computation_budget_fault_profile','none')
            self.declare_parameter('grasp_selection_policy','none')
            self.declare_parameter('arm_timing_policy','none')
            self.declare_parameter(
                "grasp_candidate_prevalidation_min_fraction",
                0.98,
            )
            self.declare_parameter(
                "grasp_candidate_prevalidation_min_joint_limit_margin",
                0.01,
            )
            self.declare_parameter(
                "grasp_candidate_prevalidation_scene_settle_s",
                0.5,
            )
            self.declare_parameter(
                "grasp_candidate_prevalidation_max_rounds",
                2,
            )
            self.declare_parameter(
                "grasp_candidate_prevalidation_samples_per_yaw",
                1,
            )
            self.declare_parameter(
                "defer_grasp_candidate_prevalidation_until_dynamic_replan",
                False,
            )
            self.declare_parameter("cartesian_max_step", 0.01)
            self.declare_parameter("cartesian_retry_max_step", 0.005)
            self.declare_parameter(
                "cartesian_timing_retry_max_steps",
                [0.004, 0.003],
            )
            self.declare_parameter("cartesian_start_state_replan_max_retries", 1)
            self.declare_parameter("cartesian_execution_replan_max_retries", 1)
            self.declare_parameter("cartesian_execution_replan_settle_s", 0.25)
            self.declare_parameter(
                "arm_execution_endpoint_acceptance_tolerance_rad",
                0.020,
            )
            self.declare_parameter("cartesian_jump_threshold", 0.0)
            self.declare_parameter("cartesian_min_fraction", 0.9)
            self.declare_parameter("cartesian_avoid_collisions", True)
            self.declare_parameter("diagnose_direct_path_to_pre_grasp", False)
            self.declare_parameter("require_direct_path_blocked", False)
            self.declare_parameter("direct_path_blocked_fraction_threshold", 0.95)
            self.declare_parameter("use_ompl_for_place", False)
            self.declare_parameter("use_cartesian_pre_place_transfer", False)
            self.declare_parameter("direct_place_diagnostic", False)
            self.declare_parameter("pre_place_transfer_stage_count", 4)
            self.declare_parameter("cartesian_velocity_scaling_factor", 0.15)
            self.declare_parameter("cartesian_acceleration_scaling_factor", 0.15)
            self.declare_parameter("contact_approach_velocity_scaling_factor", 0.05)
            self.declare_parameter("contact_approach_acceleration_scaling_factor", 0.05)
            self.declare_parameter("enable_cartesian_approach_recovery", True)
            self.declare_parameter("approach_recovery_ratio", 0.5)
            self.declare_parameter(
                "approach_recovery_ratios",
                [0.25, 0.5, 0.75, 0.9],
            )
            self.declare_parameter("enable_pre_grasp_alignment_recovery", True)
            self.declare_parameter("pre_grasp_alignment_staging_height", 0.20)
            self.declare_parameter(
                "pre_grasp_alignment_recovery_min_fraction",
                0.95,
            )
            self.declare_parameter(
                "pre_grasp_alignment_prefix_min_fraction",
                0.50,
            )
            self.declare_parameter(
                "pre_grasp_alignment_prefix_max_attempts",
                2,
            )
            self.declare_parameter("contact_prefix_min_fraction", 0.50)
            self.declare_parameter("contact_prefix_max_attempts", 2)
            self.declare_parameter("execute_trajectories", False)
            self.declare_parameter("visualize_only_execution", False)
            self.declare_parameter("ompl_execution_backend", "execute_trajectory")
            self.declare_parameter("execute_gripper", False)
            self.declare_parameter("gripper_group_name", "hand")
            self.declare_parameter("gripper_execution_backend", "move_group")
            self.declare_parameter(
                "gripper_action_name",
                "/panda_hand_controller/follow_joint_trajectory",
            )
            self.declare_parameter("gripper_motion_duration_s", 1.5)
            self.declare_parameter("gripper_free_motion_max_retries", 1)
            self.declare_parameter("gripper_goal_rejection_max_retries", 2)
            self.declare_parameter("gripper_goal_rejection_retry_delay_s", 0.5)
            self.declare_parameter("gripper_close_in_place_max_retries", 1)
            self.declare_parameter("gripper_close_min_movement_m", 0.002)
            self.declare_parameter("gripper_endpoint_acceptance_tolerance_m", 0.001)
            self.declare_parameter("gripper_open_position", 0.04)
            self.declare_parameter("gripper_command_policy", "legacy")
            self.declare_parameter("gripper_execution_policy", "legacy")
            self.declare_parameter('hand_release_waveform','linear')
            self.declare_parameter("payload_contact_policy", "legacy")
            self.declare_parameter('owned_attachment_calibration_policy', 'auto')
            self.declare_parameter('payload_settling_policy', 'none')
            self.declare_parameter('loaded_placement_margin_policy', 'none')
            self.declare_parameter('open_reverse_branch_policy', 'none')
            self.declare_parameter('loaded_reverse_branch_policy','none')
            self.declare_parameter('use_nominal_placement_ik_seed',False)
            self.declare_parameter('use_pre_place_first_ik_seed',False)
            self.declare_parameter('constrain_loaded_transfer_orientation',False)
            self.declare_parameter('loaded_transfer_tilt_profile','nominal')
            self.declare_parameter('post_lift_refresh_policy','none')
            self.declare_parameter('upright_grasp_policy','none')
            self.declare_parameter('upright_ik_prior_json','')
            self.declare_parameter('grip_compare_ik_prior_json','')
            self.declare_parameter('grip_compare_seed_only',False)
            self.declare_parameter('enable_scene_ranked_pregrasp',False)
            self.declare_parameter('grip_compare_prefix_json','')
            self.declare_parameter('endpoint_survey_policy','none')
            self.declare_parameter('payload_recovery_policy', 'none')
            self.declare_parameter("gripper_release_position", 0.028)
            self.declare_parameter("gripper_release_settle_s", 0.5)
            # Each Panda finger joint contributes half of the total opening.
            # Keep a 50 mm target cube between the pads instead of closing through it.
            self.declare_parameter("gripper_closed_position", 0.026)
            self.declare_parameter("enable_tactile_grasp_supervision", False)
            self.declare_parameter(
                "target_contact_topic",
                "/gazebo/target_cube/contacts",
            )
            self.declare_parameter("tactile_left_finger_token", "panda_leftfinger")
            self.declare_parameter("tactile_right_finger_token", "panda_rightfinger")
            self.declare_parameter("tactile_contact_settle_s", 0.2)
            self.declare_parameter("tactile_contact_max_age_s", 0.75)
            self.declare_parameter("tactile_release_max_retries", 1)
            self.declare_parameter("release_object_max_horizontal_motion_m", 0.05)
            self.declare_parameter("release_object_max_vertical_motion_m", 0.06)
            self.declare_parameter("gripper_allowed_planning_time", 2.0)
            self.declare_parameter("gripper_planning_attempts", 5)
            self.declare_parameter("enable_physical_grasp_verification", False)
            self.declare_parameter("physical_target_pose_topic", "/gazebo/target_pose")
            self.declare_parameter("grasp_probe_lift_m", 0.03)
            self.declare_parameter("grasp_probe_min_object_lift_m", 0.015)
            self.declare_parameter("grasp_probe_settle_s", 0.5)
            self.declare_parameter("release_settle_s", 0.0)
            self.declare_parameter("release_clearance_height", 0.12)
            self.declare_parameter("pre_place_height_offset", 0.12)
            self.declare_parameter("pre_place_candidate_attempts", 4)
            self.declare_parameter("pre_place_candidate_height_step_m", 0.0)
            self.declare_parameter("cube_symmetric_placement", False)
            self.declare_parameter("diagnose_rejected_descent", False)
            self.declare_parameter("diagnose_execution_descent", False)
            self.declare_parameter("pre_place_joint_replay_positions_csv", "")
            self.declare_parameter("pre_place_joint_replay_tolerance_rad", 0.005)
            self.declare_parameter("direct_place_candidate_attempts", 4)
            self.declare_parameter("place_transfer_max_joint_path_length", 4.5)
            self.declare_parameter("payload_transfer_tolerance_m", 0.06)
            self.declare_parameter("place_object_clearance_m", 0.008)
            self.declare_parameter("place_feedback_tolerance_m", 0.05)
            self.declare_parameter("place_feedback_max_correction_m", 0.12)
            self.declare_parameter("place_feedback_max_retries", 1)
            self.declare_parameter("place_feedback_settle_s", 0.5)
            self.declare_parameter("place_feedback_recovery_height_m", 0.05)
            self.declare_parameter("place_feedback_min_improvement_m", 0.005)
            self.declare_parameter("place_descent_stage_count", 3)
            self.declare_parameter(
                "place_descent_max_trajectory_duration_s",
                15.0,
            )
            self.declare_parameter(
                "place_descent_max_joint_path_length_rad",
                0.5,
            )
            self.declare_parameter(
                "place_descent_stage_max_horizontal_motion_m",
                0.01,
            )
            self.declare_parameter("place_descent_stage_payload_tolerance_m", 0.015)
            self.declare_parameter(
                "place_descent_endpoint_orientation_tolerance_rad",
                0.10,
            )
            self.declare_parameter("place_descent_start_tolerance_m", 0.01)
            self.declare_parameter("place_descent_start_poll_s", 0.2)
            self.declare_parameter("place_descent_start_timeout_s", 3.0)
            self.declare_parameter("place_descent_start_max_alignment_retries", 2)
            self.declare_parameter("place_descent_backend", "cartesian")
            self.declare_parameter(
                "servo_cartesian_command_topic",
                "/servo_node/delta_twist_cmds",
            )
            self.declare_parameter("servo_status_topic", "/servo_node/status")
            self.declare_parameter(
                "servo_switch_service",
                "/servo_node/switch_command_type",
            )
            self.declare_parameter(
                "servo_pause_service",
                "/servo_node/pause_servo",
            )
            self.declare_parameter("servo_descent_speed_mps", 0.01)
            self.declare_parameter("servo_command_period_s", 0.02)
            self.declare_parameter("servo_stage_position_tolerance_m", 0.002)
            self.declare_parameter("servo_stage_timeout_margin_s", 2.0)
            self.declare_parameter("servo_watchdog_period_s", 0.10)
            self.declare_parameter("servo_fault_injection_type", "none")
            self.declare_parameter("servo_fault_injection_stage", 2)
            self.declare_parameter("servo_fault_injection_delay_s", 0.50)
            self.declare_parameter(
                "servo_fault_injection_payload_drift_m",
                0.030,
            )
            self.declare_parameter(
                "servo_collision_limited_acceptance_m",
                0.012,
            )
            self.declare_parameter("enable_servo_cartesian_fallback", True)
            self.declare_parameter("payload_transfer_velocity_scaling_factor", 0.05)
            self.declare_parameter("place_descent_velocity_scaling_factor", 0.01)
            self.declare_parameter(
                "place_descent_recovery_velocity_scaling_factor",
                0.02,
            )
            self.declare_parameter(
                "payload_transfer_execution_replan_max_retries",
                2,
            )
            self.declare_parameter(
                "payload_transfer_execution_replan_settle_s",
                0.25,
            )
            self.declare_parameter("allow_ompl_release_retreat_fallback", False)
            self.declare_parameter("release_retreat_max_joint_path_length", 1.5)
            self.declare_parameter("return_home_after_success", False)
            self.declare_parameter("return_home_scene_settle_s", 1.0)
            self.declare_parameter("return_home_max_retries", 3)
            self.declare_parameter("approach_scene_settle_s", 0.0)
            self.declare_parameter("object_attach_scene_settle_s", 0.0)
            self.declare_parameter("require_planning_scene_ready", False)
            self.declare_parameter(
                "required_planning_scene_object_ids",
                ["table", "obstacle_block"],
            )
            self.declare_parameter("planning_scene_ready_timeout_s", 5.0)
            self.declare_parameter("planning_scene_ready_poll_s", 0.2)
            self.declare_parameter("grasp_probe_max_retries", 1)
            self.declare_parameter("preclose_recenter_max_retries", 2)
            self.declare_parameter("grasp_preclose_max_target_drift_m", 0.015)
            self.declare_parameter("grasp_recovery_max_translation_m", 0.10)
            self.declare_parameter("grasp_finger_asymmetry_correction_gain", 1.0)
            self.declare_parameter("grasp_finger_asymmetry_min_m", 0.001)
            self.declare_parameter("grasp_finger_max_correction_m", 0.004)
            self.declare_parameter("reset_to_home_before_execute", False)
            self.declare_parameter("execution_start_tolerance", 0.05)
            self.declare_parameter("fail_on_start_state_mismatch", True)
            self.declare_parameter("joint_state_wait_timeout_s", 5.0)
            self.declare_parameter("shared_hand_cancel_probe", False)
            self.declare_parameter("enable_dynamic_replanning", False)
            self.declare_parameter("dynamic_replan_request_topic", "/dynamic_replan_request")
            self.declare_parameter("maximum_dynamic_replans", 2)
            self.declare_parameter("dynamic_replan_settle_s", 0.75)
            self.declare_parameter("plan_once", True)

            self.move_action_name = str(self.get_parameter("move_action_name").value)
            self.execute_trajectory_action_name = str(
                self.get_parameter("execute_trajectory_action_name").value
            )
            self.arm_controller_action_name = str(
                self.get_parameter("arm_controller_action_name").value
            )
            self.cartesian_service_name = str(self.get_parameter("cartesian_service_name").value)
            self.group_name = str(self.get_parameter("planning_group").value)
            self.end_effector_link = str(self.get_parameter("end_effector_link").value)
            self.planning_pipeline_id = str(
                self.get_parameter("planning_pipeline_id").value
            ).strip() or "ompl"
            self.planner_id = str(self.get_parameter("planner_id").value)
            self.planner_ids = normalize_planner_ids(
                list(self.get_parameter("planner_ids").value),
                str(self.get_parameter("planner_ids_csv").value),
                self.planner_id,
            )
            self.planner_id = self.planner_ids[0]
            self.allowed_planning_time = float(self.get_parameter("allowed_planning_time").value)
            self.planning_attempts = int(self.get_parameter("planning_attempts").value)
            self.ompl_velocity_scaling_factor = max(
                0.01,
                min(
                    1.0,
                    float(
                        self.get_parameter(
                            "ompl_velocity_scaling_factor"
                        ).value
                    ),
                ),
            )
            self.ompl_invalid_plan_retries = max(
                0,
                int(self.get_parameter("ompl_invalid_plan_retries").value),
            )
            self.recovery_ompl_retries = max(
                0,
                int(self.get_parameter("recovery_ompl_retries").value),
            )
            self.recovery_planner_id = str(
                self.get_parameter("recovery_planner_id").value
            ).strip() or self.planner_id
            self.position_tolerance = float(self.get_parameter("position_tolerance").value)
            self.use_fixed_home_start = bool(self.get_parameter("use_fixed_home_start").value)
            self.pre_grasp_orientation_tolerance = float(
                self.get_parameter("pre_grasp_orientation_tolerance").value
            )
            self.recovery_orientation_tolerance = min(
                self.pre_grasp_orientation_tolerance,
                max(
                    0.01,
                    float(
                        self.get_parameter(
                            "recovery_orientation_tolerance"
                        ).value
                    ),
                ),
            )
            self.recovery_orientation_tolerance_step = max(
                0.0,
                float(
                    self.get_parameter(
                        "recovery_orientation_tolerance_step"
                    ).value
                ),
            )
            self.equivalent_grasp_yaw_offsets_deg = [
                float(value)
                for value in self.get_parameter(
                    "equivalent_grasp_yaw_offsets_deg"
                ).value
            ]
            self.rotate_equivalent_grasp_approach = bool(
                self.get_parameter("rotate_equivalent_grasp_approach").value
            )
            self.restrict_grasp_yaw_to_nominal = bool(
                self.get_parameter("restrict_grasp_yaw_to_nominal").value
            )
            self.force_grasp_yaw_offset = bool(
                self.get_parameter("force_grasp_yaw_offset").value
            )
            self.forced_grasp_yaw_offset_deg = float(
                self.get_parameter("forced_grasp_yaw_offset_deg").value
            )
            if self.restrict_grasp_yaw_to_nominal or self.force_grasp_yaw_offset:
                self.equivalent_grasp_yaw_offsets_deg = []
            self.enable_grasp_candidate_prevalidation = bool(
                self.get_parameter("enable_grasp_candidate_prevalidation").value
            )
            self.stop_after_grasp_candidate_prevalidation = bool(
                self.get_parameter(
                    "stop_after_grasp_candidate_prevalidation"
                ).value
            )
            if (
                self.stop_after_grasp_candidate_prevalidation
                and not self.enable_grasp_candidate_prevalidation
            ):
                raise ValueError(
                    "prevalidation-only mode requires grasp candidate prevalidation"
                )
            self.enable_grasp_candidate_clearance_scoring = bool(
                self.get_parameter("enable_grasp_candidate_clearance_scoring").value
            )
            self.grasp_candidate_clearance_service_name = str(
                self.get_parameter("grasp_candidate_clearance_service_name").value
            )
            self.grasp_candidate_clearance_reference_m = max(
                1e-6,
                float(
                    self.get_parameter("grasp_candidate_clearance_reference_m").value
                ),
            )
            self.grasp_candidate_clearance_excluded_world_objects = [
                str(value)
                for value in self.get_parameter(
                    "grasp_candidate_clearance_excluded_world_objects"
                ).value
                if str(value)
            ]
            if (bool(self.get_parameter("enable_place_endpoint_precheck").value)
                    and not self.enable_grasp_candidate_prevalidation):
                raise ValueError("placement endpoint precheck requires grasp candidate prevalidation")
            if (bool(self.get_parameter("enable_loaded_path_precheck").value)
                    and not bool(self.get_parameter("enable_place_endpoint_precheck").value)):
                raise ValueError("loaded path precheck requires placement endpoint precheck")
            pitch = float(self.get_parameter("grasp_pitch_offset_deg").value)
            self.grasp_candidate_policy = str(self.get_parameter("grasp_candidate_policy").value)
            self.task_geometry_policy = str(self.get_parameter('task_geometry_policy').value)
            validate_geometry_policy(self.task_geometry_policy)
            snapshot_file=str(self.get_parameter('controlled_target_snapshot_file').value)
            self.controlled_snapshot=load_snapshot(snapshot_file) if snapshot_file else None
            self.controlled_live_guard=None
            self.controlled_live_message=None
            self.controlled_live_received=None
            self.controlled_execution_guarded=False
            self.start_scene_admission_policy = str(self.get_parameter('start_scene_admission_policy').value)
            if self.start_scene_admission_policy not in ('none', 'shared_start_scene_admission_v1'):
                raise ValueError('unsupported initial scene admission policy')
            if self.start_scene_admission_policy != 'none' and not self.controlled_snapshot:
                raise ValueError('initial scene admission requires explicit controlled RGB-D input')
            self.start_scene_admission = None
            self.verify_workcell_fk=bool(self.get_parameter('verify_workcell_fk').value)
            self.outside_branch_proposals=bool(self.get_parameter('outside_branch_proposals').value)
            self.outside_branch_receipt=None
            self.outside_pose_receipt=None
            self.outside_upright_checks=[]
            self.center_stock_pinch=bool(self.get_parameter('center_stock_pinch').value)
            self.model_palm_clearance=bool(self.get_parameter('model_palm_clearance').value)
            self.online_outside_connection=bool(self.get_parameter('online_outside_connection').value)
            self.outside_shape_timing=bool(self.get_parameter('outside_shape_timing').value)
            if self.outside_shape_timing and not self.online_outside_connection:raise ValueError('outside timing requires online connection')
            self.outside_release_midpoints=bool(self.get_parameter('outside_release_midpoints').value)
            if self.outside_release_midpoints and not self.outside_shape_timing:raise ValueError('release grid needs checked outside timing')
            self.stock_pitch_compensation=bool(self.get_parameter('stock_pitch_compensation').value)
            if self.stock_pitch_compensation and not self.outside_release_midpoints:raise ValueError('stock pitch needs midpoint profile')
            self.settled_transfer_handoff=bool(self.get_parameter('settled_transfer_handoff').value)
            if self.settled_transfer_handoff and not self.stock_pitch_compensation:raise ValueError('stationary handoff needs pivot profile')
            self.require_scene_handoff=bool(self.get_parameter('require_scene_handoff').value)
            if self.require_scene_handoff and not self.settled_transfer_handoff:raise ValueError('scene handoff needs stationary profile')
            self.bound_transfer_derivatives=bool(self.get_parameter('bound_transfer_derivatives').value)
            if self.bound_transfer_derivatives and not self.require_scene_handoff:raise ValueError('derivative envelope needs scene agreement')
            self.use_scene_origin=bool(self.get_parameter('use_scene_origin').value)
            self.diagnose_late_held_state=bool(self.get_parameter('diagnose_late_held_state').value)
            self.enable_held_dispatch=bool(self.get_parameter('enable_held_dispatch').value)
            self.compact_held_read=bool(self.get_parameter('compact_held_read').value)
            self.batched_held_tail=bool(self.get_parameter('batched_held_tail').value)
            self.slow_checked_carry=bool(self.get_parameter('slow_checked_carry').value)
            self.fixed_lift_time_profile=str(self.get_parameter('fixed_lift_time_profile').value)
            if self.fixed_lift_time_profile!='off':
                from .fixed_lift_time_study import PROFILES
                if (self.fixed_lift_time_profile not in PROFILES or not self.enable_held_dispatch
                        or self.slow_checked_carry or not self.get_parameter('use_sim_time').value
                        or self.get_parameter('gripper_execution_policy').value!='shared_hand_effort_execution_v2'):
                    raise ValueError('fixed lift comparison requires the guarded simulation profile')
            self.held_gc_boundary=bool(self.get_parameter('held_gc_boundary').value)
            from .finger_contact_geometry import fixed_pad_scope,pad_source_binding,require_pad_stop
            self.fixed_pad_diagnostic=self.get_parameter('fixed_pad_diagnostic').value
            self.fixed_pad_scene=self.get_parameter('fixed_pad_scene').value
            self.stop_pad_urdf_sha256=self.get_parameter('stop_pad_urdf_sha256').value
            if self.stop_pad_urdf_sha256:
                require_pad_stop(self.controlled_snapshot,self.stop_pad_urdf_sha256,
                    guarded=(self.verify_workcell_fk and self.get_parameter('arm_motion_cancel_probe').value
                        and self.get_parameter('execute_trajectories').value and self.get_parameter('use_sim_time').value
                        and self.get_parameter('finger_contact_profile').value=='flat_pad_v1'
                        and not self.fixed_pad_diagnostic and not self.enable_held_dispatch
                        and self.get_parameter('gripper_execution_policy').value=='shared_hand_effort_execution_v2'
                        and self.get_parameter('hand_release_waveform').value=='quintic_release_v1'
                        and self.get_parameter('admission_description_sha256').value==self.stop_pad_urdf_sha256))
            hold_surface=fixed_pad_scope(self.fixed_pad_diagnostic,self.get_parameter('finger_contact_profile').value,
                scene=self.fixed_pad_scene,
                guarded=(self.enable_held_dispatch and self.compact_held_read and self.batched_held_tail
                    and self.held_gc_boundary and self.stock_pitch_compensation and not self.slow_checked_carry
                    and bool(self.controlled_snapshot) and self.controlled_snapshot['body']['world_sha256']
                        ==self.get_parameter('admission_world_sha256').value
                    and self.get_parameter('use_sim_time').value and not self.get_parameter('arm_motion_cancel_probe').value),
                lift_time=self.fixed_lift_time_profile,hand=self.get_parameter('gripper_execution_policy').value,
                release=self.get_parameter('hand_release_waveform').value,binding=pad_source_binding(self.controlled_snapshot))
            if self.held_gc_boundary and not (self.enable_held_dispatch and self.batched_held_tail
                                              and self.compact_held_read and not self.slow_checked_carry):
                raise ValueError('GC boundary comparison needs the batched, compact stock-rate held dispatch')
            if self.slow_checked_carry and not (self.enable_held_dispatch and self.batched_held_tail
                                               and self.get_parameter('outside_shape_timing').value):
                raise ValueError('carry rate comparison requires independent held dispatch and original timing proof')
            if (self.fixed_pad_diagnostic and self.enable_held_dispatch and self.online_outside_connection
                    and self.bound_transfer_derivatives and not self.slow_checked_carry):
                from .outside_time_law import TRANSFER_RESERVATION
                self.outside_transfer_reservation=TRANSFER_RESERVATION
            if self.batched_held_tail and not self.enable_held_dispatch:
                raise ValueError('independent contact tail requires checked dispatch')
            if self.compact_held_read and not self.enable_held_dispatch:
                raise ValueError('compact held read requires checked dispatch')
            if self.diagnose_late_held_state and not self.use_scene_origin:
                raise ValueError('late held-state diagnostic requires measured scene origin')
            self.fresh_handoff_entry=bool(self.get_parameter('fresh_handoff_entry').value)
            if self.fresh_handoff_entry and not self.use_scene_origin:raise ValueError('fresh entry requires scene-origin verification')
            if self.use_scene_origin and not self.bound_transfer_derivatives:raise ValueError('producer synchronization needs bounded handoff')
            if self.online_outside_connection and not self.model_palm_clearance:
                raise ValueError('online connection requires model-derived palm clearance')
            if self.model_palm_clearance and not self.center_stock_pinch:
                raise ValueError('palm clearance requires stock centered branch generation')
            if self.center_stock_pinch and not self.outside_branch_proposals:
                raise ValueError('stock pinch correction requires outside branches')
            from .grasp_selection_bias import OUTSIDE_SCORE
            if self.outside_branch_proposals != (str(self.get_parameter('grasp_selection_policy').value)==OUTSIDE_SCORE):
                raise ValueError('outside branches require their dedicated complete-suffix selection policy')
            if self.outside_branch_proposals and (not self.verify_workcell_fk or not self.controlled_snapshot
                    or self.grasp_candidate_policy!=SHARED_GRASP_POLICY):
                raise ValueError('outside branch generation requires model-verified controlled shared input')
            if self.verify_workcell_fk and self.start_scene_admission_policy=='none':
                raise ValueError('workcell FK requires shared admission')
            self.endpoint_fk_agreement=None
            from .shared_numeric_limits import validate_policy as validate_numeric_policy,recovery_limit
            self.numeric_limits_policy=validate_numeric_policy(str(self.get_parameter('numeric_limits_policy').value))
            from .arm_action_deadlines import POLICY as ARM_DEADLINE_POLICY
            self.arm_action_deadline_policy=str(self.get_parameter('arm_action_deadline_policy').value)
            if self.arm_action_deadline_policy not in ('none',ARM_DEADLINE_POLICY):
                raise ValueError('unknown arm action deadline policy')
            self.arm_action_operation=None
            self.arm_action_deadline_events=[]
            self.arm_action_deferred_result=None
            from .command_clearance import validate_policy as validate_clearance_policy
            self.command_clearance_policy=validate_clearance_policy(str(self.get_parameter('command_clearance_policy').value))
            self.arm_motion_cancel_probe=bool(self.get_parameter('arm_motion_cancel_probe').value)
            self.arm_motion_cancel_probe_used=False
            self.numeric_planning_calls=[]
            self.effective_recovery_attempt_limit=recovery_limit(self.numeric_limits_policy,PAYLOAD_RECOVERY_SPEC['maximum_attempts'])
            from .grasp_selection_bias import validate_policy as validate_selection_policy
            self.grasp_selection_policy=validate_selection_policy(str(self.get_parameter('grasp_selection_policy').value))
            self.grasp_selection_audit=None
            self.first_complete_suffix_stop=None
            from .shared_arm_timing import validate_policy as validate_arm_timing
            self.arm_timing_policy=validate_arm_timing(str(self.get_parameter('arm_timing_policy').value))
            self.arm_timing_events=[]
            self.arm_timing_approved={}
            if self.enable_held_dispatch:
                if not (self.use_scene_origin and self.controlled_snapshot and self.online_outside_connection
                        and self.arm_timing_policy!='none' and self.arm_action_deadline_policy!='none'
                        and not self.diagnose_late_held_state and self.execute_trajectory_action_name=='/execute_trajectory'):
                    raise ValueError('held dispatch needs the guarded owned online route and its action deadline')
                from .held_dispatch import LiveInputs
                from geometry_msgs.msg import TransformStamped
                from moveit_msgs.msg import PlanningScene
                self.held_dispatch_inputs=LiveInputs(contact_profile=hold_surface)
                self.create_subscription(TransformStamped,'/gazebo/target_pose_acquired',self.held_dispatch_inputs.pose,
                                         qos_profile_sensor_data)
                from . import qualified_python_success as startup_policy
                if self.fixed_pad_diagnostic and os.environ.get(startup_policy.ENV) == startup_policy.POLICY:
                    from .monitor_bootstrap import StartupMonitor
                    self.startup_monitor = StartupMonitor(self, self.held_dispatch_inputs, PlanningScene, Trigger)
                else:
                    self.create_subscription(PlanningScene,'/monitored_planning_scene',self.held_dispatch_inputs.scene,10)
            self.arm_retime_client=None
            self.stationary_alignment_events=[]
            self.stationary_alignment_client=None
            if self.arm_timing_policy!='none':
                if (self.start_scene_admission_policy=='none' or not self.controlled_snapshot
                        or str(self.get_parameter('payload_contact_policy').value)!='shared_payload_contacts_v1'
                        or not bool(self.get_parameter('execute_trajectories').value)):
                    raise ValueError('shared arm timing requires controlled initial admission')
                from panda_manipulation_cpp.srv import RetimeArmTrajectory, VerifyStationaryAlignment
                self.arm_retime_client=self.create_client(RetimeArmTrajectory,'/retime_arm_trajectory')
                self.stationary_alignment_client=self.create_client(VerifyStationaryAlignment,'/verify_stationary_alignment')
            if self.grasp_selection_policy!='none' and (self.start_scene_admission_policy=='none'
                    or not self.controlled_snapshot or self.grasp_candidate_policy!=SHARED_GRASP_POLICY):
                raise ValueError('grasp selection bias requires guarded controlled shared candidates')
            from .start_scene_admission import START_SCENE_READY_ENDPOINT, START_SCENE_GUARDED_ENDPOINT
            has_admission = self.start_scene_admission_policy != 'none'
            guarded_discovery = self.fixed_pad_diagnostic and has_admission
            self.start_scene_readiness_client = (self.create_client(Trigger, START_SCENE_READY_ENDPOINT)
                                                 if guarded_discovery else None)
            admission_endpoint = START_SCENE_GUARDED_ENDPOINT if guarded_discovery else '/shared_start_scene_admission'
            self.start_scene_admission_client = (self.create_client(Trigger, admission_endpoint)
                                                 if has_admission else None)
            if self.controlled_snapshot and self.task_geometry_policy!=NOMINAL_GEOMETRY_POLICY:
                raise ValueError('controlled RGB-D input requires explicit nominal geometry')
            self.use_local_controlled_candidates = (
                bool(self.get_parameter('prefer_local_controlled_candidates').value)
                and self.controlled_snapshot is not None
                and has_admission
            )
            if self.use_local_controlled_candidates:
                if self.grasp_candidate_policy != SHARED_GRASP_POLICY:
                    raise ValueError('local controlled candidates require the shared palm policy')
                self.local_candidate_place = PoseSpec(
                    'panda_link0',
                    Vector3(*(float(self.get_parameter('local_candidate_place_'+axis).value)
                              for axis in ('x', 'y', 'z'))),
                    Quaternion(0., 0., 0., 1.),
                )
            self.shared_grasp_candidates = []
            self.shared_grasp_contract = None
            if self.grasp_candidate_policy not in ("legacy", SHARED_GRASP_POLICY):
                raise ValueError("unsupported grasp candidate policy")
            if self.grasp_candidate_policy == SHARED_GRASP_POLICY:
                if (pitch or self.force_grasp_yaw_offset or self.restrict_grasp_yaw_to_nominal
                        or not self.enable_grasp_candidate_prevalidation
                        or not bool(self.get_parameter("enable_loaded_path_precheck").value)
                        or bool(self.get_parameter("defer_grasp_candidate_prevalidation_until_dynamic_replan").value)
                        or int(self.get_parameter("grasp_candidate_prevalidation_samples_per_yaw").value) != 1):
                    raise ValueError("shared candidates require immediate loaded prevalidation without extra pitch/yaw transforms or repeated samples")
                self.equivalent_grasp_yaw_offsets_deg = []
            if not isfinite(pitch) or abs(pitch) > 20:
                raise ValueError("grasp pitch must be finite and within +/-20 degrees")
            if pitch and (
                not bool(self.get_parameter("enable_loaded_path_precheck").value)
                or bool(self.get_parameter("defer_grasp_candidate_prevalidation_until_dynamic_replan").value)
            ):
                raise ValueError("pitched grasps require immediate loaded-path prevalidation")
            self.grasp_candidate_prevalidation_min_fraction = min(
                1.0,
                max(
                    0.0,
                    float(
                        self.get_parameter(
                            "grasp_candidate_prevalidation_min_fraction"
                        ).value
                    ),
                ),
            )
            self.grasp_candidate_prevalidation_min_joint_limit_margin = min(
                1.0,
                max(
                    0.0,
                    float(
                        self.get_parameter(
                            "grasp_candidate_prevalidation_min_joint_limit_margin"
                        ).value
                    ),
                ),
            )
            self.grasp_candidate_min_obstacle_clearance_m = float(
                self.get_parameter("grasp_candidate_min_obstacle_clearance_m").value
            )
            if (not isfinite(self.grasp_candidate_min_obstacle_clearance_m)
                    or self.grasp_candidate_min_obstacle_clearance_m < 0.0):
                raise ValueError("minimum grasp obstacle clearance must be finite and nonnegative")
            if (self.grasp_candidate_min_obstacle_clearance_m > 0.0
                    and not self.enable_grasp_candidate_clearance_scoring):
                raise ValueError("minimum grasp obstacle clearance requires clearance scoring")
            if (self.grasp_candidate_min_obstacle_clearance_m > 0.0
                    and not bool(self.get_parameter("enable_grasp_candidate_prevalidation").value)):
                raise ValueError("minimum grasp obstacle clearance requires candidate prevalidation")
            self.grasp_candidate_prevalidation_scene_settle_s = max(
                0.0,
                float(
                    self.get_parameter(
                        "grasp_candidate_prevalidation_scene_settle_s"
                    ).value
                ),
            )
            self.grasp_candidate_prevalidation_max_rounds = max(
                1,
                int(
                    self.get_parameter(
                        "grasp_candidate_prevalidation_max_rounds"
                    ).value
                ),
            )
            self.grasp_candidate_prevalidation_samples_per_yaw = max(
                1,
                int(
                    self.get_parameter(
                        "grasp_candidate_prevalidation_samples_per_yaw"
                    ).value
                ),
            )
            self.defer_grasp_candidate_prevalidation_until_dynamic_replan = bool(
                self.get_parameter(
                    "defer_grasp_candidate_prevalidation_until_dynamic_replan"
                ).value
            )
            self.cartesian_max_step = float(self.get_parameter("cartesian_max_step").value)
            self.cartesian_retry_max_step = float(self.get_parameter("cartesian_retry_max_step").value)
            configured_timing_retry_steps = [
                float(value)
                for value in self.get_parameter(
                    "cartesian_timing_retry_max_steps"
                ).value
            ]
            self.cartesian_timing_retry_max_steps = [
                min(self.cartesian_retry_max_step, max(0.001, value))
                for value in configured_timing_retry_steps
            ]
            self.cartesian_start_state_replan_max_retries = max(
                0,
                int(
                    self.get_parameter(
                        "cartesian_start_state_replan_max_retries"
                    ).value
                ),
            )
            self.cartesian_execution_replan_max_retries = max(
                0,
                int(
                    self.get_parameter(
                        "cartesian_execution_replan_max_retries"
                    ).value
                ),
            )
            self.cartesian_execution_replan_settle_s = max(
                0.0,
                float(
                    self.get_parameter(
                        "cartesian_execution_replan_settle_s"
                    ).value
                ),
            )
            self.arm_execution_endpoint_acceptance_tolerance_rad = max(
                0.0,
                float(
                    self.get_parameter(
                        "arm_execution_endpoint_acceptance_tolerance_rad"
                    ).value
                ),
            )
            self.cartesian_jump_threshold = float(self.get_parameter("cartesian_jump_threshold").value)
            self.cartesian_min_fraction = float(self.get_parameter("cartesian_min_fraction").value)
            self.cartesian_avoid_collisions = bool(self.get_parameter("cartesian_avoid_collisions").value)
            self.diagnose_direct_path_to_pre_grasp = bool(
                self.get_parameter("diagnose_direct_path_to_pre_grasp").value
            )
            self.require_direct_path_blocked = bool(
                self.get_parameter("require_direct_path_blocked").value
            )
            self.direct_path_blocked_fraction_threshold = float(
                self.get_parameter("direct_path_blocked_fraction_threshold").value
            )
            self.use_ompl_for_place = bool(
                self.get_parameter("use_ompl_for_place").value
            )
            self.use_cartesian_pre_place_transfer = bool(
                self.get_parameter("use_cartesian_pre_place_transfer").value
            )
            self.pre_place_transfer_stage_count = max(
                1,
                int(self.get_parameter("pre_place_transfer_stage_count").value),
            )
            self.cartesian_velocity_scaling_factor = float(
                self.get_parameter("cartesian_velocity_scaling_factor").value
            )
            self.cartesian_acceleration_scaling_factor = float(
                self.get_parameter("cartesian_acceleration_scaling_factor").value
            )
            self.contact_approach_velocity_scaling_factor = max(
                0.01,
                min(
                    1.0,
                    float(
                        self.get_parameter(
                            "contact_approach_velocity_scaling_factor"
                        ).value
                    ),
                ),
            )
            self.contact_approach_acceleration_scaling_factor = max(
                0.01,
                min(
                    1.0,
                    float(
                        self.get_parameter(
                            "contact_approach_acceleration_scaling_factor"
                        ).value
                    ),
                ),
            )
            self.enable_cartesian_approach_recovery = bool(
                self.get_parameter("enable_cartesian_approach_recovery").value
            )
            self.approach_recovery_ratio = float(self.get_parameter("approach_recovery_ratio").value)
            configured_approach_ratios = [
                float(value)
                for value in self.get_parameter("approach_recovery_ratios").value
            ]
            self.approach_recovery_ratios = [
                min(0.9, max(0.1, value))
                for value in configured_approach_ratios
            ] or [min(0.9, max(0.1, self.approach_recovery_ratio))]
            self.enable_pre_grasp_alignment_recovery = bool(
                self.get_parameter("enable_pre_grasp_alignment_recovery").value
            )
            self.pre_grasp_alignment_staging_height = float(
                self.get_parameter("pre_grasp_alignment_staging_height").value
            )
            self.pre_grasp_alignment_recovery_min_fraction = float(
                self.get_parameter(
                    "pre_grasp_alignment_recovery_min_fraction"
                ).value
            )
            self.pre_grasp_alignment_prefix_min_fraction = min(
                self.pre_grasp_alignment_recovery_min_fraction,
                max(
                    0.1,
                    float(
                        self.get_parameter(
                            "pre_grasp_alignment_prefix_min_fraction"
                        ).value
                    ),
                ),
            )
            self.pre_grasp_alignment_prefix_max_attempts = max(
                0,
                int(
                    self.get_parameter(
                        "pre_grasp_alignment_prefix_max_attempts"
                    ).value
                ),
            )
            self.contact_prefix_min_fraction = min(
                self.cartesian_min_fraction,
                max(
                    0.1,
                    float(
                        self.get_parameter(
                            "contact_prefix_min_fraction"
                        ).value
                    ),
                ),
            )
            self.contact_prefix_max_attempts = max(
                0,
                int(self.get_parameter("contact_prefix_max_attempts").value),
            )
            self.execute_trajectories = bool(self.get_parameter("execute_trajectories").value)
            self.visualize_only_execution = bool(self.get_parameter("visualize_only_execution").value)
            self.validate_plan_only_gripper = bool(self.get_parameter("validate_plan_only_gripper").value)
            self.plan_only_initial_finger_position = float(
                self.get_parameter("plan_only_initial_finger_position").value
            )
            if not isfinite(self.plan_only_initial_finger_position) or not 0.0 <= self.plan_only_initial_finger_position <= 0.04:
                raise ValueError("plan_only_initial_finger_position must be within [0, 0.04] m")
            self.ompl_execution_backend = str(self.get_parameter("ompl_execution_backend").value)
            self.execute_gripper = bool(self.get_parameter("execute_gripper").value)
            self.gripper_group_name = str(self.get_parameter("gripper_group_name").value)
            self.gripper_execution_backend = str(
                self.get_parameter("gripper_execution_backend").value
            )
            self.gripper_action_name = str(self.get_parameter("gripper_action_name").value)
            self.gripper_motion_duration_s = float(
                self.get_parameter("gripper_motion_duration_s").value
            )
            self.gripper_free_motion_max_retries = int(
                self.get_parameter("gripper_free_motion_max_retries").value
            )
            self.gripper_goal_rejection_max_retries = max(
                0,
                int(
                    self.get_parameter(
                        "gripper_goal_rejection_max_retries"
                    ).value
                ),
            )
            self.gripper_goal_rejection_retry_delay_s = max(
                0.1,
                float(
                    self.get_parameter(
                        "gripper_goal_rejection_retry_delay_s"
                    ).value
                ),
            )
            self.gripper_close_in_place_max_retries = max(
                0,
                int(
                    self.get_parameter(
                        "gripper_close_in_place_max_retries"
                    ).value
                ),
            )
            self.gripper_close_min_movement_m = max(
                0.0,
                float(
                    self.get_parameter("gripper_close_min_movement_m").value
                ),
            )
            self.gripper_endpoint_acceptance_tolerance_m = max(
                0.0,
                float(
                    self.get_parameter(
                        "gripper_endpoint_acceptance_tolerance_m"
                    ).value
                ),
            )
            self.gripper_open_position = float(self.get_parameter("gripper_open_position").value)
            self.gripper_release_position = float(
                self.get_parameter("gripper_release_position").value
            )
            self.gripper_release_settle_s = max(
                0.0,
                float(self.get_parameter("gripper_release_settle_s").value),
            )
            self.gripper_closed_position = float(self.get_parameter("gripper_closed_position").value)
            self.gripper_command_policy = str(self.get_parameter("gripper_command_policy").value)
            validate_hand_goals(self.gripper_command_policy, self.gripper_open_position, self.gripper_closed_position)
            if self.gripper_command_policy == SHARED_HAND_POLICY and (
                    self.grasp_candidate_policy != SHARED_GRASP_POLICY or
                    self.gripper_execution_backend != "follow_joint_trajectory"):
                raise ValueError("shared hand goals require shared palm candidates and the physical trajectory backend")
            self.gripper_command_history = []
            self.gripper_execution_policy = str(self.get_parameter("gripper_execution_policy").value)
            self.hand_release_waveform=str(self.get_parameter('hand_release_waveform').value)
            if self.hand_release_waveform!='linear' and self.gripper_execution_policy!=HAND_EFFORT_EXECUTION:
                raise ValueError('release waveform study requires bounded hand effort')
            if self.gripper_execution_policy not in ("legacy", SHARED_HAND_EXECUTION,HAND_EFFORT_EXECUTION):
                raise ValueError("unsupported gripper execution policy")
            if self.gripper_execution_policy in (SHARED_HAND_EXECUTION,HAND_EFFORT_EXECUTION) and (
                    self.gripper_command_policy != SHARED_HAND_POLICY or
                    not self.execute_trajectories or self.visualize_only_execution or not self.execute_gripper):
                raise ValueError("shared hand execution requires shared goals and physical execution")
            from panda_manipulation.shared_hand_execution import validate_feedback_clock
            validate_feedback_clock(self.gripper_execution_policy, self.get_parameter('use_sim_time').value)
            self.gripper_execution_results = []
            self.payload_contact_policy = str(self.get_parameter('payload_contact_policy').value)
            self.payload_recovery_policy = str(self.get_parameter('payload_recovery_policy').value)
            if self.payload_recovery_policy not in ('none', PAYLOAD_RECOVERY_POLICY):
                raise ValueError('unsupported payload recovery policy')
            if self.payload_contact_policy not in ('legacy', 'shared_payload_contacts_v1'):
                raise ValueError('unsupported payload contact policy')
            self.direct_place_diagnostic = bool(self.get_parameter('direct_place_diagnostic').value)
            if self.direct_place_diagnostic and (self.payload_contact_policy == 'legacy'
                    or not self.use_ompl_for_place or self.use_cartesian_pre_place_transfer):
                raise ValueError('direct-place diagnostic requires shared execution and the OMPL placement route')
            if self.payload_contact_policy != 'legacy' and (
                    self.gripper_execution_policy not in (SHARED_HAND_EXECUTION,HAND_EFFORT_EXECUTION) or not self.use_ompl_for_place):
                raise ValueError('shared payload contacts require shared physical execution and staged placement')
            self.shared_hand_cancellations = []
            self.shared_hand_cancel_probe = bool(self.get_parameter('shared_hand_cancel_probe').value)
            if self.shared_hand_cancel_probe and self.gripper_execution_policy != SHARED_HAND_EXECUTION:
                raise ValueError('hand cancellation probe requires shared physical execution')
            self.enable_tactile_grasp_supervision = bool(
                self.get_parameter("enable_tactile_grasp_supervision").value
            )
            self.target_contact_topic = str(
                self.get_parameter("target_contact_topic").value
            )
            self.tactile_finger_tokens = {
                "left": str(self.get_parameter("tactile_left_finger_token").value),
                "right": str(self.get_parameter("tactile_right_finger_token").value),
            }
            self.tactile_contact_settle_s = max(
                0.0,
                float(self.get_parameter("tactile_contact_settle_s").value),
            )
            self.tactile_contact_max_age_s = max(
                0.01,
                float(self.get_parameter("tactile_contact_max_age_s").value),
            )
            self.tactile_release_max_retries = max(
                0,
                int(self.get_parameter("tactile_release_max_retries").value),
            )
            self.release_object_max_horizontal_motion_m = max(
                0.0,
                float(
                    self.get_parameter(
                        "release_object_max_horizontal_motion_m"
                    ).value
                ),
            )
            self.release_object_max_vertical_motion_m = max(
                0.0,
                float(
                    self.get_parameter(
                        "release_object_max_vertical_motion_m"
                    ).value
                ),
            )
            self.gripper_allowed_planning_time = float(
                self.get_parameter("gripper_allowed_planning_time").value
            )
            self.gripper_planning_attempts = int(self.get_parameter("gripper_planning_attempts").value)
            self.enable_physical_grasp_verification = bool(
                self.get_parameter("enable_physical_grasp_verification").value
            )
            self.physical_target_pose_topic = str(
                self.get_parameter("physical_target_pose_topic").value
            )
            self.grasp_probe_lift_m = float(self.get_parameter("grasp_probe_lift_m").value)
            self.grasp_probe_min_object_lift_m = float(
                self.get_parameter("grasp_probe_min_object_lift_m").value
            )
            self.grasp_probe_settle_s = float(
                self.get_parameter("grasp_probe_settle_s").value
            )
            self.release_settle_s = float(
                self.get_parameter("release_settle_s").value
            )
            self.release_clearance_height = float(
                self.get_parameter("release_clearance_height").value
            )
            self.pre_place_height_offset = float(
                self.get_parameter("pre_place_height_offset").value
            )
            if self.task_geometry_policy == NOMINAL_GEOMETRY_POLICY:
                if (self.grasp_candidate_policy != SHARED_GRASP_POLICY
                        or self.payload_contact_policy != 'shared_payload_contacts_v1'
                        or self.gripper_execution_policy not in (SHARED_HAND_EXECUTION,HAND_EFFORT_EXECUTION)
                        or self.grasp_probe_lift_m != NOMINAL_GEOMETRY_SPEC['probe_m']
                        or self.pre_place_height_offset != NOMINAL_GEOMETRY_SPEC['pre_place_height_m']
                        or self.release_clearance_height != NOMINAL_GEOMETRY_SPEC['retreat_m']
                        or self.cartesian_max_step != NOMINAL_GEOMETRY_SPEC['cartesian_step_m']
                        or self.cartesian_min_fraction != NOMINAL_GEOMETRY_SPEC['cartesian_min_fraction']):
                    raise ValueError('shared nominal geometry requires exact guarded runtime parameters')
            self.pre_place_candidate_attempts = max(
                1,
                int(self.get_parameter("pre_place_candidate_attempts").value),
            )
            self.pre_place_joint_replay_positions = parse_joint_positions_csv(
                str(
                    self.get_parameter(
                        "pre_place_joint_replay_positions_csv"
                    ).value
                )
            )
            self.pre_place_joint_replay_tolerance_rad = max(
                0.0001,
                float(
                    self.get_parameter(
                        "pre_place_joint_replay_tolerance_rad"
                    ).value
                ),
            )
            self.direct_place_candidate_attempts = max(
                1,
                int(self.get_parameter("direct_place_candidate_attempts").value),
            )
            self.place_transfer_max_joint_path_length = float(
                self.get_parameter("place_transfer_max_joint_path_length").value
            )
            self.payload_transfer_tolerance_m = float(
                self.get_parameter("payload_transfer_tolerance_m").value
            )
            self.place_object_clearance_m = max(
                0.0,
                float(self.get_parameter("place_object_clearance_m").value),
            )
            self.place_feedback_tolerance_m = max(
                0.0,
                float(self.get_parameter("place_feedback_tolerance_m").value),
            )
            self.place_feedback_max_correction_m = max(
                self.place_feedback_tolerance_m,
                float(
                    self.get_parameter("place_feedback_max_correction_m").value
                ),
            )
            self.place_feedback_max_retries = max(
                0,
                int(self.get_parameter("place_feedback_max_retries").value),
            )
            self.place_feedback_settle_s = max(
                0.0,
                float(self.get_parameter("place_feedback_settle_s").value),
            )
            self.place_feedback_recovery_height_m = max(
                0.0,
                float(
                    self.get_parameter("place_feedback_recovery_height_m").value
                ),
            )
            self.place_feedback_min_improvement_m = max(
                0.0,
                float(
                    self.get_parameter("place_feedback_min_improvement_m").value
                ),
            )
            self.place_descent_stage_count = max(
                1,
                int(self.get_parameter("place_descent_stage_count").value),
            )
            self.place_descent_max_trajectory_duration_s = max(
                1.0,
                float(
                    self.get_parameter(
                        "place_descent_max_trajectory_duration_s"
                    ).value
                ),
            )
            self.place_descent_max_joint_path_length_rad = max(
                0.05,
                float(
                    self.get_parameter(
                        "place_descent_max_joint_path_length_rad"
                    ).value
                ),
            )
            self.place_descent_stage_max_horizontal_motion_m = max(
                0.0,
                float(
                    self.get_parameter(
                        "place_descent_stage_max_horizontal_motion_m"
                    ).value
                ),
            )
            self.place_descent_stage_payload_tolerance_m = max(
                0.0,
                float(
                    self.get_parameter(
                        "place_descent_stage_payload_tolerance_m"
                    ).value
                ),
            )
            self.place_descent_endpoint_orientation_tolerance_rad = max(
                0.0,
                float(
                    self.get_parameter(
                        "place_descent_endpoint_orientation_tolerance_rad"
                    ).value
                ),
            )
            self.place_descent_start_tolerance_m = max(
                0.0,
                float(
                    self.get_parameter("place_descent_start_tolerance_m").value
                ),
            )
            self.place_descent_start_poll_s = max(
                0.05,
                float(self.get_parameter("place_descent_start_poll_s").value),
            )
            self.place_descent_start_timeout_s = max(
                self.place_descent_start_poll_s,
                float(self.get_parameter("place_descent_start_timeout_s").value),
            )
            self.place_descent_start_max_alignment_retries = max(
                0,
                int(
                    self.get_parameter(
                        "place_descent_start_max_alignment_retries"
                    ).value
                ),
            )
            self.place_descent_backend = str(
                self.get_parameter("place_descent_backend").value
            ).strip().lower()
            if self.place_descent_backend not in {"cartesian", "servo"}:
                raise ValueError(
                    "place_descent_backend must be 'cartesian' or 'servo'"
                )
            self.servo_cartesian_command_topic = str(
                self.get_parameter("servo_cartesian_command_topic").value
            )
            self.servo_status_topic = str(
                self.get_parameter("servo_status_topic").value
            )
            self.servo_switch_service = str(
                self.get_parameter("servo_switch_service").value
            )
            self.servo_pause_service = str(
                self.get_parameter("servo_pause_service").value
            )
            self.servo_descent_speed_mps = max(
                0.001,
                min(
                    0.03,
                    float(self.get_parameter("servo_descent_speed_mps").value),
                ),
            )
            self.servo_command_period_s = max(
                0.01,
                min(
                    0.10,
                    float(self.get_parameter("servo_command_period_s").value),
                ),
            )
            self.servo_stage_position_tolerance_m = max(
                0.0005,
                min(
                    0.005,
                    float(
                        self.get_parameter(
                            "servo_stage_position_tolerance_m"
                        ).value
                    ),
                ),
            )
            self.servo_stage_timeout_margin_s = max(
                0.5,
                float(
                    self.get_parameter("servo_stage_timeout_margin_s").value
                ),
            )
            self.servo_watchdog_period_s = max(
                self.servo_command_period_s,
                float(self.get_parameter("servo_watchdog_period_s").value),
            )
            self.servo_fault_injection_type = str(
                self.get_parameter("servo_fault_injection_type").value
            ).strip().lower()
            if self.servo_fault_injection_type not in {
                "none",
                "contact_loss",
                "payload_drift",
            }:
                raise ValueError(
                    "servo_fault_injection_type must be none, contact_loss, "
                    "or payload_drift"
                )
            self.servo_fault_injection_stage = max(
                1,
                int(self.get_parameter("servo_fault_injection_stage").value),
            )
            self.servo_fault_injection_delay_s = max(
                0.0,
                float(
                    self.get_parameter("servo_fault_injection_delay_s").value
                ),
            )
            self.servo_fault_injection_payload_drift_m = max(
                0.0,
                float(
                    self.get_parameter(
                        "servo_fault_injection_payload_drift_m"
                    ).value
                ),
            )
            self.servo_collision_limited_acceptance_m = max(
                self.servo_stage_position_tolerance_m,
                min(
                    0.015,
                    float(
                        self.get_parameter(
                            "servo_collision_limited_acceptance_m"
                        ).value
                    ),
                ),
            )
            self.enable_servo_cartesian_fallback = bool(
                self.get_parameter("enable_servo_cartesian_fallback").value
            )
            self.payload_transfer_velocity_scaling_factor = max(
                0.01,
                min(
                    1.0,
                    float(
                        self.get_parameter(
                            "payload_transfer_velocity_scaling_factor"
                        ).value
                    ),
                ),
            )
            self.place_descent_velocity_scaling_factor = max(
                0.005,
                min(
                    0.1,
                    float(
                        self.get_parameter(
                            "place_descent_velocity_scaling_factor"
                        ).value
                    ),
                ),
            )
            self.place_descent_recovery_velocity_scaling_factor = max(
                self.place_descent_velocity_scaling_factor,
                min(
                    0.1,
                    float(
                        self.get_parameter(
                            "place_descent_recovery_velocity_scaling_factor"
                        ).value
                    ),
                ),
            )
            self.payload_transfer_execution_replan_max_retries = max(
                0,
                int(
                    self.get_parameter(
                        "payload_transfer_execution_replan_max_retries"
                    ).value
                ),
            )
            self.payload_transfer_execution_replan_settle_s = max(
                0.0,
                float(
                    self.get_parameter(
                        "payload_transfer_execution_replan_settle_s"
                    ).value
                ),
            )
            self.allow_ompl_release_retreat_fallback = bool(
                self.get_parameter("allow_ompl_release_retreat_fallback").value
            )
            self.release_retreat_max_joint_path_length = float(
                self.get_parameter("release_retreat_max_joint_path_length").value
            )
            self.return_home_after_success = bool(
                self.get_parameter("return_home_after_success").value
            )
            from .payload_contact_session import HOME_ACK_POLICY, home_ack_applies
            self.home_scene_ack_enabled = home_ack_applies(self.fixed_pad_diagnostic, self.enable_held_dispatch,
                                                           self.payload_contact_policy, self.return_home_after_success)
            self.home_scene_ack_policy = HOME_ACK_POLICY if self.home_scene_ack_enabled else 'none'
            self.home_admitted_static = None
            self.return_home_scene_settle_s = float(
                self.get_parameter("return_home_scene_settle_s").value
            )
            self.return_home_max_retries = max(
                0,
                int(self.get_parameter("return_home_max_retries").value),
            )
            self.approach_scene_settle_s = float(
                self.get_parameter("approach_scene_settle_s").value
            )
            self.object_attach_scene_settle_s = max(
                0.0,
                float(self.get_parameter("object_attach_scene_settle_s").value),
            )
            self.require_planning_scene_ready = bool(
                self.get_parameter("require_planning_scene_ready").value
            )
            self.required_planning_scene_object_ids = [
                str(value)
                for value in self.get_parameter(
                    "required_planning_scene_object_ids"
                ).value
                if str(value)
            ]
            self.planning_scene_ready_timeout_s = max(
                0.1,
                float(self.get_parameter("planning_scene_ready_timeout_s").value),
            )
            self.planning_scene_ready_poll_s = max(
                0.05,
                float(self.get_parameter("planning_scene_ready_poll_s").value),
            )
            self.grasp_probe_max_retries = int(
                self.get_parameter("grasp_probe_max_retries").value
            )
            self.preclose_recenter_max_retries = max(
                0,
                int(
                    self.get_parameter(
                        "preclose_recenter_max_retries"
                    ).value
                ),
            )
            self.grasp_preclose_max_target_drift_m = float(
                self.get_parameter("grasp_preclose_max_target_drift_m").value
            )
            self.grasp_recovery_max_translation_m = float(
                self.get_parameter("grasp_recovery_max_translation_m").value
            )
            self.grasp_finger_asymmetry_correction_gain = max(
                0.0,
                float(
                    self.get_parameter(
                        "grasp_finger_asymmetry_correction_gain"
                    ).value
                ),
            )
            self.grasp_finger_asymmetry_min_m = max(
                0.0,
                float(
                    self.get_parameter("grasp_finger_asymmetry_min_m").value
                ),
            )
            self.grasp_finger_max_correction_m = max(
                0.0,
                float(
                    self.get_parameter("grasp_finger_max_correction_m").value
                ),
            )
            self.reset_to_home_before_execute = bool(
                self.get_parameter("reset_to_home_before_execute").value
            )
            self.execution_start_tolerance = float(
                self.get_parameter("execution_start_tolerance").value
            )
            self.fail_on_start_state_mismatch = bool(
                self.get_parameter("fail_on_start_state_mismatch").value
            )
            self.joint_state_wait_timeout_s = float(
                self.get_parameter("joint_state_wait_timeout_s").value
            )
            self.enable_dynamic_replanning = bool(
                self.get_parameter("enable_dynamic_replanning").value
            )
            self.dynamic_replan_request_topic = str(
                self.get_parameter("dynamic_replan_request_topic").value
            )
            self.maximum_dynamic_replans = max(
                0,
                int(self.get_parameter("maximum_dynamic_replans").value),
            )
            self.dynamic_replan_settle_s = max(
                0.0,
                float(self.get_parameter("dynamic_replan_settle_s").value),
            )
            self.plan_once = bool(self.get_parameter("plan_once").value)
            if self.stop_after_grasp_candidate_prevalidation:
                self.execute_trajectories = False
                self.execute_gripper = False
                self.use_fixed_home_start = True
            if self.execute_trajectories and self.use_fixed_home_start:
                self.get_logger().warn(
                    "execute_trajectories=true requires planning from the current robot state; "
                    "overriding use_fixed_home_start=false."
                )
                self.use_fixed_home_start = False

            result_qos = QoSProfile(depth=1)
            result_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            self.result_publisher = self.create_publisher(String, "/pick_plan_result", result_qos)
            demo_qos = QoSProfile(depth=10)
            demo_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            self.demo_state_publisher = self.create_publisher(String, "/pick_demo_state", demo_qos)
            self.active_candidate_publisher = self.create_publisher(
                String,
                "/active_grasp_candidate",
                demo_qos,
            )
            self.trajectory_execution_event_publisher = self.create_publisher(
                String,
                "/trajectory_execution_event",
                10,
            )
            self.latest_physical_target_pose: Optional[Tuple[float, float, float]] = None
            self.payload_recovery_measurements = (RecoveryMeasurements()
                if self.payload_contact_policy != 'legacy' else None)
            if self.payload_recovery_policy != 'none' and (
                    self.payload_contact_policy != 'shared_payload_contacts_v1'
                    or not self.enable_physical_grasp_verification or not self.enable_tactile_grasp_supervision
                    or not self.execute_trajectories or self.visualize_only_execution or not self.plan_once
                    or self.grasp_probe_max_retries != self.effective_recovery_attempt_limit
                    or self.grasp_probe_min_object_lift_m != PAYLOAD_RECOVERY_SPEC['minimum_object_lift_m']):
                raise ValueError('measured recovery requires the shared real simulation execution and physical/contact feedback')
            self.payload_recovery_attempts = []
            self.recovery_preclose_approach_checks = []
            self.payload_recovery_observation = None
            self.payload_recovery_motion_results = []
            self.payload_probe_observations = []
            self.physical_target_reference_pose: Optional[Tuple[float, float, float]] = None
            from .attachment_calibration import POLICY as OWNED_CALIBRATION_POLICY,FULL_POSE_POLICY
            self.owned_attachment_calibration_policy = (OWNED_CALIBRATION_POLICY
                if self.payload_contact_policy!='legacy' and self.enable_physical_grasp_verification else 'none')
            requested_calibration=self.get_parameter('owned_attachment_calibration_policy').value
            if requested_calibration not in ('auto',FULL_POSE_POLICY):
                raise ValueError('unsupported owned attachment calibration request')
            if requested_calibration==FULL_POSE_POLICY:
                if (self.owned_attachment_calibration_policy=='none' or not self.execute_trajectories
                        or self.visualize_only_execution or self.task_geometry_policy!=NOMINAL_GEOMETRY_POLICY):
                    raise ValueError('full pose calibration requires real shared nominal execution')
                self.owned_attachment_calibration_policy=FULL_POSE_POLICY
            self.calibration_sampling_policy=('shared_measured_fk_sampling_v2'
                if self.owned_attachment_calibration_policy!='none' and self.start_scene_admission_policy!='none'
                and self.controlled_snapshot else 'none')
            if requested_calibration==FULL_POSE_POLICY and self.calibration_sampling_policy!='shared_measured_fk_sampling_v2':
                raise ValueError('full pose calibration requires controlled shared FK sampling')
            from .payload_settling import POLICY as SETTLING_POLICY
            from .payload_settling_reset import POLICY as RESET_SETTLING_POLICY
            self.payload_settling_policy=str(self.get_parameter('payload_settling_policy').value)
            if self.payload_settling_policy not in ('none',SETTLING_POLICY,RESET_SETTLING_POLICY):
                raise ValueError('unknown payload settling policy')
            if self.payload_settling_policy!='none' and (requested_calibration!=FULL_POSE_POLICY
                    or str(self.get_parameter('computation_budget_policy').value)=='none'):
                raise ValueError('payload settling requires full pose calibration and the shared computation budget')
            self.payload_settling_events=[]
            from .loaded_placement_margin import POLICY as LOADED_MARGIN_POLICY,SPEC as LOADED_MARGIN_SPEC
            self.loaded_placement_margin_policy=str(self.get_parameter('loaded_placement_margin_policy').value)
            if self.loaded_placement_margin_policy not in ('none',LOADED_MARGIN_POLICY):
                raise ValueError('unknown loaded placement margin policy')
            if self.loaded_placement_margin_policy!='none' and (requested_calibration!=FULL_POSE_POLICY
                    or not bool(self.get_parameter('enable_loaded_path_precheck').value) or self.payload_contact_policy!='shared_payload_contacts_v1'
                    or str(self.get_parameter('computation_budget_policy').value)=='none'):
                raise ValueError('loaded placement margin requires shared full-pose loaded lookahead and budget')
            self.loaded_placement_margin_spec=deepcopy(LOADED_MARGIN_SPEC) if self.loaded_placement_margin_policy!='none' else None
            from .open_reverse_branch import POLICY as OPEN_REVERSE_POLICY
            self.open_reverse_branch_policy=str(self.get_parameter('open_reverse_branch_policy').value)
            if self.open_reverse_branch_policy not in ('none',OPEN_REVERSE_POLICY):
                raise ValueError('unknown planned-open reverse policy')
            if self.open_reverse_branch_policy!='none' and not (
                    requested_calibration==FULL_POSE_POLICY and self.payload_contact_policy!='legacy'
                    and self.gripper_command_policy==SHARED_HAND_POLICY
                    and str(self.get_parameter('computation_budget_policy').value)=='shared_task_computation_budget_v1'
                    and self.numeric_limits_policy=='shared_planning_numeric_limits_v1'
                    and bool(self.get_parameter('enable_loaded_path_precheck').value)
                    and bool(self.get_parameter('enable_place_endpoint_precheck').value)):
                raise ValueError('planned-open reverse requires guarded full-pose loaded lookahead')
            self.open_reverse_branch_search_count=0
            self.open_reverse_branch_search=None
            self.open_reverse_branch_audits=[]
            from .private_loaded_reverse import POLICY as LOADED_REVERSE_POLICY
            self.loaded_reverse_branch_policy=str(self.get_parameter('loaded_reverse_branch_policy').value)
            self.use_nominal_placement_ik_seed=bool(self.get_parameter('use_nominal_placement_ik_seed').value)
            self.use_pre_place_first_ik_seed=bool(self.get_parameter('use_pre_place_first_ik_seed').value)
            self.constrain_loaded_transfer_orientation=bool(self.get_parameter('constrain_loaded_transfer_orientation').value)
            from .loaded_transfer_orientation import validate_profile
            self.loaded_transfer_tilt_profile=validate_profile(
                str(self.get_parameter('loaded_transfer_tilt_profile').value),
                enabled=self.constrain_loaded_transfer_orientation,
                watch_policy=str(self.get_parameter('loaded_transfer_watch_policy').value),
                selection_policy=self.grasp_selection_policy)
            if self.constrain_loaded_transfer_orientation and not (
                    self.loaded_reverse_branch_policy==LOADED_REVERSE_POLICY and self.arm_timing_policy!='none'):
                raise ValueError('loaded orientation constraint requires private loaded execution and shared retiming')
            if self.use_nominal_placement_ik_seed and self.loaded_reverse_branch_policy!=LOADED_REVERSE_POLICY:
                raise ValueError('nominal placement IK seed requires private loaded reverse diagnostics')
            if self.use_pre_place_first_ik_seed and self.loaded_reverse_branch_policy!=LOADED_REVERSE_POLICY:
                raise ValueError('pre-place-first IK seed requires private loaded reverse diagnostics')
            if self.loaded_reverse_branch_policy not in ('none',LOADED_REVERSE_POLICY):
                raise ValueError('unknown private loaded reverse policy')
            if self.loaded_reverse_branch_policy!='none' and not (
                    self.open_reverse_branch_policy==OPEN_REVERSE_POLICY and self.use_ompl_for_place
                    and not self.use_cartesian_pre_place_transfer and not self.pre_place_joint_replay_positions
                    and float(self.get_parameter('pre_place_candidate_height_step_m').value)==0.
                    and str(self.get_parameter('place_descent_backend').value)=='cartesian'
                    and not self.direct_place_diagnostic):
                raise ValueError('private loaded reverse requires guarded OMPL placement without replay/height/direct fallback')
            self.loaded_reverse_probe_audits=[]
            self.loaded_reverse_execution_audits=[]
            self.private_loaded_execution=None
            from .post_lift_refresh import POLICY as POST_LIFT_POLICY,SPEC as POST_LIFT_SPEC
            self.post_lift_refresh_policy=str(self.get_parameter('post_lift_refresh_policy').value)
            if self.post_lift_refresh_policy not in ('none',POST_LIFT_POLICY):
                raise ValueError('unknown post-lift refresh policy')
            if self.post_lift_refresh_policy!='none' and not (
                    (self.loaded_reverse_branch_policy==LOADED_REVERSE_POLICY
                     or self.get_parameter('enable_calibrated_suffix').value is True)
                    and self.owned_attachment_calibration_policy=='python_owned_attachment_pose_calibration_v2'
                    and self.payload_settling_policy=='shared_payload_settling_reset_v2'
                    and self.execute_trajectories and not self.visualize_only_execution):
                raise ValueError('post-lift refresh requires guarded physical private loaded execution and reset-v4 settling')
            self.post_lift_refresh_spec=deepcopy(POST_LIFT_SPEC) if self.post_lift_refresh_policy!='none' else None
            self.post_lift_refresh_events=[]
            from .upright_grasp import POLICY as UPRIGHT_POLICY,SEED_FIRST_POLICY,YAW90_POLICY,contract as upright_contract
            self.upright_grasp_policy=str(self.get_parameter('upright_grasp_policy').value)
            if self.upright_grasp_policy not in ('none',UPRIGHT_POLICY,SEED_FIRST_POLICY,YAW90_POLICY):
                raise ValueError('unknown upright grasp policy')
            if self.upright_grasp_policy!='none' and not (
                    self.loaded_reverse_branch_policy==LOADED_REVERSE_POLICY
                    and self.open_reverse_branch_policy==OPEN_REVERSE_POLICY
                    and self.post_lift_refresh_policy=='none' and self.execute_trajectories
                    and not self.visualize_only_execution
                    and int(self.get_parameter('grasp_candidate_prevalidation_samples_per_yaw').value)==1):
                raise ValueError('upright grasp requires isolated private loaded execution without extra model refresh')
            self.upright_grasp_spec=upright_contract(self.upright_grasp_policy) if self.upright_grasp_policy!='none' else None
            from .grasp_selection_bias import FIXED_YAWS
            if self.grasp_selection_policy in FIXED_YAWS and (
                    self.upright_grasp_policy!=SEED_FIRST_POLICY or self.arm_timing_policy=='none'
                    or self.command_clearance_policy=='none'):
                raise ValueError('fixed upright grasp is a controlled seed-first diagnostic with timing and clearance')
            self.upright_grasp_inventory=None
            self.upright_grasp_screen_events=[]
            self.upright_grasp_execution_checks=[]
            self.owned_attachment_calibration_reference = None
            self.grasp_probe_initial_z: Optional[float] = None
            self.grasp_probe_retry_count = 0
            self.preclose_recenter_retry_count = 0
            self.gripper_free_motion_retry_count = 0
            self.gripper_goal_rejection_retry_count = 0
            self.gripper_goal_rejection_retry_total = 0
            self.gripper_close_in_place_retry_count = 0
            self.gripper_close_in_place_retry_total = 0
            self.pending_finger_center_correction = (0.0, 0.0, 0.0)
            self.pre_place_candidate_attempt_count = 0
            self.pre_place_joint_target_positions: List[float] = []
            self.pre_place_joint_replay_max_plan_delta_rad: Optional[float] = None
            self.prevalidated_place_descent_trajectory = None
            self.prevalidated_place_descent_start_state = None
            self.direct_place_candidate_attempt_count = 0
            self.return_home_retry_count = 0
            self.payload_place_compensation_applied = False
            self.payload_place_compensation_m = 0.0
            self.payload_grasp_calibration_delta_m = 0.0
            self.place_descent_object_in_hand_pose: Optional[Dict[str, object]] = None
            self.place_descent_payload_reanchor_delta_m = 0.0
            self.place_feedback_retry_count = 0
            self.place_feedback_error_m: Optional[float] = None
            self.place_feedback_previous_error_m: Optional[float] = None
            self.place_feedback_improvement_m: Optional[float] = None
            self.place_descent_reference_target_pose: Optional[
                Tuple[float, float, float]
            ] = None
            self.place_descent_horizontal_motion_m: Optional[float] = None
            self.place_descent_vertical_motion_m: Optional[float] = None
            self.place_descent_motion_m: Optional[float] = None
            self.place_descent_diagnostic_recorded = False
            self.place_descent_stage_index = 0
            self.place_descent_stage_pose_keys: List[str] = []
            self.pre_place_transfer_stage_index = 0
            self.pre_place_transfer_stage_pose_keys: List[str] = []
            self.place_descent_stage_reference_target_pose: Optional[
                Tuple[float, float, float]
            ] = None
            self.place_descent_stage_reference_hand_pose: Optional[
                Tuple[float, float, float]
            ] = None
            self.place_descent_stage_diagnostics: List[Dict[str, object]] = []
            self.rejected_execution_descent_diagnostics = []
            self.place_descent_start_wait_count = 0
            self.place_descent_start_alignment_retry_count = 0
            self.place_descent_start_wait_timer = None
            self.servo_descent_timer = None
            self.servo_descent_active = False
            self.servo_descent_target_z: Optional[float] = None
            self.servo_descent_frame_id = ""
            self.servo_descent_stage_started_ns: Optional[int] = None
            self.servo_descent_stage_timeout_s = 0.0
            self.servo_watchdog_last_check_ns: Optional[int] = None
            self.servo_watchdog_check_count = 0
            self.servo_collision_deceleration_seen_in_stage = False
            self.servo_cartesian_fallback_used = False
            self.servo_cartesian_fallback_count = 0
            self.servo_fault_injection_triggered = False
            self.servo_fault_injection_observed_stage: Optional[int] = None
            self.servo_fault_injection_expected_ns: Optional[int] = None
            self.servo_fault_stop_command_ns: Optional[int] = None
            self.servo_watchdog_stop_latency_s: Optional[float] = None
            self.servo_watchdog_abort_stop_command_ns: Optional[int] = None
            self.servo_watchdog_abort_stop_monotonic_ns: Optional[int] = None
            self.servo_watchdog_abort_stage: Optional[int] = None
            self.servo_watchdog_abort_reason: Optional[str] = None
            self.latest_servo_status_code: Optional[int] = None
            self.latest_servo_status_message = ""
            self.servo_status_history: List[Dict[str, object]] = []
            self.grasp_probe_timer = None
            self.place_feedback_timer = None
            self.tactile_contact_settle_timer = None
            self.last_target_contact_ns: Dict[str, Optional[int]] = {
                "left": None,
                "right": None,
            }
            self.latest_tactile_target_collisions: Dict[str, List[str]] = {
                "left": [],
                "right": [],
            }
            self.tactile_grasp_verified = False
            self.tactile_release_verified = False
            self.tactile_release_retry_count = 0
            self.release_reference_target_pose: Optional[
                Tuple[float, float, float]
            ] = None
            self.release_object_horizontal_motion_m: Optional[float] = None
            self.release_object_vertical_motion_m: Optional[float] = None
            self.release_object_motion_m: Optional[float] = None
            self.release_settle_timer = None
            self.gripper_release_settle_timer = None
            self.return_home_scene_settle_timer = None
            self.approach_scene_settle_timer = None
            self.object_attach_scene_settle_timer = None
            self.planning_scene_ready_timer = None
            self.planning_scene_ready_started_monotonic = None
            self.planning_scene_readiness_trace = None
            self.gripper_goal_rejection_retry_timer = None
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.servo_twist_publisher = self.create_publisher(
                TwistStamped,
                self.servo_cartesian_command_topic,
                10,
            )
            self.servo_switch_client = self.create_client(
                ServoCommandType,
                self.servo_switch_service,
            )
            self.servo_pause_client = self.create_client(
                SetBool,
                self.servo_pause_service,
            )
            if self.place_descent_backend == "servo":
                self.create_subscription(
                    ServoStatus,
                    self.servo_status_topic,
                    self.on_servo_status,
                    10,
                )
            if self.enable_physical_grasp_verification:
                self.create_subscription(
                    Pose,
                    self.physical_target_pose_topic,
                    self.on_physical_target_pose,
                    qos_profile_sensor_data,
                )
            if self.enable_held_dispatch and (not self.enable_tactile_grasp_supervision
                                             or self.target_contact_topic!='/gazebo/target_cube/contacts'):
                raise ValueError('held dispatch requires the existing Gazebo tactile listener')
            if self.enable_tactile_grasp_supervision:
                callback=self.on_target_object_contacts
                qos=qos_profile_sensor_data
                if self.batched_held_tail:
                    from .held_dispatch import TAIL_TOPIC
                    self.independent_held_tail=bool(self.fixed_pad_diagnostic
                        and not self.get_parameter('held_executor_witness').value
                        and not self.get_parameter('hand_executor_witness').value)
                    if not self.independent_held_tail:
                        self.create_subscription(String,TAIL_TOPIC,self.held_dispatch_inputs.contact_batch,10)
                elif self.enable_held_dispatch:
                    def witnessed_contact(message,info):
                        self.held_dispatch_inputs.contact(message,info)
                        self.on_target_object_contacts(message)
                    callback=witnessed_contact
                    qos=QoSProfile(depth=128,reliability=ReliabilityPolicy.BEST_EFFORT)
                self.create_subscription(
                    Contacts,
                    self.target_contact_topic,
                    callback,
                    qos,
                )
            self.display_publisher = self.create_publisher(DisplayTrajectory, "/display_planned_path", 10)
            self.cpp_trajectory_metrics_history: List[Dict[str, object]] = []
            self.move_client = ActionClient(self, MoveGroup, self.move_action_name)
            self.execute_client = ActionClient(
                self,
                ExecuteTrajectory,
                self.execute_trajectory_action_name,
            )
            self.arm_trajectory_client = ActionClient(
                self,
                FollowJointTrajectory,
                self.arm_controller_action_name,
            )
            self.gripper_trajectory_client = ActionClient(
                self,
                FollowJointTrajectory,
                self.gripper_action_name,
            )
            self.cartesian_client = self.create_client(GetCartesianPath, self.cartesian_service_name)
            self.trajectory_clearance_client = self.create_client(
                EvaluateTrajectoryClearance,
                self.grasp_candidate_clearance_service_name,
            )
            from . import qualified_python_success as success_path
            from .authoritative_candidate_clearance import ENDPOINT as authoritative_clearance_endpoint
            qualified_clearance = success_path.require_policy(os.environ.get(success_path.ENV))
            self.authoritative_candidate_clearance_client = (
                self.create_client(EvaluateTrajectoryClearance, authoritative_clearance_endpoint)
                if qualified_clearance is not None else None
            )
            self.candidate_clearance_source_receipts = []
            self.diagnostic_ik_client = self.create_client(GetPositionIK, "/compute_ik")
            self.precheck_scene_client = self.create_client(GetPlanningScene, "/get_planning_scene")
            if self.use_scene_origin:
                from panda_manipulation_cpp.srv import ReadSceneOrigin
                self.scene_origin_client=self.create_client(ReadSceneOrigin,'/move_group/read_scene_origin')
                if self.enable_held_dispatch:
                    from .late_held_diagnostic import TRANSFER_PUBLICATION_SERVICE
                    self.transfer_scene_publication_client=self.create_client(Trigger,TRANSFER_PUBLICATION_SERVICE)
            if self.diagnose_late_held_state or self.enable_held_dispatch:
                service='/read_held_state_compact' if self.compact_held_read else '/read_held_state'
                self.late_held_reader_client=self.create_client(Trigger,service)
            self.payload_contact_session = None
            self.private_prediction_events = []
            self.enable_velocity_limited_descent = bool(self.get_parameter('enable_velocity_limited_descent').value)
            self.enable_continuous_loaded_descent = bool(self.get_parameter('enable_continuous_loaded_descent').value)
            self.enable_tilted_grasp_standoff = bool(self.get_parameter('enable_tilted_grasp_standoff').value)
            self.center_pad_case=str(self.get_parameter('center_pad_case').value)
            self.enable_neutral_pre_place = bool(self.get_parameter('enable_neutral_pre_place').value)
            self.enable_lazy_pregrasp = bool(self.get_parameter('enable_lazy_pregrasp').value)
            self.enable_calibrated_suffix = bool(self.get_parameter('enable_calibrated_suffix').value)
            self.enable_low_attitude_transfer = bool(self.get_parameter('enable_low_attitude_transfer').value)
            self.enable_reachable_pre_place = bool(self.get_parameter('enable_reachable_pre_place').value)
            self.enable_release_first_pre_place=bool(self.get_parameter('enable_release_first_pre_place').value)
            if self.enable_release_first_pre_place and (self.enable_reachable_pre_place or not (
                    self.enable_low_attitude_transfer and self.enable_neutral_pre_place)):
                raise ValueError('release-first pre-place requires an exclusive guarded nominal route')
            if self.enable_reachable_pre_place and not (self.enable_low_attitude_transfer and self.enable_neutral_pre_place):
                raise ValueError('reachable pre-place requires the guarded neutral and low-attitude route')
            self.calibrated_suffix_audit = None
            self.enable_transfer_duration_guard = bool(self.get_parameter('enable_transfer_duration_guard').value)
            from .velocity_limited_descent import active as descent_active, service_name as descent_service_name
            self.velocity_limited_descent_calls = []
            self.placement_fallback_checks = []
            self.pre_place_goal_requests = []
            self.direct_place_goal_requests = []
            if self.payload_contact_policy != 'legacy':
                from panda_manipulation.payload_contact_session import PayloadContactSession
                from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
                self.payload_prediction_client = self.create_client(
                    EvaluatePayloadPrediction, '/evaluate_payload_prediction')
                if self.online_outside_connection:
                    from .outside_route import SERVICE
                    self.outside_segment_client=self.create_client(EvaluatePayloadPrediction,SERVICE)
                if self.enable_calibrated_suffix:
                    from .calibrated_suffix import SERVICE as CALIBRATED_SUFFIX_SERVICE
                    self.calibrated_suffix_client = self.create_client(EvaluatePayloadPrediction,CALIBRATED_SUFFIX_SERVICE)
                if self.enable_low_attitude_transfer:
                    from .low_attitude_transfer import SERVICE as LOW_ATTITUDE_SERVICE
                    self.low_attitude_transfer_client = self.create_client(EvaluatePayloadPrediction,LOW_ATTITUDE_SERVICE)
                if self.enable_reachable_pre_place:
                    from .neutral_pre_place import REACHABLE_SERVICE
                    self.reachable_pre_place_client=self.create_client(EvaluatePayloadPrediction,REACHABLE_SERVICE)
                if descent_active(self):
                    self.velocity_limited_descent_client = self.create_client(EvaluatePayloadPrediction, descent_service_name(self))
                if self.enable_continuous_loaded_descent:
                    from .prediction_ik_diagnostics import QUALITY_SERVICE
                    self.reverse_grasp_ik_client = self.create_client(EvaluatePayloadPrediction,QUALITY_SERVICE)
                self.payload_contact_session = PayloadContactSession(
                    self, self.precheck_scene_client,
                    self.create_client(ApplyPlanningScene, '/apply_planning_scene'))
            self.precheck_fk_client = self.create_client(GetPositionFK, "/compute_fk")
            self.diagnostic_validity_client = self.create_client(GetStateValidity, "/check_state_validity")
            self.computation_budget_policy=str(self.get_parameter('computation_budget_policy').value)
            self.computation_budget_fault_profile=str(self.get_parameter('computation_budget_fault_profile').value)
            self.computation_budget_fault_timer=None
            self.computation_budget=None;self.computation_budget_timer=None
            if self.computation_budget_policy!='none':
                from .computation_budget import POLICY,ComputationBudget,ClientProxy
                if (self.computation_budget_policy!=POLICY or self.arm_timing_policy=='none'
                        or self.start_scene_admission_policy=='none' or not self.controlled_snapshot
                        or not self.plan_once or self.place_descent_backend!='cartesian'
                        or self.gripper_execution_policy=='legacy'):
                    raise ValueError('computation budget requires one guarded controlled shared execution without Servo')
                self.computation_budget=ComputationBudget()
                self.first_budgeted_plan_transport=None
                for name,label,role in (
                    ('move_client',self.move_action_name,'planning'),
                    ('execute_client',self.execute_trajectory_action_name,'controller'),
                    ('arm_trajectory_client',self.arm_controller_action_name,'controller'),
                    ('gripper_trajectory_client',self.gripper_action_name,'controller'),
                    ('cartesian_client',self.cartesian_service_name,'rpc'),
                    ('trajectory_clearance_client',self.grasp_candidate_clearance_service_name,'rpc'),
                    ('diagnostic_ik_client','/compute_ik','rpc'),('precheck_fk_client','/compute_fk','rpc'),
                    ('diagnostic_validity_client','/check_state_validity','rpc'),
                    ('payload_prediction_client','/evaluate_payload_prediction','rpc'),
                    ('arm_retime_client','/retime_arm_trajectory','rpc'),
                    ('stationary_alignment_client','/verify_stationary_alignment','rpc')):
                    setattr(self,name,ClientProxy(getattr(self,name),self,label,role))
                if self.authoritative_candidate_clearance_client is not None:
                    self.authoritative_candidate_clearance_client = ClientProxy(
                        self.authoritative_candidate_clearance_client,self,authoritative_clearance_endpoint,'rpc')
                if descent_active(self):
                    self.velocity_limited_descent_client = ClientProxy(
                        self.velocity_limited_descent_client,self,descent_service_name(self),'rpc')
                if self.enable_continuous_loaded_descent:
                    self.reverse_grasp_ik_client = ClientProxy(self.reverse_grasp_ik_client,self,QUALITY_SERVICE,'rpc')
                if self.enable_calibrated_suffix:
                    self.calibrated_suffix_client = ClientProxy(
                        self.calibrated_suffix_client,self,CALIBRATED_SUFFIX_SERVICE,'rpc')
                if self.enable_low_attitude_transfer:
                    self.low_attitude_transfer_client = ClientProxy(
                        self.low_attitude_transfer_client,self,LOW_ATTITUDE_SERVICE,'rpc')
                if self.enable_reachable_pre_place:
                    self.reachable_pre_place_client=ClientProxy(self.reachable_pre_place_client,self,REACHABLE_SERVICE,'rpc')
            if self.numeric_limits_policy!='none':
                if (self.computation_budget is None or self.allowed_planning_time!=5. or self.planning_attempts!=1
                        or self.ompl_velocity_scaling_factor!=.15 or self.payload_recovery_policy=='none'):
                    raise ValueError('numeric limits require controlled cumulative budget, one/5s/.15 arm planning and measured recovery')
            from .shared_numeric_limits import PREGRASP_PROBE_POLICY
            self.pregrasp_probe_policy=str(self.get_parameter('pregrasp_probe_policy').value)
            if self.pregrasp_probe_policy!='none' and not (
                    self.pregrasp_probe_policy==PREGRASP_PROBE_POLICY
                    and self.numeric_limits_policy!='none' and self.controlled_snapshot
                    and self.grasp_candidate_policy=='shared_palm_v1' and self.planning_pipeline_id=='ompl'
                    and self.enable_grasp_candidate_prevalidation and not self.enable_dynamic_replanning
                    and self.grasp_candidate_prevalidation_samples_per_yaw==1
                    and self.get_parameter('upright_grasp_policy').value=='none'
                    and self.get_parameter('endpoint_survey_policy').value=='none'
                    and self.get_parameter('enable_loaded_path_precheck').value is True):
                raise ValueError('pre-grasp probe requires controlled shared candidates and unchanged loaded-path checks')
            from .grasp_selection_bias import FIRST_COMPLETE
            if self.grasp_selection_policy==FIRST_COMPLETE and not (
                    self.pregrasp_probe_policy==PREGRASP_PROBE_POLICY
                    and self.open_reverse_branch_policy==OPEN_REVERSE_POLICY
                    and self.arm_action_deadline_policy!='none' and self.place_descent_stage_count==6
                    and self.get_parameter('enable_place_endpoint_precheck').value is True):
                raise ValueError('first-complete selection requires the guarded six-stage pre-grasp probe')
            if self.arm_action_deadline_policy!='none' and (self.numeric_limits_policy=='none'
                    or self.enable_dynamic_replanning or self.arm_timing_policy=='none'):
                raise ValueError('owned arm deadlines require numeric limits, ExecuteTrajectory and no dynamic replan')
            if self.command_clearance_policy!='none' and self.arm_action_deadline_policy=='none':
                raise ValueError('command clearance requires guarded owned arm execution')
            from .loaded_transfer_watch import (POLICY as TRANSFER_WATCH_POLICY,PoseReceipts,AcquiredPoseReceipts,
                                                ACQUISITION_CLOCK,ACQUISITION_TOPIC,clock_contract,gazebo_world_binding,
                                                validate_route as validate_transfer_watch_route)
            self.loaded_transfer_watch_policy=str(self.get_parameter('loaded_transfer_watch_policy').value)
            self.loaded_transfer_pose_clock=str(self.get_parameter('loaded_transfer_pose_clock').value)
            self.loaded_transfer_pose_world_binding=None
            if self.loaded_transfer_pose_clock==ACQUISITION_CLOCK:
                if (self.loaded_transfer_watch_policy!=TRANSFER_WATCH_POLICY or self.get_parameter('use_sim_time').value is not True
                        or self.start_scene_admission_policy!='shared_start_scene_admission_v1'):
                    raise ValueError('acquisition pose clock requires the Gazebo loaded transfer watch and start scene admission')
                self.loaded_transfer_pose_world_binding=gazebo_world_binding(self.get_parameter('loaded_transfer_pose_world_file').value)
            clock_contract(self.loaded_transfer_pose_clock,self.loaded_transfer_pose_world_binding)
            from .loaded_hold_probe import validate_policy as validate_hold_probe
            self.loaded_hold_probe_policy=validate_hold_probe(
                str(self.get_parameter('loaded_hold_probe_policy').value),self.loaded_transfer_watch_policy)
            self.carry_prefix_fixture=None
            self.carry_prefix_lift_branch_policy='none'
            self.carry_prefix_fixture_sha256=str(self.get_parameter('carry_prefix_fixture_sha256').value)
            carry_prefix_file=str(self.get_parameter('carry_prefix_fixture_file').value)
            if carry_prefix_file or self.carry_prefix_fixture_sha256:
                from .carry_prefix_admission import load_fixture
                if not carry_prefix_file or self.loaded_hold_probe_policy=='none':
                    raise ValueError('carry prefix fixture requires stationary hold and an explicit source')
                from .carry_prefix_lift_branch import POLICY as LIFT_BRANCH_POLICY
                if (self.open_reverse_branch_policy!=OPEN_REVERSE_POLICY
                        or not bool(self.get_parameter('enable_loaded_path_precheck').value)):
                    raise ValueError('carry prefix fixture requires bounded open reverse and nominal lift precheck')
                self.carry_prefix_fixture=load_fixture(carry_prefix_file,self.carry_prefix_fixture_sha256)
                from .grasp_selection_bias import fixed_candidate_id
                if (self.grasp_selection_policy not in FIXED_YAWS
                        or fixed_candidate_id(self.grasp_selection_policy)!=self.carry_prefix_fixture['candidate_id']):
                    raise ValueError('carry prefix fixture requires its matching fixed grasp selection')
                self.carry_prefix_lift_branch_policy=LIFT_BRANCH_POLICY
            self.enable_carry_prefix_join=bool(self.get_parameter('enable_carry_prefix_join').value)
            from .finger_contact_geometry import validate_profile as validate_fingers
            self.finger_contact_profile=validate_fingers(str(self.get_parameter('finger_contact_profile').value))
            self.enable_flat_transfer_duration_screen=bool(self.get_parameter('enable_flat_transfer_duration_screen').value)
            self.enable_flat_transfer_time_stretch=bool(self.get_parameter('enable_flat_transfer_time_stretch').value)
            self.enable_flat_transfer_spline_projection=bool(self.get_parameter('enable_flat_transfer_spline_projection').value)
            self.enable_projection_replan=bool(self.get_parameter('enable_projection_replan').value)
            self.enable_acceleration_repair=bool(self.get_parameter('enable_acceleration_repair').value)
            self.enable_first_pass_reference=bool(self.get_parameter('enable_first_pass_reference').value)
            self.select_projection_reference=bool(self.get_parameter('select_projection_reference').value)
            self.transfer_geometric_hint=None
            self.transfer_geometric_hint_sha256=str(self.get_parameter('transfer_geometric_hint_sha256').value)
            hint_file=str(self.get_parameter('transfer_geometric_hint_file').value)
            if hint_file or self.transfer_geometric_hint_sha256:
                from .loaded_transfer_hint import load
                if not hint_file or not self.enable_flat_transfer_duration_screen:
                    raise ValueError('transfer hint requires the guarded flat-pad duration experiment')
                self.transfer_geometric_hint=load(hint_file,self.transfer_geometric_hint_sha256)
            self.enable_geometric_hint_lift_screen=bool(self.get_parameter('enable_geometric_hint_lift_screen').value)
            self.fixed_grasp_planning_candidate_id=None
            if self.enable_geometric_hint_lift_screen:
                from .grasp_selection_bias import fixed_candidate_id
                from .carry_prefix_lift_branch import HINT_POLICY
                if (self.transfer_geometric_hint is None or self.carry_prefix_fixture is not None
                        or self.open_reverse_branch_policy!=OPEN_REVERSE_POLICY
                        or not bool(self.get_parameter('enable_loaded_path_precheck').value)
                        or self.grasp_selection_policy not in FIXED_YAWS
                        or fixed_candidate_id(self.grasp_selection_policy)!=self.transfer_geometric_hint['candidate_id']):
                    raise ValueError('geometric hint lift screen requires its fixed grasp and bounded nominal lift precheck')
                self.carry_prefix_lift_branch_policy=HINT_POLICY
                if self.upright_grasp_policy!='none':
                    self.fixed_grasp_planning_candidate_id=self.transfer_geometric_hint['candidate_id']
            if self.enable_velocity_limited_descent and (
                    not self.enable_geometric_hint_lift_screen or not self.enable_flat_transfer_duration_screen
                    or self.loaded_reverse_branch_policy=='none' or self.computation_budget is None
                    or not self.execute_trajectories or self.visualize_only_execution
                    or self.get_parameter('use_sim_time').value is not True or self.place_descent_stage_count!=6
                    or not self.enable_tactile_grasp_supervision or not self.return_home_after_success):
                raise ValueError('velocity-limited descent requires guarded six-stage Gazebo pick, tactile release and home')
            if self.enable_continuous_loaded_descent and (
                    self.enable_velocity_limited_descent or self.loaded_reverse_branch_policy!='none'
                    or self.grasp_selection_policy!=FIRST_COMPLETE or self.computation_budget is None
                    or self.command_clearance_policy=='none'
                    or self.place_descent_max_trajectory_duration_s!=15.
                    or self.place_descent_max_joint_path_length_rad!=.5
                    or self.payload_contact_policy=='legacy' or not self.execute_trajectories
                    or self.visualize_only_execution or self.place_descent_backend!='cartesian'
                    or self.get_parameter('use_sim_time').value is not True or self.place_descent_stage_count!=6
                    or not self.enable_tactile_grasp_supervision or not self.return_home_after_success):
                raise ValueError('continuous loaded descent requires guarded first-complete six-stage Gazebo pick')
            if self.enable_transfer_duration_guard and (not self.enable_continuous_loaded_descent
                    or self.place_transfer_max_joint_path_length!=4.5
                    or self.arm_action_deadline_policy=='none' or self.command_clearance_policy=='none'):
                raise ValueError('transfer duration guard requires the continuous loaded path and original bounds')
            if self.enable_tilted_grasp_standoff and (not self.enable_continuous_loaded_descent
                    or self.grasp_candidate_policy != SHARED_GRASP_POLICY
                    or self.task_geometry_policy != NOMINAL_GEOMETRY_POLICY
                    or self.owned_attachment_calibration_policy != 'python_owned_attachment_pose_calibration_v2'):
                raise ValueError('tilted grasp standoff requires controlled shared geometry and continuous loaded descent')
            if self.enable_neutral_pre_place and (not self.enable_tilted_grasp_standoff
                    or not self.enable_transfer_duration_guard or not self.use_cartesian_pre_place_transfer):
                raise ValueError('neutral pre-place requires guarded tilted-standoff diagnostics')
            if self.enable_lazy_pregrasp and not self.enable_neutral_pre_place:
                raise ValueError('ordered lazy pre-grasp requires guarded neutral pre-place diagnostics')
            if self.enable_calibrated_suffix and (not self.enable_lazy_pregrasp or not self.use_ompl_for_place
                    or self.direct_place_diagnostic):
                raise ValueError('calibrated suffix requires the guarded ordered neutral placement route')
            if self.enable_low_attitude_transfer and (not self.enable_calibrated_suffix
                    or self.finger_contact_profile!='flat_pad_v1' or self.post_lift_refresh_policy!=POST_LIFT_POLICY
                    or self.constrain_loaded_transfer_orientation):
                raise ValueError('low-attitude transfer requires calibrated flat-pad execution and one refresh')
            if self.enable_flat_transfer_spline_projection:
                if (self.enable_flat_transfer_time_stretch
                        or not (self.enable_velocity_limited_descent or self.enable_calibrated_suffix)
                        or self.computation_budget is None):
                    raise ValueError('spline projection requires guarded measured Gazebo pick without uniform stretch')
            calibrated_stretch=self.enable_flat_transfer_time_stretch and (
                self.enable_calibrated_suffix or not self.enable_flat_transfer_duration_screen)
            if calibrated_stretch or self.enable_flat_transfer_spline_projection and self.enable_calibrated_suffix:
                from .loaded_transfer_duration import validate_calibrated_stretch_scope
                validate_calibrated_stretch_scope(calibrated=self.enable_calibrated_suffix,
                    low_attitude=self.enable_low_attitude_transfer,watch=self.loaded_transfer_watch_policy,
                    clock=self.loaded_transfer_pose_clock,clearance=self.command_clearance_policy,
                    fixed_prefix=bool(self.get_parameter('grip_compare_prefix_json').value),
                    legacy_duration_screen=self.enable_flat_transfer_duration_screen)
            if self.enable_flat_transfer_spline_projection or calibrated_stretch:
                from panda_manipulation_cpp.srv import RetimeArmTrajectory
                from .transfer_spline_guard import SERVICE as SPLINE_SERVICE
                self.transfer_spline_guard_client=ClientProxy(
                    self.create_client(RetimeArmTrajectory,SPLINE_SERVICE),self,SPLINE_SERVICE,'rpc')
            self.calibrated_bridge_fixture=None
            bridge_json=str(self.get_parameter('calibrated_bridge_fixture_json').value)
            if bridge_json:
                from .calibrated_bridge_probe import load
                if not (self.enable_calibrated_suffix and self.enable_low_attitude_transfer
                        and self.enable_flat_transfer_spline_projection and self.plan_once
                        and self.execute_trajectories and not self.visualize_only_execution and self.controlled_snapshot
                        and self.get_parameter('use_sim_time').value is True):
                    raise ValueError('calibrated bridge requires the guarded, controlled Gazebo projection route')
                self.calibrated_bridge_fixture=load(json.loads(bridge_json))
            if self.enable_flat_transfer_duration_screen and (
                    self.finger_contact_profile!='flat_pad_v1' or not self.constrain_loaded_transfer_orientation
                    or self.command_clearance_policy!='phase_world_clearance_v1' or self.carry_prefix_fixture is not None):
                raise ValueError('duration screen requires flat-pad constrained carry without a frozen path')
            from .finger_contact_geometry import require_experiment
            require_experiment(self.finger_contact_profile, frozen_path=self.carry_prefix_fixture is not None,
                controlled=self.controlled_snapshot is not None,
                stamped_hold=(self.fixed_pad_diagnostic or self.loaded_hold_probe_policy!='none'
                              and self.loaded_transfer_pose_clock==ACQUISITION_CLOCK),
                calibrated_refresh=self.enable_calibrated_suffix and self.post_lift_refresh_policy==POST_LIFT_POLICY,
                owned_stop=bool(self.stop_pad_urdf_sha256))
            if self.enable_carry_prefix_join and self.carry_prefix_fixture is None:
                raise ValueError('watched prefix join requires a frozen admission fixture')
            from .carry_prefix_execution import ACTION as FROZEN_CONTROLLER, validate_role
            self.carry_prefix_execution_role=validate_role(str(self.get_parameter('carry_prefix_execution_role').value),
                self.carry_prefix_fixture,self.enable_carry_prefix_join)
            if self.carry_prefix_execution_role!='none' and (
                    self.get_parameter('use_sim_time').value is not True or self.arm_controller_action_name!=FROZEN_CONTROLLER
                    or self.arm_motion_cancel_probe or self.controlled_snapshot is None or self.enable_dynamic_replanning):
                raise ValueError('frozen carry execution requires controlled Gazebo and the dedicated Panda arm controller')
            from .loaded_start_alignment import validate_policy as validate_start_alignment
            self.loaded_start_alignment_policy=validate_start_alignment(
                str(self.get_parameter('loaded_start_alignment_policy').value),
                tilt_profile=self.loaded_transfer_tilt_profile,watch_policy=self.loaded_transfer_watch_policy)
            self.loaded_transfer_pose_receipts=None
            self.loaded_transfer_preflight_events=[]
            if self.loaded_transfer_watch_policy!='none':
                if (self.loaded_transfer_watch_policy!=TRANSFER_WATCH_POLICY
                        or self.owned_attachment_calibration_policy!='python_owned_attachment_pose_calibration_v2'
                        or self.arm_action_deadline_policy=='none'
                        or self.command_clearance_policy=='none' or not self.execute_trajectories
                        or self.visualize_only_execution or not self.get_parameter('use_sim_time').value):
                    raise ValueError('loaded transfer watch requires guarded simulated private loaded execution')
                validate_transfer_watch_route(reverse=self.loaded_reverse_branch_policy,
                    calibrated=self.enable_calibrated_suffix,refresh=self.post_lift_refresh_policy,
                    clock=self.loaded_transfer_pose_clock,fixed_prefix=bool(self.get_parameter('grip_compare_prefix_json').value))
                self.loaded_transfer_now=time.monotonic
                if self.loaded_transfer_pose_clock==ACQUISITION_CLOCK:
                    self.loaded_transfer_pose_receipts=AcquiredPoseReceipts(self.loaded_transfer_pose_world_binding)
                    self.create_subscription(TransformStamped,ACQUISITION_TOPIC,self.on_acquired_target_pose,qos_profile_sensor_data)
                else:
                    self.loaded_transfer_pose_receipts=PoseReceipts()
            self.hand_effort_runtime=None
            if self.gripper_execution_policy==HAND_EFFORT_EXECUTION:
                if (self.payload_contact_policy=='legacy' or self.computation_budget is None
                        or self.numeric_limits_policy=='none' or self.shared_hand_cancel_probe
                        or self.arm_action_deadline_policy=='none' or not self.plan_once):
                    raise ValueError('hand effort execution requires isolated guarded one-shot shared physical execution')
                from .hand_effort_runtime import TaskEffortRuntime
                defer_gc=self.get_parameter('defer_close_hold_gc').value
                if defer_gc and not (self.home_scene_ack_enabled and self.get_parameter('hand_executor_witness').value):
                    raise ValueError('closed-hold GC deferral requires the guarded Home executor witness')
                self.hand_effort_runtime=TaskEffortRuntime(self,release_waveform=self.hand_release_waveform,
                                                         defer_close_gc=defer_gc)
            from .endpoint_survey import POLICY as SURVEY_POLICY,WRIST_POLICY,CONSISTENT_POLICY,CONTACT_POLICY,contract as survey_contract,admission_errors as survey_admission
            self.endpoint_survey_policy=str(self.get_parameter('endpoint_survey_policy').value)
            self.upright_ik_prior=None
            self.grip_compare_ik_prior=None
            self.grip_compare_prefix=None
            prior_json=str(self.get_parameter('upright_ik_prior_json').value)
            if prior_json:
                from .grasp_ik_prior import REQUIRED as PRIOR_REQUIRED,admission_errors as prior_admission,validate as validate_prior
                from ament_index_python.packages import get_package_share_directory
                from hashlib import sha256
                from pathlib import Path
                errors=prior_admission({key:getattr(self,key,None) for key in list(PRIOR_REQUIRED)+['upright_grasp_policy']})
                if errors or not self.plan_once or self.computation_budget is None or not self.controlled_snapshot:
                    raise ValueError('IK prior requires guarded controlled one-shot execution: '+'; '.join(errors))
                model=Path(get_package_share_directory('panda_manipulation'))/'urdf/panda_balanced.urdf.xacro'
                self.upright_ik_prior=validate_prior(json.loads(prior_json),model_sha256=sha256(model.read_bytes()).hexdigest())
            grip_prior=str(self.get_parameter('grip_compare_ik_prior_json').value)
            if grip_prior:
                from ament_index_python.packages import get_package_share_directory
                from .grip_compare_prior import model_identity,validate
                if (not self.enable_low_attitude_transfer or not self.controlled_snapshot or not self.plan_once
                        or self.reset_to_home_before_execute or self.upright_ik_prior is not None):
                    raise ValueError('grip comparison seed requires a controlled one-shot low-attitude task')
                self.grip_compare_ik_prior=validate(json.loads(grip_prior),
                    model=model_identity(get_package_share_directory('panda_manipulation')),
                    world=self.controlled_snapshot['body']['world_sha256'])
            prefix_json=str(self.get_parameter('grip_compare_prefix_json').value)
            if prefix_json:
                from .grip_compare_prefix import validate
                self.grip_compare_prefix=validate(json.loads(prefix_json),self.grip_compare_ik_prior)
            self.grip_compare_seed_only=bool(self.get_parameter('grip_compare_seed_only').value)
            self.grip_compare_candidate_admission=None
            if self.grip_compare_seed_only and (not self.enable_lazy_pregrasp
                    or self.grip_compare_prefix is None or self.grasp_candidate_prevalidation_samples_per_yaw!=1):
                raise ValueError('fixed seed requires ordered comparison with one probe per candidate')
            self.enable_scene_ranked_pregrasp=bool(self.get_parameter('enable_scene_ranked_pregrasp').value)
            special_projection=(self.enable_projection_replan,self.enable_acceleration_repair,self.enable_first_pass_reference,self.select_projection_reference)
            if sum(special_projection)>1:
                raise ValueError('choose one projection recovery policy')
            if any(special_projection) and not (self.enable_flat_transfer_spline_projection
                    and self.enable_calibrated_suffix and self.enable_low_attitude_transfer and self.plan_once
                    and self.enable_scene_ranked_pregrasp and self.controlled_snapshot
                    and self.loaded_transfer_watch_policy=='owned_loaded_transfer_watch_v1'
                    and self.loaded_transfer_pose_clock=='acquisition' and self.calibrated_bridge_fixture is None
                    and self.grip_compare_prefix is None and self.grip_compare_ik_prior is None):
                raise ValueError('projection retry requires the watched unseeded calibrated candidate')
            self.scene_pregrasp_ranking=None
            if self.center_pad_case not in ('none','original','centered') or self.center_pad_case!='none' and not (
                    self.select_projection_reference and self.controlled_snapshot
                    and self.controlled_snapshot['body'].get('acquisition_binding',{}).get('scene_id')=='obstacle.center_tall_barrier.01'
                    and self.enable_tilted_grasp_standoff
                    and self.enable_scene_ranked_pregrasp and self.finger_contact_profile=='flat_pad_v1'):
                raise ValueError('center pad comparison requires the guarded selector and flat pads')
            self.stopped_prefix_fixture=None;self.stopped_prefix_sha256=None;self.stopped_prefix_seeded=False
            self.stopped_prefix_tight_connection=False
            stopped_spec=self.get_parameter('stopped_prefix_spec_json').value
            if stopped_spec:
                from .stopped_prefix_probe import load as load_stopped
                if self.center_pad_case!='centered' or not self.get_parameter('use_sim_time').value:
                    raise ValueError('stopped prefix is restricted to the centered Gazebo diagnostic')
                opts=json.loads(stopped_spec)
                self.stopped_prefix_fixture=load_stopped(opts['path'],opts['sha256'])
                self.stopped_prefix_sha256=opts['sha256']
                self.stopped_prefix_seeded=opts.get('seeded') is True
                self.stopped_prefix_tight_connection=opts.get('tight_connection') is True
                if self.stopped_prefix_tight_connection and not self.stopped_prefix_seeded:
                    raise ValueError('stopped prefix tight target requires seeded admission')
            if self.enable_scene_ranked_pregrasp and (not self.enable_lazy_pregrasp or not self.plan_once
                    or not self.controlled_snapshot or self.grip_compare_ik_prior is not None
                    or self.upright_ik_prior is not None or self.grasp_candidate_prevalidation_samples_per_yaw!=1):
                raise ValueError('scene-ranked pre-grasp requires a prior-free guarded one-shot task')
            if self.endpoint_survey_policy not in ('none',SURVEY_POLICY,WRIST_POLICY,CONSISTENT_POLICY,CONTACT_POLICY):raise ValueError('unknown endpoint survey policy')
            self.endpoint_survey_spec=survey_contract(self.endpoint_survey_policy) if self.endpoint_survey_policy!='none' else None
            self.endpoint_survey_session=None;self.endpoint_survey_inventory=None;self.endpoint_survey_screen=[]
            self.endpoint_survey_initial_joint_state=None;self.endpoint_survey_dimensions=None
            self.endpoint_survey_reports=[];self.endpoint_survey_completed=False;self.endpoint_survey_action_block_events=[]
            if self.endpoint_survey_policy!='none':
                from .endpoint_survey import REQUIRED as SURVEY_REQUIRED
                errors=survey_admission({key:getattr(self,key,None) for key in SURVEY_REQUIRED})
                if errors or self.computation_budget is None:
                    raise ValueError('read-only endpoint survey requires guarded shared configuration: '+'; '.join(errors))
            from .wrist_seed import initialize as initialize_wrist_seed
            initialize_wrist_seed(self)
            if self.arm_motion_cancel_probe and (self.arm_action_deadline_policy=='none' or self.shared_hand_cancel_probe
                    or self.computation_budget_fault_profile!='none'):
                raise ValueError('arm motion probe requires owned arm deadlines and no other cancellation/budget fault')
            if self.computation_budget_fault_profile!='none':
                from .computation_budget_fault import PROFILE
                if self.computation_budget_fault_profile!=PROFILE or self.computation_budget is None:
                    raise ValueError('pre-command delay fault requires shared computation budget')
                self.computation_budget_checkpoint_publisher=self.create_publisher(String,'/computation_budget_checkpoint',
                    QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            if not self.use_local_controlled_candidates:
                self.create_subscription(String, "/grasp_candidates", self.on_grasp_candidates, 10)
            if self.controlled_snapshot:
                self.create_subscription(PoseStamped,'/detected_object_pose',self.on_controlled_live_pose,10)
            self.create_subscription(JointState, "/joint_states", self.on_joint_state, 10)
            self.create_subscription(
                String,
                "/trajectory_quality_metrics",
                self.on_cpp_trajectory_metrics,
                10,
            )
            if self.enable_dynamic_replanning:
                from .arm_stop_clock import subscribe_clock
                self.dynamic_clock = Clock(clock_type=ClockType.STEADY_TIME)
                self.dynamic_clock_subscription = subscribe_clock(self, self.on_dynamic_clock)
                self.create_subscription(
                    String,
                    self.dynamic_replan_request_topic,
                    self.on_dynamic_replan_request,
                    10,
                )

            self.has_started = False
            self.active = False
            self.candidate: Optional[Dict[str, object]] = None
            self.base_candidate: Optional[Dict[str, object]] = None
            self.steps: List[Dict[str, object]] = []
            self.cartesian_trajectory_metrics: List[Dict[str, object]] = []
            self.current_start_state: Optional[RobotState] = None
            self.virtual_gripper_checks = []
            self.virtual_gripper_generation = 0
            self.latest_joint_state: Optional[JointState] = None
            self.pending_candidate: Optional[Dict[str, object]] = None
            self.waiting_for_joint_state = False
            self.joint_state_wait_started_ns: Optional[int] = None
            self.joint_state_wait_timer = None
            self.last_execution_start_check = ""
            self.pre_grasp_fallback_used = False
            self.home_diagnostic_used = False
            self.approach_recovery_used = False
            self.approach_recovery_attempt_count = 0
            self.active_approach_recovery_ratio: Optional[float] = None
            self.pre_grasp_alignment_recovery_used = False
            self.pre_grasp_alignment_prefix_attempt_count = 0
            self.contact_prefix_attempt_counts: Dict[str, int] = {}
            self.cartesian_retry_used: Dict[str, bool] = {}
            self.cartesian_timing_retry_counts: Dict[str, int] = {}
            self.cartesian_start_state_replan_counts: Dict[str, int] = {}
            self.ompl_invalid_plan_retry_counts: Dict[str, int] = {}
            self.recovery_ompl_retry_counts: Dict[str, int] = {}
            self.equivalent_grasp_attempt_count = 0
            self.active_grasp_yaw_offset_deg = 0.0
            self.payload_place_compensation_applied = False
            self.payload_place_compensation_m = 0.0
            self.payload_grasp_calibration_delta_m = 0.0
            self.place_descent_object_in_hand_pose = None
            self.owned_attachment_calibration_reference = None
            self.payload_settling_events = []
            self.place_descent_payload_reanchor_delta_m = 0.0
            self.outside_upright_checks=[]
            self.outside_live_rows=[];self.outside_live_events=[];self.outside_pending={};self.outside_handoffs=[]
            self.place_feedback_retry_count = 0
            self.place_feedback_error_m = None
            self.place_feedback_previous_error_m = None
            self.place_feedback_improvement_m = None
            self.place_descent_reference_target_pose = None
            self.place_descent_horizontal_motion_m = None
            self.place_descent_vertical_motion_m = None
            self.place_descent_motion_m = None
            self.place_descent_diagnostic_recorded = False
            self.place_descent_stage_index = 0
            self.place_descent_stage_pose_keys = []
            self.pre_place_transfer_stage_index = 0
            self.pre_place_transfer_stage_pose_keys = []
            self.place_descent_stage_reference_target_pose = None
            self.place_descent_stage_reference_hand_pose = None
            self.place_descent_stage_diagnostics = []
            self.rejected_execution_descent_diagnostics = []
            self.place_descent_start_wait_count = 0
            self.place_descent_start_alignment_retry_count = 0
            self.stop_servo_descent_output()
            self.latest_servo_status_code = None
            self.latest_servo_status_message = ""
            self.servo_status_history = []
            self.servo_watchdog_check_count = 0
            self.servo_collision_deceleration_seen_in_stage = False
            self.servo_cartesian_fallback_used = False
            self.servo_cartesian_fallback_count = 0
            self.servo_fault_injection_triggered = False
            self.servo_fault_injection_observed_stage = None
            self.servo_fault_injection_expected_ns = None
            self.servo_fault_stop_command_ns = None
            self.servo_watchdog_stop_latency_s = None
            self.servo_watchdog_abort_stop_command_ns = None
            self.servo_watchdog_abort_stop_monotonic_ns = None
            self.servo_watchdog_abort_stage = None
            self.servo_watchdog_abort_reason = None
            self.equivalent_grasp_recovery_yaw_offsets_deg = list(
                self.equivalent_grasp_yaw_offsets_deg
            )
            self.grasp_candidate_prevalidation_results: List[Dict[str, object]] = []
            self.grasp_candidate_prevalidation_candidates: List[
                Tuple[float, Dict[str, object]]
            ] = []
            self.grasp_candidate_prevalidation_index = 0
            self.grasp_candidate_prevalidation_start_state: Optional[RobotState] = None
            self.grasp_candidate_cartesian_prevalidation: List[
                Tuple[float, Dict[str, object], Dict[str, object], RobotState]
            ] = []
            self.grasp_candidate_cartesian_prevalidation_index = 0
            self.grasp_candidate_prevalidation_timer = None
            self.grasp_candidate_prevalidation_next_callback = None
            self.grasp_candidate_prevalidation_round = 0
            self.grasp_candidate_prevalidation_history: List[
                Dict[str, object]
            ] = []
            self.prevalidated_pre_grasp_trajectory = None
            self.prevalidated_pre_grasp_start_state = None
            self.prevalidated_pre_grasp_metrics: Optional[Dict[str, object]] = None
            self.selected_grasp_candidate_metrics: Optional[Dict[str, object]] = None
            self.retreat_ompl_fallback_used = False
            self.direct_path_fraction: Optional[float] = None
            self.direct_path_unchecked_fraction: Optional[float] = None
            self.direct_path_blocked: Optional[bool] = None
            self.ompl_metrics: List[Dict[str, object]] = []
            self.active_execute_goal_handle = None
            self.active_execution_step: Optional[str] = None
            self.dynamic_execution = None
            self.dynamic_controller_readiness = None
            self.dynamic_replan_count = 0
            self.dynamic_replan_events: List[Dict[str, object]] = []
            self.payload_transfer_execution_replan_count = 0
            self.payload_transfer_execution_replan_timer = None
            self.cartesian_execution_replan_counts: Dict[str, int] = {}
            self.cartesian_execution_replan_timer = None
            self.pre_place_transfer_ompl_fallback_used = False

            self.local_candidate_timer = None
            if self.use_local_controlled_candidates:
                self.local_candidate_wait_since = time.monotonic()
                self.local_candidate_wait_reported = False
                self.local_candidate_timer = self.create_timer(
                    0.5, self.on_local_controlled_candidate_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
                self.get_logger().info("Pick plan pipeline waiting for guarded /detected_object_pose.")
            else:
                self.get_logger().info("Pick plan pipeline waiting for /grasp_candidates.")

        def on_joint_state(self, message: JointState) -> None:
            self.latest_joint_state = message
            received_ns = time.monotonic_ns()
            self.latest_joint_state_received_monotonic_s = received_ns / 1e9
            execution = getattr(self, 'dynamic_execution', None)
            if execution is not None and execution.current():
                execution.stop.on_joint(message, received_ns / 1e9)
            if self.enable_held_dispatch:
                self.held_dispatch_inputs.joint(message,received_ns)
            if self.waiting_for_joint_state and self.pending_candidate is not None:
                candidate = self.pending_candidate
                self.pending_candidate = None
                self.waiting_for_joint_state = False
                self.joint_state_wait_started_ns = None
                self.stop_joint_state_wait_timer()
                self.start_pipeline(candidate)

        def on_cpp_trajectory_metrics(self, message: String) -> None:
            try:
                payload = json.loads(message.data)
                if not isinstance(payload, dict):
                    raise ValueError("candidate payload must be an object")
            except (TypeError, ValueError):
                return
            if not isinstance(payload, dict) or payload.get("schema_version") != 1:
                return
            self.cpp_trajectory_metrics_history.append(payload)
            self.cpp_trajectory_metrics_history = self.cpp_trajectory_metrics_history[-100:]

        def on_controlled_live_pose(self, message: PoseStamped) -> None:
            self.controlled_live_message=message
            self.controlled_live_received=time.monotonic()

        def on_local_controlled_candidate_tick(self) -> None:
            if (self.plan_once and self.has_started) or self.active or self.waiting_for_joint_state:
                return
            now = time.monotonic()
            try:
                if self.controlled_live_message is None or self.controlled_live_received is None:
                    raise ValueError("no /detected_object_pose message")
                payload = controlled_shared_payload(
                    self.controlled_live_message, self.get_clock().now().nanoseconds*1e-9,
                    now-self.controlled_live_received, self.controlled_snapshot,
                    self.local_candidate_place, self.task_geometry_policy,
                )
            except ValueError as error:
                if not self.local_candidate_wait_reported and now-self.local_candidate_wait_since >= 12.:
                    self.get_logger().warning("Controlled candidate startup still waiting: " + str(error))
                    self.local_candidate_wait_reported = True
                return
            self.accept_grasp_candidate_payload(payload, readiness_timeout_s=0.)

        def on_grasp_candidates(self, message: String) -> None:
            if self.plan_once and self.has_started:
                return
            if self.active:
                return

            try:
                payload = json.loads(message.data)
            except (ValueError, TypeError) as error:
                self.publish_result("FAILED", "grasp candidate input: " + str(error))
                return
            self.accept_grasp_candidate_payload(payload, readiness_timeout_s=1.)

        def accept_grasp_candidate_payload(self, payload, *, readiness_timeout_s: float) -> None:
            try:
                if not isinstance(payload, dict):
                    raise ValueError("candidate payload must be an object")
                if getattr(self,'controlled_snapshot',None):
                    if payload.get('controlled_target_snapshot')!=self.controlled_snapshot:
                        raise ValueError('controlled snapshot generator/pipeline identity mismatch')
                    self.controlled_live_guard=deepcopy(payload['controlled_live_guard'])
                elif 'controlled_target_snapshot' in payload:
                    raise ValueError('controlled snapshot requires explicit pipeline input policy')
                if getattr(self, "grasp_candidate_policy", "legacy") == SHARED_GRASP_POLICY:
                    self.shared_grasp_candidates = validate_shared_payload(payload)
                    self.shared_grasp_contract = deepcopy(payload["shared_grasp_contract"])
                    if self.shared_grasp_contract.get('task_geometry_policy', 'legacy') != self.task_geometry_policy:
                        raise ValueError('candidate/pipeline nominal geometry policy differs')
                    if getattr(self,'enable_tilted_grasp_standoff',False):
                        from .grasp_standoff import adjust
                        self.shared_grasp_candidates = adjust(self.shared_grasp_candidates,pad_case=getattr(self,'center_pad_case','none'))
                elif "shared_grasp_contract" in payload:
                    raise ValueError("shared candidates require explicit pipeline policy")
            except (ValueError, TypeError, KeyError) as error:
                self.publish_result("FAILED", "grasp candidate input: " + str(error))
                return
            candidate = selected_candidate(payload)
            if candidate is None:
                self.publish_result("FAILED", "no selected candidate")
                return

            if not self.move_client.wait_for_server(timeout_sec=readiness_timeout_s):
                self.publish_result("WAITING", f"MoveGroup action {self.move_action_name} is not available")
                return
            if not self.cartesian_client.wait_for_service(timeout_sec=readiness_timeout_s):
                self.publish_result("WAITING", f"Cartesian service {self.cartesian_service_name} is not available")
                return
            candidate_clearance_client = (
                self.authoritative_candidate_clearance_client
                if getattr(self, 'qualified_python_success_path', None) is not None
                else self.trajectory_clearance_client
            )
            if (
                self.enable_grasp_candidate_prevalidation
                and self.enable_grasp_candidate_clearance_scoring
                and (candidate_clearance_client is None
                     or not candidate_clearance_client.wait_for_service(timeout_sec=readiness_timeout_s))
            ):
                self.publish_result(
                    "WAITING",
                    "authoritative candidate clearance service is not available"
                    if getattr(self, 'qualified_python_success_path', None) is not None
                    else f"trajectory clearance service {self.grasp_candidate_clearance_service_name} is not available",
                )
                return
            if self.execute_trajectories and not self.execute_client.wait_for_server(timeout_sec=readiness_timeout_s):
                self.publish_result(
                    "WAITING",
                    f"ExecuteTrajectory action {self.execute_trajectory_action_name} is not available",
                )
                return
            if (
                self.execute_trajectories
                and not self.visualize_only_execution
                and not self.arm_trajectory_client.wait_for_server(timeout_sec=readiness_timeout_s)
            ):
                self.publish_result(
                    "WAITING",
                    f"arm controller action {self.arm_controller_action_name} is not available",
                )
                return
            if (
                self.execute_gripper
                and self.execute_trajectories
                and self.gripper_execution_backend == "follow_joint_trajectory"
                and not self.gripper_trajectory_client.wait_for_server(timeout_sec=readiness_timeout_s)
            ):
                self.publish_result(
                    "WAITING",
                    f"gripper action {self.gripper_action_name} is not available",
                )
                return

            if self.requires_joint_state_before_start() and self.latest_joint_state is None:
                self.pending_candidate = candidate
                self.waiting_for_joint_state = True
                self.joint_state_wait_started_ns = self.get_clock().now().nanoseconds
                self.get_logger().info("Waiting for /joint_states before execution planning.")
                if self.joint_state_wait_timer is None:
                    self.joint_state_wait_timer = self.create_timer(0.2, self.check_joint_state_wait_timeout)
                return

            self.start_pipeline(candidate)

        def start_pipeline(self, candidate: Dict[str, object]) -> None:
            operation=getattr(self,'arm_action_operation',None)
            if operation is not None and (not operation.finished or operation.record['outcome']!='SUCCESS'):
                return
            if (getattr(self, 'shared_hand_cancel_inflight', 0)
                    or getattr(self, 'shared_hand_stop_unconfirmed', False)):
                return
            if self.plan_once and self.has_started:
                return
            if self.active:
                return

            self.has_started = True
            self.active = True
            local_timer = getattr(self, 'local_candidate_timer', None)
            if self.plan_once and local_timer is not None:
                local_timer.cancel()
                self.local_candidate_timer = None
            self.base_candidate = deepcopy(candidate)
            self.base_candidate["cube_symmetric_placement"] = bool(
                self.get_parameter("cube_symmetric_placement").value
            )
            pitch = float(self.get_parameter("grasp_pitch_offset_deg").value)
            if pitch:
                self.base_candidate = tilted_grasp_candidate(self.base_candidate, pitch)
                self.get_logger().info(f"Experimental closing-axis grasp pitch: {pitch:.1f}deg")
            self.candidate = deepcopy(self.base_candidate)
            self.steps = []
            self.pre_place_goal_requests = []
            self.direct_place_goal_requests = []
            self.placement_fallback_checks = []
            self.grasp_selection_audit = None
            self.first_complete_suffix_stop = None
            self.gripper_command_history = []
            self.payload_recovery_attempts = []
            self.recovery_preclose_approach_checks = []
            self.payload_recovery_motion_results = []
            self.payload_probe_observations = []
            self.cartesian_trajectory_metrics = []
            self.gripper_execution_results = []
            self.shared_hand_cancellations = []
            self.shared_hand_cancel_probe_used = False
            self.shared_hand_cancel_probe_observation = None
            self.cpp_trajectory_metrics_history = []
            self.pre_grasp_fallback_used = False
            self.home_diagnostic_used = False
            self.approach_recovery_used = False
            self.approach_recovery_attempt_count = 0
            self.active_approach_recovery_ratio = None
            self.pre_grasp_alignment_recovery_used = False
            self.pre_grasp_alignment_prefix_attempt_count = 0
            self.contact_prefix_attempt_counts = {}
            self.cartesian_retry_used = {}
            self.cartesian_timing_retry_counts = {}
            self.cartesian_start_state_replan_counts = {}
            self.ompl_invalid_plan_retry_counts = {}
            self.recovery_ompl_retry_counts = {}
            self.equivalent_grasp_attempt_count = 0
            self.active_grasp_yaw_offset_deg = 0.0
            self.equivalent_grasp_recovery_yaw_offsets_deg = list(
                self.equivalent_grasp_yaw_offsets_deg
            )
            self.grasp_candidate_prevalidation_results = []
            self.grasp_candidate_prevalidation_candidates = []
            self.grasp_candidate_prevalidation_index = 0
            self.grasp_candidate_prevalidation_start_state = None
            self.grasp_candidate_cartesian_prevalidation = []
            self.grasp_candidate_cartesian_prevalidation_index = 0
            if self.grasp_candidate_prevalidation_timer is not None:
                self.grasp_candidate_prevalidation_timer.cancel()
                self.grasp_candidate_prevalidation_timer = None
            self.grasp_candidate_prevalidation_next_callback = None
            self.grasp_candidate_prevalidation_round = 0
            self.grasp_candidate_prevalidation_history = []
            self.prevalidated_pre_grasp_trajectory = None
            self.prevalidated_pre_grasp_start_state = None
            self.prevalidated_pre_grasp_metrics = None
            self.selected_grasp_candidate_metrics = None
            self.retreat_ompl_fallback_used = False
            self.direct_path_fraction = None
            self.direct_path_unchecked_fraction = None
            self.direct_path_blocked = None
            self.ompl_metrics = []
            self.active_execute_goal_handle = None
            self.active_execution_step = None
            if self.dynamic_execution is not None:
                self.dynamic_execution.retire()
            self.dynamic_controller_readiness = None
            self.dynamic_replan_count = 0
            self.dynamic_replan_events = []
            self.payload_transfer_execution_replan_count = 0
            self.pre_place_transfer_ompl_fallback_used = False
            if self.payload_transfer_execution_replan_timer is not None:
                self.payload_transfer_execution_replan_timer.cancel()
                self.payload_transfer_execution_replan_timer = None
            self.cartesian_execution_replan_counts = {}
            if self.cartesian_execution_replan_timer is not None:
                self.cartesian_execution_replan_timer.cancel()
                self.cartesian_execution_replan_timer = None
            self.gripper_free_motion_retry_count = 0
            self.gripper_goal_rejection_retry_count = 0
            self.gripper_goal_rejection_retry_total = 0
            if self.gripper_goal_rejection_retry_timer is not None:
                self.gripper_goal_rejection_retry_timer.cancel()
                self.gripper_goal_rejection_retry_timer = None
            self.gripper_close_in_place_retry_count = 0
            self.gripper_close_in_place_retry_total = 0
            self.pending_finger_center_correction = (0.0, 0.0, 0.0)
            self.pre_place_candidate_attempt_count = 0
            self.pre_place_joint_target_positions = []
            self.pre_place_joint_replay_max_plan_delta_rad = None
            self.prevalidated_place_descent_trajectory = None
            self.prevalidated_place_descent_start_state = None
            self.direct_place_candidate_attempt_count = 0
            self.return_home_retry_count = 0
            self.last_execution_start_check = ""
            self.current_start_state = self.fixed_home_state() if self.use_fixed_home_start else None
            self.virtual_gripper_generation += 1
            self.virtual_gripper_checks = []
            self.publish_active_candidate()
            self.planning_scene_readiness_trace = None
            if self.fixed_pad_diagnostic and self.start_scene_admission_client is not None:
                from .scene_readiness_trace import SceneReadinessTrace

                self.planning_scene_readiness_trace = SceneReadinessTrace(self.planning_scene_ready_timeout_s)
            self.planning_scene_ready_started_monotonic = time.monotonic()
            self.wait_for_planning_scene_ready()

        def planning_scene_ready_remaining_s(self) -> float:
            started = self.planning_scene_ready_started_monotonic
            elapsed = time.monotonic() - started if started is not None else 0.0
            return self.planning_scene_ready_timeout_s - elapsed

        @staticmethod
        def start_scene_discovery_wait_reason(admission, remaining: float, phase: str) -> str | None:
            if admission is None:
                return None
            if remaining <= 0.0:
                return f"shared start scene admission deadline expired ({phase})"
            if not admission.service_is_ready():
                return f"shared start scene admission not discovered ({phase})"
            return None

        def wait_for_planning_scene_ready(self) -> None:
            if self.planning_scene_ready_timer is not None:
                self.planning_scene_ready_timer.cancel()
                self.planning_scene_ready_timer = None
            admission = self.start_scene_admission_client if self.fixed_pad_diagnostic else None
            remaining = self.planning_scene_ready_remaining_s()
            wait_reason = self.start_scene_discovery_wait_reason(admission, remaining, "before scene read")
            if wait_reason is not None:
                self.retry_planning_scene_ready(wait_reason)
                return
            readiness = getattr(self, 'start_scene_readiness_client', None)
            if admission is not None and readiness is not None:
                if not readiness.service_is_ready():
                    self.retry_planning_scene_ready("shared start scene readiness service not discovered")
                    return
                trace = getattr(self, "planning_scene_readiness_trace", None)
                if trace is not None:
                    trace.record("discovery_attempt", remaining)
                self.call_place_precheck_service(readiness, Trigger.Request(),
                    lambda reply: self.after_start_scene_discovery_status(admission, reply),
                    lambda reason: self.retry_planning_scene_ready("shared start scene readiness: "+reason),
                    timeout_s=min(1.0, remaining), remove_pending_on_failure=True)
                return
            self.read_required_planning_scene(admission)

        def after_start_scene_discovery_status(self, admission, reply) -> None:
            from .start_scene_admission import DISCOVERY_ENDPOINTS, DISCOVERY_READINESS_POLICY, discovery_reply_ready

            remaining = self.planning_scene_ready_remaining_s()
            expired = remaining <= 0.0
            ready = not expired and discovery_reply_ready(reply)
            trace = getattr(self, "planning_scene_readiness_trace", None)
            if trace is not None:
                trace.record_discovery_reply(reply, remaining, policy=DISCOVERY_READINESS_POLICY,
                                             endpoints=DISCOVERY_ENDPOINTS)
            if expired:
                self.retry_planning_scene_ready("shared start scene readiness response after deadline")
            elif not ready:
                self.retry_planning_scene_ready("shared start scene prerequisites not verified ready")
            else:
                self.read_required_planning_scene(admission)

        def read_required_planning_scene(self, admission) -> None:
            remaining = self.planning_scene_ready_remaining_s()
            wait_reason = self.start_scene_discovery_wait_reason(admission, remaining, "before scene read")
            if wait_reason is not None:
                self.retry_planning_scene_ready(wait_reason)
                return
            trace = getattr(self, "planning_scene_readiness_trace", None)
            if not self.require_planning_scene_ready:
                if trace is not None:
                    trace.record("geometry_not_required", remaining)
                self.after_planning_scene_ready()
                return
            request = GetPlanningScene.Request()
            request.components.components = (
                PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            )

            def received(response) -> None:
                available = {
                    str(item.id) for item in response.scene.world.collision_objects
                }
                missing = [
                    object_id
                    for object_id in self.required_planning_scene_object_ids
                    if object_id not in available
                ]
                remaining_after_read = (
                    self.planning_scene_ready_remaining_s() if trace is not None or (admission is not None and not missing)
                    else None
                )
                wait_reason = (
                    self.start_scene_discovery_wait_reason(admission, remaining_after_read, "after scene read")
                    if admission is not None and not missing else None
                )
                if trace is not None:
                    trace.record("geometry_reply", remaining_after_read, missing=missing)

                def complete():
                    if trace is not None:
                        trace.record("geometry_ready", self.planning_scene_ready_remaining_s())
                    self.record_step(
                        "planning_scene_ready",
                        True,
                        "required_objects="
                        + ",".join(self.required_planning_scene_object_ids),
                    )
                    self.after_planning_scene_ready()

                if not missing:
                    if wait_reason is not None:
                        self.retry_planning_scene_ready(wait_reason)
                        return
                    monitor = getattr(self, 'startup_monitor', None)
                    if monitor is None:
                        complete()
                    else:
                        monitor.begin(available, complete)
                    return
                self.retry_planning_scene_ready(
                    "missing required objects: " + ",".join(missing)
                )

            if admission is not None:
                self.read_guarded_scene_geometry(request, received)
                return
            if trace is not None:
                trace.record("geometry_attempt", remaining)
            self.call_place_precheck_service(
                self.precheck_scene_client,
                request,
                received,
                self.retry_planning_scene_ready,
                timeout_s=min(1.0, self.planning_scene_ready_timeout_s),
            )

        def read_guarded_scene_geometry(self, request, received) -> None:
            from .guarded_geometry_read import read_geometry_until_deadline

            trace = getattr(self, "planning_scene_readiness_trace", None)
            clock = Clock(clock_type=ClockType.STEADY_TIME)

            def schedule(delay, callback):
                return self.create_timer(delay, callback, clock=clock)

            def dispose(timer):
                timer.cancel()
                self.destroy_timer(timer)

            def attempted(remaining):
                if trace is not None:
                    trace.record("geometry_attempt", remaining)

            # Retry at the original cadence without dropping a usable reply before the shared deadline.
            read_geometry_until_deadline(
                self.precheck_scene_client, request,
                remaining_s=self.planning_scene_ready_remaining_s, schedule=schedule, dispose_timer=dispose,
                retry_period_s=1.0 + self.planning_scene_ready_poll_s, received=received,
                failed=self.retry_planning_scene_ready, attempted=attempted,
            )

        def retry_planning_scene_ready(self, reason: str) -> None:
            remaining = self.planning_scene_ready_remaining_s()
            trace = getattr(self, "planning_scene_readiness_trace", None)
            if remaining <= 0.0:
                if trace is not None:
                    trace.record("deadline", remaining, detail=reason)
                self.record_step("planning_scene_ready", False, reason)
                self.finish_failed(f"planning_scene_ready: {reason}")
                return
            if self.planning_scene_ready_timer is not None:
                self.planning_scene_ready_timer.cancel()
            if self.fixed_pad_diagnostic and self.start_scene_admission_client is not None:
                self.planning_scene_ready_timer = self.create_timer(
                    min(self.planning_scene_ready_poll_s, remaining), self.wait_for_planning_scene_ready,
                    clock=Clock(clock_type=ClockType.STEADY_TIME),
                )
            else:
                self.planning_scene_ready_timer = self.create_timer(
                    self.planning_scene_ready_poll_s, self.wait_for_planning_scene_ready,
                )
            if trace is not None:
                trace.record("waiting", remaining, detail=reason)

        def after_planning_scene_ready(self) -> None:
            if getattr(self, 'start_scene_admission_policy', 'none') != 'none':
                from .start_scene_admission import joint_record, validate_readback
                def received(response):
                    try:
                        self.start_scene_admission = json.loads(response.message)
                        if not response.success:
                            raise ValueError(self.start_scene_admission.get('reason','initial admission rejected'))
                        steady_now = time.monotonic()
                        measured = joint_record(self.latest_joint_state, self.get_clock().now().nanoseconds*1e-9,
                            steady_now-self.latest_joint_state_received_monotonic_s,steady_now_s=steady_now)
                        self.start_scene_admission = validate_readback(self.start_scene_admission, measured)
                        from .admission_model import verify_model,verify_fk,HASH_KEYS
                        verify_model(self.start_scene_admission,dict(zip(HASH_KEYS,(
                            self.get_parameter(k).value for k in ('admission_description_sha256','admission_semantic_sha256',
                                'admission_world_sha256')),strict=True)))
                        if self.verify_workcell_fk:
                            self.endpoint_fk_agreement=verify_fk(self.start_scene_admission,self.get_parameter('admission_fk_xml').value)
                        if self.home_scene_ack_enabled:
                            from .payload_contact_session import admitted_home_static
                            self.home_admitted_static = admitted_home_static(self.start_scene_admission)
                    except (ValueError, KeyError, TypeError, AttributeError, RuntimeError, ImportError) as error:
                        self.finish_failed('start_scene_admission: '+str(error))
                        return
                    self.record_step('start_scene_admission', True, 'fresh measured start and full static scene admitted')
                    if self.computation_budget is not None:
                        from rclpy.clock import Clock,ClockType
                        self.computation_budget.start()
                        self.computation_budget_timer=self.create_timer(.02,self.check_computation_budget,
                            clock=Clock(clock_type=ClockType.STEADY_TIME))
                        if self.computation_budget_fault_profile!='none':
                            checkpoint=String();checkpoint.data=json.dumps(dict(profile=self.computation_budget_fault_profile,
                                stage='admitted_before_first_work',budget=self.computation_budget.snapshot()),allow_nan=False)
                            self.computation_budget_checkpoint_publisher.publish(checkpoint)
                            self.computation_budget_fault_timer=self.create_timer(41.,
                                lambda:self.with_payload_contacts('READY_WORLD',self.after_planning_scene_ready_contact),
                                clock=Clock(clock_type=ClockType.STEADY_TIME))
                            return
                    self.with_payload_contacts('READY_WORLD', self.after_planning_scene_ready_contact)
                self.call_place_precheck_service(self.start_scene_admission_client, Trigger.Request(), received,
                    lambda reason: self.finish_failed('start_scene_admission: '+reason), timeout_s=2.1)
                return
            self.with_payload_contacts('READY_WORLD', self.after_planning_scene_ready_contact)

        def check_computation_budget(self) -> None:
            budget=self.computation_budget
            if not self.active or budget is None or not budget.started or budget.terminal or budget.paused is not None:
                return
            from .computation_budget import BudgetExceeded
            try:budget.check()
            except BudgetExceeded as error:self.finish_failed(str(error))

        def with_payload_contacts(self, phase, next_callback) -> None:
            budget=getattr(self,'computation_budget',None)
            if budget is not None and budget.terminal:return
            session = getattr(self, 'payload_contact_session', None)
            if session is None:
                next_callback()
            else:
                session.update(phase, next_callback)

        def after_planning_scene_ready_contact(self) -> None:
            if self.planning_scene_ready_timer is not None:
                self.planning_scene_ready_timer.cancel()
                self.planning_scene_ready_timer = None
            if getattr(self,'owned_attachment_calibration_policy','none')!='none':
                if not self.freeze_owned_attachment_reference():
                    return
            if self.execute_trajectories and self.reset_to_home_before_execute:
                self.plan_reset_to_home()
                return
            if self.validate_plan_only_gripper and (
                not self.execute_trajectories or self.visualize_only_execution
            ):
                # Candidate trajectories must use the same opened fingers as
                # the subsequent virtual arm motions, not the initial hand.
                self.run_gripper_step(
                    "gripper_open", self.gripper_open_position, None,
                    lambda: self.begin_grasp_candidate_prevalidation(self.after_gripper_prepared),
                )
                return
            self.begin_grasp_candidate_prevalidation()

        def prepare_gripper_for_approach(self) -> None:
            if (getattr(self, 'enable_dynamic_replanning', False) and self.execute_trajectories
                    and not self.visualize_only_execution and self.execute_gripper):
                from controller_manager_msgs.srv import ListControllers
                from .dynamic_recovery import ControllerReadiness
                if self.dynamic_controller_readiness is not None:
                    self.finish_failed('duplicate initial dynamic hand command')
                    return
                client = self.create_client(ListControllers, ControllerReadiness.SERVICE)
                ControllerReadiness(self, client, ListControllers.Request,
                                    self.open_prepared_gripper).begin()
                return
            self.open_prepared_gripper()

        def open_prepared_gripper(self) -> None:
            self.run_gripper_step(
                "gripper_open",
                self.gripper_open_position,
                None,
                self.after_gripper_prepared,
            )

        def initial_scene_graph_command_free(self) -> bool:
            return not any(getattr(self, key, ()) for key in ('numeric_planning_calls', 'arm_timing_events',
                'arm_action_deadline_events', 'gripper_command_history'))

        def reobserve_initial_scene_graph(self, empty, next_callback) -> None:
            from .outside_scene_handoff import MAX_AGE, schedule_scene_graph_reobservation, validate_scene_graph_resume
            from .start_scene_admission import joint_record

            self.initial_scene_graph_reobserve_used = True
            self.initial_scene_graph_pending = True

            def rejected(reason):
                self.initial_scene_graph_pending = False
                self.finish_failed('outside branch generation: ' + reason)

            def accepted(graph):
                self.initial_scene_graph_pending = False
                try:
                    if not self.initial_scene_graph_command_free():
                        raise ValueError('motion or planning already requested during initial scene graph reobservation')
                    steady = time.monotonic()
                    joint = joint_record(self.latest_joint_state, self.get_clock().now().nanoseconds * 1e-9,
                        steady - self.latest_joint_state_received_monotonic_s, steady_now_s=steady)
                    graph['empty_graph_reobservation'].update(measured_start=joint, resumed=time.monotonic())
                    validate_scene_graph_resume(graph, self.start_scene_admission)
                    if time.monotonic() > empty.started + MAX_AGE:
                        raise ValueError('empty scene graph reobservation deadline exceeded')
                except (AttributeError, KeyError, TypeError, ValueError, RuntimeError) as error:
                    rejected(str(error))
                    return
                self.begin_grasp_candidate_prevalidation(next_callback, _fresh_scene_graph=graph)

            try:
                schedule_scene_graph_reobservation(self, empty, accepted, rejected)
            except (AttributeError, KeyError, TypeError, ValueError, RuntimeError) as error:
                rejected(str(error))

        def begin_grasp_candidate_prevalidation(self, next_callback=None, *, _fresh_scene_graph=None) -> None:
            if getattr(self, 'initial_scene_graph_pending', False):
                return
            if not self.enable_grasp_candidate_prevalidation:
                (next_callback or self.prepare_gripper_for_approach)()
                return
            if (
                self.enable_dynamic_replanning
                and self.defer_grasp_candidate_prevalidation_until_dynamic_replan
                and self.dynamic_replan_count == 0
            ):
                self.get_logger().info(
                    "Deferring grasp candidate prevalidation until the sensed "
                    "obstacle cancels the initial trajectory."
                )
                (next_callback or self.prepare_gripper_for_approach)()
                return
            if self.base_candidate is None:
                self.finish_failed("grasp candidate prevalidation: base candidate missing")
                return

            self.grasp_candidate_prevalidation_next_callback = (
                next_callback or self.prepare_gripper_for_approach
            )

            if self.force_grasp_yaw_offset:
                yaw_offsets = [self.forced_grasp_yaw_offset_deg]
            else:
                yaw_offsets = list(
                    dict.fromkeys(
                        [0.0]
                        + [
                            float(value)
                            for value in self.equivalent_grasp_yaw_offsets_deg
                        ]
                    )
                )
            base_candidates = [
                (
                    yaw_offset,
                    deepcopy(self.base_candidate)
                    if abs(yaw_offset) <= 1e-9
                    else equivalent_grasp_candidate(
                        self.base_candidate,
                        yaw_offset,
                        rotate_pick_path=self.rotate_equivalent_grasp_approach,
                    ),
                )
                for yaw_offset in yaw_offsets
            ]
            if getattr(self, "grasp_candidate_policy", "legacy") == SHARED_GRASP_POLICY:
                if len(self.shared_grasp_candidates) != 24:
                    self.finish_failed("shared grasp candidate inventory missing")
                    return
                base_candidates = [
                    (float(candidate["orientation_yaw_offset_deg"]), deepcopy(candidate))
                    for candidate in self.shared_grasp_candidates
                ]
                if getattr(self,'outside_branch_proposals',False):
                    from .outside_grasp import branch_queue
                    try:
                        if getattr(self,'use_scene_origin',False):
                            from .outside_scene_handoff import EmptySceneProviderGraph,MAX_AGE,discover_scene_providers
                            if _fresh_scene_graph is not None:
                                if time.monotonic() > _fresh_scene_graph['empty_graph_reobservation']['first_started'] + MAX_AGE:
                                    raise ValueError('empty scene graph reobservation deadline exceeded before branch generation')
                                self.scene_authority_graph = _fresh_scene_graph
                                self.initial_scene_graph_reobservation = deepcopy(_fresh_scene_graph)
                            else:
                                try:
                                    self.scene_authority_graph = discover_scene_providers(self)
                                except EmptySceneProviderGraph as empty:
                                    if (not self.fixed_pad_diagnostic or self.authoritative_candidate_clearance_client is None
                                            or getattr(self, 'scene_authority_graph', None)
                                            or getattr(self, 'initial_scene_graph_reobserve_used', False)
                                            or not self.initial_scene_graph_command_free()):
                                        raise
                                    self.reobserve_initial_scene_graph(empty, next_callback)
                                    return
                        candidates,self.outside_branch_receipt=branch_queue(self.shared_grasp_contract,
                            self.start_scene_admission,self.get_parameter('admission_fk_xml').value,center_stock=self.center_stock_pinch,
                            clear_palm=self.model_palm_clearance,release_midpoints=self.outside_release_midpoints,
                            pitched=self.stock_pitch_compensation,contact_profile=self.held_dispatch_inputs.contact_profile
                                if self.fixed_pad_diagnostic else 'stock')
                        if not candidates:raise ValueError('no matched pre-grasp/grasp branch or release seed')
                    except (TypeError,ValueError,KeyError,RuntimeError) as exc:
                        self.finish_failed('outside branch generation: '+str(exc));return
                    base_candidates=[(c['orientation_yaw_offset_deg'],c) for c in candidates]
                yaw_offsets = [value for value, _ in base_candidates]
            self.grasp_candidate_prevalidation_candidates = [
                (yaw_offset, deepcopy(candidate))
                for yaw_offset, candidate in base_candidates
                for _ in range(self.grasp_candidate_prevalidation_samples_per_yaw)
            ]
            self.grasp_candidate_prevalidation_results = []
            self.grasp_candidate_prevalidation_index = 0
            self.grasp_candidate_prevalidation_round = 1
            self.grasp_candidate_prevalidation_history = []
            if getattr(self,'enable_lazy_pregrasp',False):
                self.precheck_target_dimensions=None
            if getattr(self,'grip_compare_seed_only',False):
                from .ordered_lazy_pregrasp import restrict_to_prior
                try:
                    (self.grasp_candidate_prevalidation_candidates,
                     self.grip_compare_candidate_admission) = restrict_to_prior(
                        self.grasp_candidate_prevalidation_candidates,self.grip_compare_ik_prior)
                except (KeyError,ValueError,TypeError,AttributeError) as error:
                    self.finish_failed('fixed seed candidate admission: '+str(error))
                    return
                yaw_offsets=[yaw for yaw,_ in self.grasp_candidate_prevalidation_candidates]
            elif getattr(self,'enable_scene_ranked_pregrasp',False):
                from .ordered_lazy_pregrasp import ready_sequence
                from .scene_ranked_pregrasp import rank
                try:
                    sequence=ready_sequence(self.payload_contact_session)
                    if sequence!=1:
                        raise ValueError('ranking requires the initial acknowledged READY_WORLD scene')
                    queue=self.grasp_candidate_prevalidation_candidates;event=self.payload_contact_session.events[-1]
                    if getattr(self,'center_pad_case','none')!='none':
                        from .scene_ranked_pregrasp import paired_rank
                        queue,receipt=paired_rank(queue,event,self.shared_grasp_contract,self.center_pad_case)
                    else:queue,receipt=rank(queue,event)
                    self.grasp_candidate_prevalidation_candidates,self.scene_pregrasp_ranking=queue,receipt
                except (KeyError,ValueError,TypeError,AttributeError,IndexError) as error:
                    self.finish_failed('scene-ranked candidate admission: '+str(error))
                    return
                yaw_offsets=[yaw for yaw,_ in self.grasp_candidate_prevalidation_candidates]
            if getattr(self, 'reverse_approach_schedule_enabled', False):
                from .reverse_approach_schedule import ReverseApproachSchedule
                try:
                    self.reverse_approach_schedule = ReverseApproachSchedule(
                        candidate['candidate_id'] for _, candidate in self.grasp_candidate_prevalidation_candidates)
                except (KeyError, ValueError) as error:
                    self.finish_failed(str(error))
                    return
            self.grasp_candidate_prevalidation_start_state = (
                self.measured_robot_state() or self.current_start_state
            )
            if getattr(self,'endpoint_survey_policy','none')!='none':
                from .endpoint_survey import Survey
                self.get_logger().info('Running read-only original-face loaded endpoint survey; no manipulation will be commanded')
                Survey(self).start()
                return
            self.get_logger().info(
                "Prevalidating grasp orientations before execution: "
                + ", ".join(f"{value:.1f}deg" for value in yaw_offsets)
                + "; bounded samples per yaw="
                + str(self.grasp_candidate_prevalidation_samples_per_yaw)
            )
            self.prevalidate_next_grasp_candidate()

        def prevalidate_next_grasp_candidate(self) -> None:
            if getattr(self,'upright_grasp_policy','none')!='none':
                from .upright_grasp import screen_queue
                if not screen_queue(self):
                    if self.active:self.begin_grasp_candidate_cartesian_prevalidation()
                    return
            if self.grasp_candidate_prevalidation_index >= len(
                self.grasp_candidate_prevalidation_candidates
            ):
                if getattr(self,'enable_lazy_pregrasp',False):
                    self.select_prevalidated_grasp_candidate()
                else:
                    self.begin_grasp_candidate_cartesian_prevalidation()
                return

            yaw_offset, candidate = self.grasp_candidate_prevalidation_candidates[
                self.grasp_candidate_prevalidation_index
            ]
            from .upright_grasp import initial_index
            if initial_index(getattr(self,'upright_grasp_policy','none')) is not None:
                from .open_reverse_branch import try_start_initial
                if try_start_initial(self,candidate,normalized_joint_limit_margin):return
            pre_grasp = candidate.get("pre_grasp_pose")
            grasp = candidate.get("grasp_pose")
            if not isinstance(pre_grasp, dict) or not isinstance(grasp, dict):
                self.complete_grasp_candidate_prevalidation(
                    {
                        "yaw_offset_deg": yaw_offset,
                        "feasible": False,
                        "reason": "pre_grasp_pose or grasp_pose missing",
                    }
                )
                return

            goal = MoveGroup.Goal()
            prevalidation_planner_id = self.grasp_prevalidation_planner_id()
            goal.request = self.make_motion_plan_request(
                self.to_pose_stamped(pre_grasp),
                self.grasp_candidate_prevalidation_start_state,
                constrain_orientation=True,
                planner_id=prevalidation_planner_id,
                orientation_tolerance=self.pre_grasp_orientation_tolerance,
            )
            # Candidate evaluation must never move the robot.
            if getattr(self,'outside_branch_proposals',False):
                goal.request=self.make_joint_motion_plan_request(candidate['outside_pregrasp_joints'],
                    self.grasp_candidate_prevalidation_start_state,prevalidation_planner_id,.002)
                goal.request.goal_constraints[0].name='generated_outside_pregrasp'
            goal.planning_options = self.make_planning_options()
            if getattr(self,'pregrasp_probe_policy','none')!='none':
                future=self.move_client.send_goal_async(goal,pregrasp_probe=dict(
                    round=self.grasp_candidate_prevalidation_round,candidate_id=candidate['candidate_id']))
            else:
                future = self.move_client.send_goal_async(goal)
            future.add_done_callback(
                lambda done_future: self.on_grasp_prevalidation_goal_response(
                    done_future,
                    yaw_offset,
                    candidate,
                )
            )

        def on_grasp_prevalidation_goal_response(
            self,
            future,
            yaw_offset: float,
            candidate: Dict[str, object],
        ) -> None:
            try:
                goal_handle = future.result()
            except Exception as exc:
                self.complete_grasp_candidate_prevalidation(
                    {
                        "yaw_offset_deg": yaw_offset,
                        "feasible": False,
                        "reason": f"planning goal error: {exc}",
                    }
                )
                return
            if not goal_handle.accepted:
                self.complete_grasp_candidate_prevalidation(
                    {
                        "yaw_offset_deg": yaw_offset,
                        "feasible": False,
                        "reason": "planning goal rejected",
                    }
                )
                return
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda done_future: self.on_grasp_prevalidation_ompl_result(
                    done_future,
                    yaw_offset,
                    candidate,
                )
            )

        def on_grasp_prevalidation_ompl_result(
            self,
            future,
            yaw_offset: float,
            candidate: Dict[str, object],
        ) -> None:
            try:
                result_wrapper = future.result()
                error_code = int(result_wrapper.result.error_code.val)
            except Exception as exc:
                self.complete_grasp_candidate_prevalidation(
                    {
                        "yaw_offset_deg": yaw_offset,
                        "feasible": False,
                        "reason": f"planning result error: {exc}",
                    }
                )
                return
            if (
                result_wrapper.status != GoalStatus.STATUS_SUCCEEDED
                or error_code != 1
            ):
                self.complete_grasp_candidate_prevalidation(
                    {
                        "yaw_offset_deg": yaw_offset,
                        "feasible": False,
                        "reason": (
                            f"planning failed: action_status={result_wrapper.status}, "
                            f"moveit_error_code={error_code}"
                        ),
                    }
                )
                return

            trajectory = result_wrapper.result.planned_trajectory
            end_state = self.end_state_from_trajectory(trajectory)
            points = trajectory.joint_trajectory.points
            if end_state is None or not points:
                self.complete_grasp_candidate_prevalidation(
                    {
                        "yaw_offset_deg": yaw_offset,
                        "feasible": False,
                        "reason": "planned trajectory has no endpoint",
                    }
                )
                return

            position_rows = [
                [float(value) for value in point.positions]
                for point in points
            ]
            quality = joint_trajectory_quality_metrics(
                list(trajectory.joint_trajectory.joint_names),
                list(trajectory.joint_trajectory.points),
            )
            provisional = {
                "yaw_offset_deg": yaw_offset,
                "feasible": False,
                "planning_pipeline_id": self.planning_pipeline_id,
                "planner_id": self.grasp_prevalidation_planner_id(),
                "planning_time_s": float(
                    getattr(result_wrapper.result, "planning_time", 0.0)
                ),
                "joint_path_length_rad": joint_path_length(position_rows),
                "max_joint_step_rad": float(
                    quality.get("max_joint_step_rad", 0.0)
                ),
                "joint_path_tortuosity": float(
                    quality.get("joint_path_tortuosity") or 0.0
                ),
                "joint_limit_margin": normalized_joint_limit_margin(
                    list(trajectory.joint_trajectory.joint_names),
                    position_rows[-1],
                ),
                "pre_grasp_trajectory": trajectory,
            }
            if getattr(self,'enable_lazy_pregrasp',False):
                self.grasp_candidate_cartesian_prevalidation=[(yaw_offset,candidate,provisional,end_state)]
                if self.precheck_target_dimensions is None:
                    self.begin_grasp_candidate_cartesian_prevalidation()
                else:
                    self.start_grasp_candidate_cartesian_prevalidation()
                return
            self.grasp_candidate_cartesian_prevalidation.append(
                (yaw_offset, candidate, provisional, end_state)
            )
            self.grasp_candidate_prevalidation_index += 1
            self.prevalidate_next_grasp_candidate()

        def grasp_prevalidation_planner_id(self) -> str:
            if self.enable_dynamic_replanning and self.dynamic_replan_count > 0:
                return self.recovery_planner_id
            return self.planner_ids[0]

        def begin_grasp_candidate_cartesian_prevalidation(self) -> None:
            if bool(self.get_parameter("enable_place_endpoint_precheck").value):
                request = GetPlanningScene.Request()
                request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY

                def on_scene(response):
                    try:
                        self.precheck_target_dimensions = target_box_dimensions(response.scene)
                    except ValueError as exc:
                        self.finish_failed(f"place_endpoint_precheck: {exc}")
                        return
                    self.start_grasp_candidate_cartesian_prevalidation()

                self.call_place_precheck_service(
                    self.precheck_scene_client, request, on_scene,
                    lambda reason: self.finish_failed(f"place_endpoint_precheck: {reason}"),
                )
                return
            self.start_grasp_candidate_cartesian_prevalidation()

        def call_place_precheck_service(self, client, request, success, failure, timeout_s=10.0,
                                       remove_pending_on_failure=False) -> None:
            # Bound observations with wall time even if Gazebo's clock stops.
            if not client.service_is_ready():
                failure("service unavailable")
                return
            finished = False
            timer = None
            future = None

            def complete(response=None, reason=None):
                nonlocal finished
                if finished:
                    return
                finished = True
                if timer is not None:
                    timer.cancel()
                    self.destroy_timer(timer)
                if reason is not None:
                    if remove_pending_on_failure and future is not None:
                        try:
                            client.remove_pending_request(future)
                        except Exception as error:
                            reason=str(reason)+'; pending request removal: '+str(error)
                    failure(reason)
                else:
                    success(response)

            def receive(done):
                try:
                    response = done.result()
                except Exception as exc:
                    complete(reason=f"service error: {exc}")
                    return
                complete(response=response)

            try:
                future = client.call_async(request)
            except Exception as exc:
                complete(reason=f"service request error: {exc}")
                return
            timer = self.create_timer(
                timeout_s, lambda: complete(reason="service response timed out"),
                clock=Clock(clock_type=ClockType.STEADY_TIME),
            )
            future.add_done_callback(receive)

        def start_grasp_candidate_cartesian_prevalidation(self) -> None:
            self.with_payload_contacts('APPROACH_WORLD', self.start_grasp_candidate_cartesian_prevalidation_contact)

        def start_grasp_candidate_cartesian_prevalidation_contact(self) -> None:
            if (not self.grasp_candidate_cartesian_prevalidation
                    and getattr(self, 'reverse_approach_schedule', None) is None):
                self.select_prevalidated_grasp_candidate()
                return
            self.grasp_candidate_cartesian_prevalidation_index = 0
            self.publish_demo_state(
                "grasp_candidate_prevalidation_contact",
                None,
                "planning",
            )
            self.schedule_grasp_candidate_prevalidation(
                self.prevalidate_next_grasp_cartesian_candidate
            )

        def prevalidate_next_grasp_cartesian_candidate(self) -> None:
            if self.grasp_candidate_cartesian_prevalidation_index >= len(
                self.grasp_candidate_cartesian_prevalidation
            ):
                schedule = getattr(self, 'reverse_approach_schedule', None)
                if schedule is not None and schedule.forward_pending:
                    self.select_prevalidated_grasp_candidate(finish_forward_schedule=True)
                else:
                    self.restore_grasp_candidate_prevalidation()
                return

            yaw_offset, candidate, provisional, end_state = (
                self.grasp_candidate_cartesian_prevalidation[
                    self.grasp_candidate_cartesian_prevalidation_index
                ]
            )
            grasp = candidate["grasp_pose"]
            request = self.make_cartesian_request(
                grasp,
                self.cartesian_retry_max_step,
                start_state_override=end_state,
                step_name="grasp_candidate_prevalidation",
            )
            # Validate the exact alignment and contact approach, not just the
            # tolerance-bounded OMPL endpoint.
            request.waypoints = [
                self.to_pose(candidate["pre_grasp_pose"]),
                self.to_pose(grasp),
            ]
            request.avoid_collisions = True
            from concurrent.futures import Future

            def received(response):
                completed = Future()
                completed.set_result(response)
                self.on_grasp_prevalidation_cartesian_result(
                    completed, yaw_offset, candidate, provisional
                )

            def failed(reason):
                provisional.update(candidate=candidate, feasible=False,
                                   reason=f"Cartesian prevalidation: {reason}")
                if getattr(self,'open_reverse_branch_policy','none')!='none':
                    from .open_reverse_branch import try_start
                    if try_start(self,candidate,provisional,normalized_joint_limit_margin):
                        return
                self.complete_grasp_cartesian_candidate(provisional)

            from .preclose_approach import required, request_for, checked_response, SPEC
            if required(self):
                from .payload_prediction import call_prediction
                check = dict(SPEC, success=False, executed=False)
                provisional['candidate_id'] = candidate['candidate_id']
                provisional['preclose_approach_check'] = check
                provisional['preclose_approach_valid'] = False
                if getattr(self,'open_reverse_branch_policy','none')!='none':
                    provisional.setdefault('preclose_approach_attempts',[]).append(check)

                def rejected(reason):
                    check.update(success=False, reason=str(reason))
                    provisional['preclose_approach_valid'] = False
                    failed('planned-open preclose: ' + str(reason))

                def admitted(response):
                    check['fraction'] = float(response.fraction)
                    try:
                        value = checked_response(query, response)
                    except (ValueError, TypeError, AttributeError) as error:
                        rejected(str(error))
                        return
                    check.update(success=True, fraction=float(response.fraction), reason='unmasked complete approach')
                    check['endpoint_joint_names'] = list(response.solution.joint_state.name)
                    check['endpoint_joint_positions'] = list(response.solution.joint_state.position)
                    check['trajectory_end_names'] = list(response.trajectory.joint_trajectory.joint_names)
                    check['trajectory_end_positions'] = list(response.trajectory.joint_trajectory.points[-1].positions)
                    provisional['preclose_approach_valid'] = True
                    received(value)

                try:
                    query = request_for(self, end_state, request)
                except (ValueError, KeyError, TypeError, AttributeError) as error:
                    rejected(str(error))
                    return
                call_prediction(self, query, check, admitted, rejected)
                return

            self.call_place_precheck_service(
                self.cartesian_client, request, received, failed
            )

        def restore_grasp_candidate_prevalidation(self) -> None:
            self.publish_demo_state("grasp_candidate_prevalidation_restore", None, "planning")
            self.with_payload_contacts('READY_WORLD', lambda: self.schedule_grasp_candidate_prevalidation(
                self.select_prevalidated_grasp_candidate))

        def schedule_grasp_candidate_prevalidation(self, callback) -> None:
            if self.grasp_candidate_prevalidation_timer is not None:
                self.grasp_candidate_prevalidation_timer.cancel()
                self.grasp_candidate_prevalidation_timer = None
            if self.grasp_candidate_prevalidation_scene_settle_s <= 0.0:
                callback()
                return

            def invoke() -> None:
                if self.grasp_candidate_prevalidation_timer is not None:
                    self.grasp_candidate_prevalidation_timer.cancel()
                    self.grasp_candidate_prevalidation_timer = None
                callback()

            self.grasp_candidate_prevalidation_timer = self.create_timer(
                self.grasp_candidate_prevalidation_scene_settle_s,
                invoke,
            )

        def on_grasp_prevalidation_cartesian_result(
            self,
            future,
            yaw_offset: float,
            candidate: Dict[str, object],
            result: Dict[str, object],
        ) -> None:
            try:
                response = future.result()
                fraction = float(response.fraction)
                error_code = int(response.error_code.val)
                if not isfinite(fraction) or not 0.0 <= fraction <= 1.0:
                    raise ValueError("invalid Cartesian fraction")
                if not response.solution.joint_trajectory.points:
                    raise ValueError("empty Cartesian trajectory")
            except Exception as exc:
                result["reason"] = f"Cartesian result error: {exc}"
                result["candidate"] = candidate
                result["feasible"] = False
                self.complete_grasp_cartesian_candidate(result)
                return

            trajectory = response.solution.joint_trajectory
            if trajectory.points:
                contact_path_margin = min(
                    normalized_joint_limit_margin(
                        list(trajectory.joint_names),
                        [float(value) for value in point.positions],
                    )
                    for point in trajectory.points
                )
                result["joint_limit_margin"] = min(
                    float(result["joint_limit_margin"]),
                    contact_path_margin,
                )
                manipulability_rows = [
                    panda_translational_manipulability(
                        list(trajectory.joint_names),
                        [float(value) for value in point.positions],
                    )
                    for point in trajectory.points
                ]
                worst_manipulability = min(
                    manipulability_rows,
                    key=lambda item: float(item["translational_isotropy"]),
                )
                result.update(worst_manipulability)
            feasible = grasp_candidate_prevalidation_feasible(
                error_code,
                fraction,
                self.grasp_candidate_prevalidation_min_fraction,
                float(result["joint_limit_margin"]),
                self.grasp_candidate_prevalidation_min_joint_limit_margin,
            )
            result["cartesian_fraction"] = fraction
            result["moveit_error_code"] = error_code
            result["feasible"] = feasible
            result["candidate"] = candidate
            contact_end_state = getattr(response, 'preclose_end_state', None)
            if contact_end_state is None:
                contact_end_state = self.end_state_from_trajectory(response.solution)
            if contact_end_state is None:
                result["feasible"] = False
                result["reason"] = "Cartesian trajectory has no valid end state"
                self.complete_grasp_cartesian_candidate(result)
                return
            if self.enable_grasp_candidate_clearance_scoring:
                request = EvaluateTrajectoryClearance.Request()
                request.group_name = self.group_name
                request.excluded_world_objects = (
                    self.grasp_candidate_clearance_excluded_world_objects
                )
                request.trajectory = deepcopy(response.solution)
                prefix = result.get("pre_grasp_trajectory")
                if (
                    prefix is not None
                    and list(prefix.joint_trajectory.joint_names)
                    == list(request.trajectory.joint_trajectory.joint_names)
                ):
                    request.trajectory.joint_trajectory.points = [
                        *deepcopy(prefix.joint_trajectory.points),
                        *request.trajectory.joint_trajectory.points,
                    ]
                # The scoring service otherwise inherits live fingers, which
                # differ from the open fingers of a virtual planning task.
                if not self.execute_trajectories or result.get('preclose_approach_valid') is True:
                    joints = request.trajectory.joint_trajectory
                    prior = dict(zip(contact_end_state.joint_state.name,
                                     contact_end_state.joint_state.position))
                    missing = [name for name in PANDA_FINGER_JOINTS
                               if name not in joints.joint_names]
                    try:
                        fingers = [float(prior[name]) for name in missing]
                        if not all(isfinite(value) and 0.0 <= value <= 0.04
                                   for value in fingers):
                            raise ValueError("invalid virtual finger position")
                    except (KeyError, ValueError, TypeError) as exc:
                        self.on_grasp_candidate_clearance_failure(
                            f"virtual scoring state invalid: {exc}", candidate,
                            result, fraction, error_code, yaw_offset, contact_end_state)
                        return
                    for point in joints.points:
                        point.positions = [*point.positions, *fingers]
                        for field in ("velocities", "accelerations", "effort"):
                            values = getattr(point, field)
                            if values:
                                setattr(point, field, [*values, *([0.0] * len(missing))])
                    joints.joint_names = [*joints.joint_names, *missing]
                evidence = None
                issued_owner = None
                clearance_client = self.trajectory_clearance_client
                if getattr(self, 'qualified_python_success_path', None) is not None:
                    from .authoritative_candidate_clearance import approach_owner, record_source
                    try:
                        clearance_client = self.authoritative_candidate_clearance_client
                        if clearance_client is None:
                            raise ValueError('authoritative candidate clearance service was not configured')
                        issued_owner = approach_owner(self)
                        request.include_source_scene = True
                    except (ValueError, KeyError, TypeError, AttributeError) as exc:
                        self.on_grasp_candidate_clearance_failure(
                            str(exc), candidate, result, fraction, error_code, yaw_offset, contact_end_state)
                        return
                if getattr(self, 'open_reverse_branch_policy', 'none') != 'none':
                    from .candidate_clearance_evidence import prepare
                    try:
                        evidence = prepare(self, candidate, result, request)
                        result['clearance_rpc_evidence'] = evidence
                    except (ValueError, KeyError, TypeError, AttributeError) as exc:
                        self.on_grasp_candidate_clearance_failure(
                            f'owned request evidence: {exc}', candidate, result,
                            fraction, error_code, yaw_offset, contact_end_state)
                        return

                def clearance_received(clearance_response):
                    if not self.active:
                        return
                    if issued_owner is not None and clearance_response.success:
                        try:
                            self.candidate_clearance_source_receipts.append(record_source(
                                self, candidate['candidate_id'], issued_owner, clearance_response.source_scene))
                        except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
                            self.on_grasp_candidate_clearance_failure(
                                str(exc), candidate, result, fraction, error_code, yaw_offset, contact_end_state)
                            return
                    if evidence is not None:
                        from .candidate_clearance_evidence import finish
                        try:
                            finish(self, candidate, request, evidence, clearance_response)
                        except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
                            self.on_grasp_candidate_clearance_failure(
                                f'owned response evidence: {exc}', candidate, result,
                                fraction, error_code, yaw_offset, contact_end_state)
                            return
                    self.on_grasp_candidate_clearance_result(
                        clearance_response, candidate, result, fraction,
                        error_code, yaw_offset, contact_end_state)

                self.call_place_precheck_service(
                    clearance_client,
                    request,
                    clearance_received,
                    lambda reason: self.on_grasp_candidate_clearance_failure(
                        reason,
                        candidate,
                        result,
                        fraction,
                        error_code,
                        yaw_offset,
                        contact_end_state,
                    ),
                )
                return
            self.finalize_grasp_candidate_score(
                candidate,
                result,
                fraction,
                error_code,
                yaw_offset,
                contact_end_state,
            )

        def on_grasp_candidate_clearance_result(
            self,
            response,
            candidate: Dict[str, object],
            result: Dict[str, object],
            fraction: float,
            error_code: int,
            yaw_offset: float,
            contact_end_state: RobotState,
        ) -> None:
            if not self.active:
                return
            try:
                if not response.success:
                    raise ValueError(response.message)
                if not all(isfinite(float(value)) for value in (
                    response.minimum_clearance_m,
                    response.unfiltered_minimum_clearance_m,
                )):
                    raise ValueError("nonfinite trajectory clearance")
                if not all((response.robot_link, response.world_object,
                            response.unfiltered_robot_link,
                            response.unfiltered_world_object)):
                    raise ValueError("trajectory clearance omitted closest pair")
                result.update(
                    minimum_obstacle_clearance_m=float(response.minimum_clearance_m),
                    minimum_obstacle_clearance_point_index=int(
                        response.minimum_point_index
                    ),
                    minimum_obstacle_clearance_robot_link=str(response.robot_link),
                    minimum_obstacle_clearance_world_object=str(response.world_object),
                    minimum_scene_clearance_m=float(
                        response.unfiltered_minimum_clearance_m
                    ),
                    minimum_scene_clearance_point_index=int(
                        response.unfiltered_minimum_point_index
                    ),
                    minimum_scene_clearance_robot_link=str(
                        response.unfiltered_robot_link
                    ),
                    minimum_scene_clearance_world_object=str(
                        response.unfiltered_world_object
                    ),
                    scene_clearance_available=True,
                )
                result["scene_clearance_collision"] = (
                    float(response.unfiltered_minimum_clearance_m) < -1e-6
                )
                if result["scene_clearance_collision"]:
                    result["feasible"] = False
                result["clearance_margin_rejected"] = not grasp_candidate_clearance_eligible(
                    result, self.grasp_candidate_min_obstacle_clearance_m,
                )
                if result["clearance_margin_rejected"]:
                    result["feasible"] = False
                result.setdefault("clearance_validation_history", []).append({
                    "minimum_obstacle_clearance_m": result["minimum_obstacle_clearance_m"],
                    "minimum_scene_clearance_m": result["minimum_scene_clearance_m"],
                    "required_obstacle_clearance_m": self.grasp_candidate_min_obstacle_clearance_m,
                    "scene_clearance_collision": result["scene_clearance_collision"],
                    "clearance_margin_rejected": result["clearance_margin_rejected"],
                })
            except Exception as exc:
                self.on_grasp_candidate_clearance_failure(
                    str(exc), candidate, result, fraction, error_code,
                    yaw_offset, contact_end_state)
                return
            self.finalize_grasp_candidate_score(
                candidate,
                result,
                fraction,
                error_code,
                yaw_offset,
                contact_end_state,
            )

        def on_grasp_candidate_clearance_failure(
            self,
            reason: str,
            candidate: Dict[str, object],
            result: Dict[str, object],
            fraction: float,
            error_code: int,
            yaw_offset: float,
            contact_end_state: RobotState,
        ) -> None:
            if not self.active:
                return
            reason = f"grasp_candidate_clearance: {reason}"
            result.update(candidate=candidate, feasible=False,
                          scene_clearance_available=False,
                          scene_clearance_reason=reason, reason=reason)
            self.grasp_candidate_prevalidation_results.append(result)
            self.record_step("grasp_candidate_clearance", False, reason)
            self.finish_failed(reason)

        def finalize_grasp_candidate_score(
            self,
            candidate: Dict[str, object],
            result: Dict[str, object],
            fraction: float,
            error_code: int,
            yaw_offset: float,
            contact_end_state: RobotState,
        ) -> None:
            result["score"] = grasp_candidate_prevalidation_score(
                fraction,
                float(result["joint_limit_margin"]),
                float(result["joint_path_length_rad"]),
                float(result["planning_time_s"]),
                yaw_offset,
                float(result.get("translational_isotropy", 0.0)),
                float(result.get("minimum_obstacle_clearance_m", 0.0)),
                self.grasp_candidate_clearance_reference_m,
            )
            if bool(result.get("feasible")):
                result["reason"] = (
                    "collision-checked MoveIt global and Cartesian paths valid, "
                    f"joint_limit_margin={float(result['joint_limit_margin']):.4f}, "
                    "translational_isotropy="
                    f"{float(result.get('translational_isotropy', 0.0)):.4f}, "
                    "minimum_scene_clearance_m="
                    f"{float(result.get('minimum_scene_clearance_m', 0.0)):.4f}, "
                    "minimum_obstacle_clearance_m="
                    f"{float(result.get('minimum_obstacle_clearance_m', 0.0)):.4f}, "
                    "scene_clearance_collision="
                    f"{bool(result.get('scene_clearance_collision', False))}"
                )
            else:
                result["reason"] = (
                    f"Cartesian fraction={fraction:.3f}, required="
                    f"{self.grasp_candidate_prevalidation_min_fraction:.3f}, "
                    f"joint_limit_margin={float(result['joint_limit_margin']):.4f}, "
                    "required_joint_limit_margin="
                    f"{self.grasp_candidate_prevalidation_min_joint_limit_margin:.4f}, "
                    f"moveit_error_code={error_code}"
                )
                if bool(result.get("scene_clearance_collision", False)):
                    result["reason"] += (
                        ", signed_scene_clearance="
                        f"{float(result.get('minimum_scene_clearance_m', 0.0)):.4f}m, "
                        "closest_pair="
                        f"{result.get('minimum_scene_clearance_robot_link', '')}/"
                        f"{result.get('minimum_scene_clearance_world_object', '')}"
                    )
                if bool(result.get("clearance_margin_rejected", False)):
                    result["reason"] += (
                        ", minimum_obstacle_clearance_m="
                        f"{float(result.get('minimum_obstacle_clearance_m', 0.0)):.4f}"
                        ", required_obstacle_clearance_m="
                        f"{self.grasp_candidate_min_obstacle_clearance_m:.4f}"
                    )
            if not bool(result.get("feasible")):
                result["approach_rejection_reason"] = result["reason"]
            if bool(self.get_parameter("enable_place_endpoint_precheck").value):
                self.precheck_grasp_place_endpoint(
                    candidate,
                    result,
                    contact_end_state=contact_end_state,
                )
                return
            self.complete_grasp_cartesian_candidate(result)

        def complete_grasp_cartesian_candidate(self, result) -> None:
            recovery=getattr(self,'open_reverse_branch_search',None)
            if recovery is not None and recovery.result is result and recovery.forward_complete():
                return
            schedule = getattr(self, 'reverse_approach_schedule', None)
            if schedule is not None and schedule.next_slot is not None:
                try:
                    schedule.finish_reverse(self.grasp_candidate_cartesian_prevalidation_index, result)
                except (KeyError, ValueError) as error:
                    self.finish_failed(str(error))
                    return
                self.continue_deferred_reverse_approaches()
                return
            self.grasp_candidate_prevalidation_results.append(result)
            from .grasp_selection_bias import FIRST_COMPLETE, NOT_EVALUATED, complete_suffix
            if (getattr(self,'grasp_selection_policy','none')==FIRST_COMPLETE
                    and grasp_candidate_clearance_eligible(result,self.grasp_candidate_min_obstacle_clearance_m)
                    and complete_suffix(result,self.private_prediction_events)):
                from .computation_budget import BudgetExceeded
                try:
                    remaining=self.computation_budget.check()
                except BudgetExceeded as error:
                    self.finish_failed(str(error))
                    return
                if getattr(self,'enable_lazy_pregrasp',False):
                    from .ordered_lazy_pregrasp import POLICY
                    inventory=self.grasp_candidate_prevalidation_candidates
                    index=self.grasp_candidate_prevalidation_index
                    ids=[candidate['candidate_id'] for _,candidate in inventory]
                    if not 0<=index<len(ids) or ids[index]!=result.get('candidate_id'):
                        self.finish_failed('ordered pre-grasp winner differs from the current candidate')
                        return
                    self.first_complete_suffix_stop=dict(policy=POLICY,candidate_id=ids[index],inventory=ids,
                        completed_index=index,not_evaluated=ids[index+1:],
                        remaining_s=remaining,monotonic_s=self.computation_budget.last)
                    self.grasp_candidate_prevalidation_results.extend(
                        dict(candidate_id=candidate['candidate_id'],yaw_offset_deg=yaw,feasible=False,
                             evaluation=NOT_EVALUATED,reason=NOT_EVALUATED)
                        for yaw,candidate in inventory[index+1:])
                    self.with_payload_contacts('READY_WORLD',lambda: self.schedule_grasp_candidate_prevalidation(
                        self.select_prevalidated_grasp_candidate))
                    return
                queue=self.grasp_candidate_cartesian_prevalidation
                slot=self.grasp_candidate_cartesian_prevalidation_index
                ids=[candidate['candidate_id'] for _,candidate,_,_ in queue]
                if not 0<=slot<len(ids) or ids[slot]!=result.get('candidate_id'):
                    self.finish_failed('first-complete selection: checked result does not match candidate queue')
                    return
                self.first_complete_suffix_stop=dict(candidate_id=ids[slot],cartesian_queue=ids,
                    completed_index=slot,not_evaluated=ids[slot+1:],
                    remaining_s=remaining,monotonic_s=self.computation_budget.last)
                self.grasp_candidate_prevalidation_results.extend(
                    dict(candidate_id=candidate['candidate_id'],yaw_offset_deg=yaw,feasible=False,
                         evaluation=NOT_EVALUATED,reason=NOT_EVALUATED)
                    for yaw,candidate,_,_ in queue[slot+1:])
                self.grasp_candidate_cartesian_prevalidation_index=len(queue)
                self.prevalidate_next_grasp_cartesian_candidate()
                return
            if getattr(self,'enable_lazy_pregrasp',False):
                self.grasp_candidate_prevalidation_index+=1
                self.with_payload_contacts('READY_WORLD',self.prevalidate_next_grasp_candidate)
                return
            self.grasp_candidate_cartesian_prevalidation_index += 1
            self.prevalidate_next_grasp_cartesian_candidate()

        def precheck_grasp_place_endpoint(self, candidate, result, seed_index=0, contact_end_state=None) -> None:
            # Nominal loaded endpoint only: not a transfer-path or physical-grasp proof.
            pitch = candidate.get("grasp_pitch_offset_deg")
            if (seed_index == 0 and result.get("feasible") is False
                    and isinstance(result.get("approach_rejection_reason"), str)
                    and bool(result["approach_rejection_reason"].strip())
                    and type(pitch) in (int, float) and isfinite(pitch) and pitch == 0
                    and result.get("place_endpoint_checks", []) == []
                    and bool(self.get_parameter("enable_loaded_path_precheck").value)):
                # Only tilted candidates have a reverse-approach recovery below.
                result.update(place_endpoint_checks=[], place_endpoint_valid=None, loaded_path_valid=False,
                              place_endpoint_check_skipped="infeasible_upright_approach_no_reverse_recovery")
                self.complete_grasp_cartesian_candidate(result)
                return
            observations = result.setdefault("place_endpoint_checks", [])
            release_ik=None
            outside_seeds=candidate.get('outside_release_seeds') if getattr(self,'outside_branch_proposals',False) else None
            if seed_index >= (len(outside_seeds) if outside_seeds is not None else 3):
                result["feasible"] = False
                result["place_endpoint_valid"] = False
                result["reason"] = "no collision-free loaded placement endpoint in bounded seed search"
                self.complete_grasp_cartesian_candidate(result)
                return
            state = deepcopy(self.grasp_candidate_prevalidation_start_state)
            if outside_seeds is not None:
                seed=dict(zip(PANDA_ARM_JOINTS,outside_seeds[seed_index],strict=True))
                js=state.joint_state
                js.position=[seed[n] if n in seed else p for n,p in zip(js.name,js.position,strict=True)]
            elif seed_index > 0:
                state = self.fixed_home_state()
                sign = 1.0 if seed_index == 1 else -1.0
                state.joint_state.position[0] = 0.5 * sign
                state.joint_state.position[2] = 1.5 * sign
                state.joint_state.position[4] = -1.0 * sign
            try:
                request = placement_precheck_request(
                    candidate, state, self.precheck_target_dimensions,
                    self.group_name, self.end_effector_link,
                    self.gripper_closed_position, self.place_object_clearance_m,
                    shared_contract=getattr(self, "shared_grasp_contract", None),
                    payload_contact_policy=getattr(self, 'payload_contact_policy', 'legacy'),
                    object_pose_goal=getattr(self,'owned_attachment_calibration_policy','none')==
                        'python_owned_attachment_pose_calibration_v2',
                )
            except (ValueError, KeyError, TypeError) as exc:
                result.update(feasible=False, place_endpoint_valid=False,
                              reason=f"placement precheck input invalid: {exc}")
                self.complete_grasp_cartesian_candidate(result)
                return
            report = {"seed_index": seed_index, "executed": False,
                      "nominal_payload": True, "endpoint_valid": False}
            observations.append(report)

            def rejected(reason):
                report["reason"] = reason
                self.precheck_grasp_place_endpoint(candidate, result, seed_index + 1, contact_end_state)

            def on_validity(response):
                report["endpoint_valid"] = bool(response.valid)
                report["contacts"] = [[c.contact_body_1, c.contact_body_2]
                                      for c in response.contacts]
                if not response.valid:
                    rejected("loaded endpoint validity check rejected")
                    return
                result["place_endpoint_valid"] = True
                if bool(self.get_parameter("enable_loaded_path_precheck").value):
                    if not result["feasible"]:
                        result.update(loaded_path_valid=False,
                                      reason="complete lookahead requires a valid contact approach")
                        if getattr(self,'open_reverse_branch_policy','none')!='none':
                            self.complete_grasp_cartesian_candidate(result)
                            return
                        if abs(float(candidate.get("grasp_pitch_offset_deg", 0.0))) > 0:
                            branches = result.get("_reverse_connection_branches", [])
                            next_index = int(result.get("_reverse_connection_index", 0))
                            if branches and next_index < len(branches):
                                self.connect_prevalidated_reverse_branch(
                                    candidate, result, branches, next_index)
                                return
                            if result.get("reverse_connection_attempted", False):
                                self.complete_grasp_cartesian_candidate(result)
                                return
                            schedule = getattr(self, 'reverse_approach_schedule', None)
                            if schedule is not None and schedule.forward_pending:
                                try:
                                    schedule.defer(self.grasp_candidate_cartesian_prevalidation_index,
                                                   candidate['candidate_id'], result)
                                except (KeyError, ValueError) as error:
                                    self.finish_failed(str(error))
                                    return
                                self.complete_grasp_cartesian_candidate(result)
                                return
                            self.probe_grasp_reverse_approach(candidate, result)
                            return
                        self.complete_grasp_cartesian_candidate(result)
                        return

                    def completed(passed, checks, reason):
                        if getattr(self,'outside_release_midpoints',False):
                            from .outside_grasp import retry_release_seed
                            report['suffix_attempt']=dict(seed_index=seed_index,passed=passed,
                                reason=reason,checks=deepcopy(checks),executed=False)
                            if not passed and retry_release_seed(reason,seed_index,len(outside_seeds)):
                                self.precheck_grasp_place_endpoint(candidate,result,seed_index+1,contact_end_state)
                                return
                        if passed and getattr(self,'online_outside_connection',False):
                            result['candidate']['outside_release_branch']=trial.candidate['outside_release_branch']
                        result["loaded_path_valid"] = passed
                        result["loaded_path_checks"] = checks
                        result["reason"] = reason
                        result["feasible"] = bool(result["feasible"] and passed)
                        self.complete_grasp_cartesian_candidate(result)

                    trial=LoadedPathPrecheck(self,candidate,contact_end_state,completed)
                    if getattr(self,'online_outside_connection',False):
                        trial.outside_release_seed=candidate['outside_release_seeds'][seed_index]
                    trial.release_ik=release_ik
                    trial.start()
                    return
                self.complete_grasp_cartesian_candidate(result)

            def on_ik(response):
                report["ik_error_code"] = int(response.error_code.val)
                if response.error_code.val != 1:
                    rejected("collision-aware endpoint IK did not find a solution")
                    return
                check = GetStateValidity.Request()
                check.robot_state = response.solution
                check.robot_state.is_diff = True
                check.robot_state.attached_collision_objects = deepcopy(
                    request.ik_request.robot_state.attached_collision_objects
                )
                check.group_name = self.group_name
                self.call_place_precheck_service(
                    self.diagnostic_validity_client, check, on_validity, rejected
                )

            if getattr(self, 'payload_contact_policy', 'legacy') != 'legacy':
                from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
                from .payload_prediction import prediction_request, call_prediction
                query = prediction_request(self, request.ik_request.robot_state,
                    request.ik_request.robot_state.attached_collision_objects[0].object,
                    'ATTACHED_DESCENT', EvaluatePayloadPrediction.Request.IK)
                query.header = deepcopy(request.ik_request.pose_stamped.header)
                query.waypoints = [deepcopy(request.ik_request.pose_stamped.pose)]

                def predicted_endpoint(value):
                    nonlocal release_ik
                    if self.enable_release_first_pre_place:
                        seq=report['private_prediction_sequence']
                        joint=value.solution.joint_state
                        self.private_prediction_events[seq-1]['release_first_solution']=dict(name=list(joint.name),position=list(joint.position))
                        release_ik=(seq,deepcopy(value.solution))
                    report['ik_error_code'] = int(value.error_code.val)
                    # The private server already checked full-scene IK and bounds.
                    on_validity(SimpleNamespace(valid=True, contacts=[]))

                call_prediction(self, query, report, predicted_endpoint, rejected)
            else:
                self.call_place_precheck_service(
                    self.diagnostic_ik_client, request, on_ik, rejected
                )

        def probe_grasp_reverse_approach(self, candidate, result) -> None:
            def probed(reports):
                result["reverse_approach_probe"] = reports
                valid = [row for row in reports if row["reverse_valid"]]
                if valid:
                    result["_reverse_connection_branches"] = valid
                    result["_reverse_connection_index"] = 0
                    self.connect_prevalidated_reverse_branch(candidate, result, valid, 0)
                    return
                self.complete_grasp_cartesian_candidate(result)

            ReverseApproachProbe(
                self, candidate, self.grasp_candidate_prevalidation_start_state,
                normalized_joint_limit_margin, probed, collect_all=True).start()

        def continue_deferred_reverse_approaches(self) -> None:
            if not self.active:
                return
            schedule = self.reverse_approach_schedule
            slot = schedule.next_slot
            if slot is None:
                self.restore_grasp_candidate_prevalidation()
                return
            try:
                _, candidate, result, _ = self.grasp_candidate_cartesian_prevalidation[slot]
                schedule.require_next(slot, candidate['candidate_id'], result)
            except (IndexError, KeyError, ValueError) as error:
                self.finish_failed(str(error))
                return
            self.grasp_candidate_cartesian_prevalidation_index = slot
            self.probe_grasp_reverse_approach(candidate, result)

        def connect_prevalidated_reverse_branch(self, candidate, result, branches, index) -> None:
            result["reverse_connection_attempted"] = True
            result["_reverse_connection_index"] = index + 1
            branch = branches[index]

            def failed(reason):
                result.update(feasible=False, loaded_path_valid=False,
                              reason=f"branch {index + 1}/{len(branches)}: {reason}")
                if index + 1 < len(branches):
                    self.connect_prevalidated_reverse_branch(
                        candidate, result, branches, index + 1)
                    return
                self.complete_grasp_cartesian_candidate(result)

            def connected(response):
                trajectory = response.planned_trajectory
                points = trajectory.joint_trajectory.points
                end_state = self.end_state_from_trajectory(trajectory)
                if not points or end_state is None:
                    failed("reverse connection returned an empty trajectory")
                    return
                rows = [list(p.positions) for p in points]
                quality = joint_trajectory_quality_metrics(
                    list(trajectory.joint_trajectory.joint_names),
                    list(trajectory.joint_trajectory.points),
                )
                result.update(
                    feasible=False, loaded_path_valid=False,
                    pre_grasp_trajectory=trajectory,
                    joint_path_length_rad=joint_path_length(rows),
                    max_joint_step_rad=float(
                        quality.get("max_joint_step_rad", 0.0)
                    ),
                    joint_path_tortuosity=float(
                        quality.get("joint_path_tortuosity") or 0.0
                    ),
                    planning_time_s=float(response.planning_time),
                    joint_limit_margin=min(normalized_joint_limit_margin(
                        list(trajectory.joint_trajectory.joint_names), row) for row in rows))
                self.grasp_candidate_cartesian_prevalidation[
                    self.grasp_candidate_cartesian_prevalidation_index
                ] = (result["yaw_offset_deg"], candidate, result, end_state)
                # The reverse path is not an executable substitute for forward checks.
                self.prevalidate_next_grasp_cartesian_candidate()

            connect_reverse_branch(self, candidate, branch, connected, failed)

        def accept_open_reverse_connection(self, result, candidate, response, *, initial=False) -> None:
            if initial:
                search=self.open_reverse_branch_search
                from .upright_grasp import initial_index
                if (search is None or not search.seed_first or search.prefix_queued or search.result is not result
                        or search.candidate!=candidate or initial_index(self.upright_grasp_policy) is None
                        or self.grasp_candidate_prevalidation_index!=initial_index(self.upright_grasp_policy)
                        or search.audit['initial_inventory_index']!=self.grasp_candidate_prevalidation_index):
                    self.finish_failed('seed-first prefix cannot be foreign, repeated or queued outside its initial slot');return
            trajectory=response.trajectory
            state=self.end_state_from_trajectory(trajectory)
            points=trajectory.joint_trajectory.points
            if state is None or not points:
                self.open_reverse_branch_search.awaiting_forward=False
                self.open_reverse_branch_search.next('private prefix endpoint missing')
                return
            rows=[list(p.positions) for p in points]
            quality=joint_trajectory_quality_metrics(list(trajectory.joint_trajectory.joint_names),list(points))
            result.update(feasible=False,loaded_path_valid=False,pre_grasp_trajectory=trajectory,
                joint_path_length_rad=joint_path_length(rows),
                max_joint_step_rad=float(quality.get('max_joint_step_rad',0.)),
                joint_path_tortuosity=float(quality.get('joint_path_tortuosity') or 0.),
                planning_time_s=float(response.wall_time_s),
                joint_limit_margin=min(normalized_joint_limit_margin(list(trajectory.joint_trajectory.joint_names),r) for r in rows))
            if initial:
                search.prefix_queued=True;search.audit['prefix_queued']=True
                self.grasp_candidate_cartesian_prevalidation.append((result['yaw_offset_deg'],candidate,result,state))
                self.grasp_candidate_prevalidation_index+=1
                self.prevalidate_next_grasp_candidate()
                return
            self.grasp_candidate_cartesian_prevalidation[self.grasp_candidate_cartesian_prevalidation_index]=(
                result['yaw_offset_deg'],candidate,result,state)
            self.prevalidate_next_grasp_cartesian_candidate()

        def complete_grasp_candidate_prevalidation(
            self,
            result: Dict[str, object],
        ) -> None:
            if getattr(self,'enable_lazy_pregrasp',False) or getattr(self,'outside_branch_proposals',False):
                _, candidate = self.grasp_candidate_prevalidation_candidates[self.grasp_candidate_prevalidation_index]
                result['candidate_id']=candidate['candidate_id']
            self.grasp_candidate_prevalidation_results.append(result)
            self.grasp_candidate_prevalidation_index += 1
            self.prevalidate_next_grasp_candidate()

        def select_prevalidated_grasp_candidate(self, *, finish_forward_schedule=False) -> None:
            from .preclose_approach import eligible as preclose_eligible
            from .grasp_selection_bias import FIRST_COMPLETE, FIXED_YAWS, OUTSIDE_SCORE, complete_suffix, select_eligible_result
            selection_policy=getattr(self,'grasp_selection_policy','none')
            require_place_endpoint = bool(self.get_parameter("enable_place_endpoint_precheck").value)
            require_loaded_path = bool(self.get_parameter("enable_loaded_path_precheck").value)
            feasible = [
                result
                for result in self.grasp_candidate_prevalidation_results
                if bool(result.get("feasible"))
                and preclose_eligible(self, result)
                and grasp_candidate_clearance_eligible(
                    result, self.grasp_candidate_min_obstacle_clearance_m,
                )
                and (not require_place_endpoint or result.get("place_endpoint_valid") is True)
                and (not require_loaded_path or result.get("loaded_path_valid") is True)
            ]
            if selection_policy in (FIRST_COMPLETE,OUTSIDE_SCORE):
                feasible=[row for row in feasible if complete_suffix(row,self.private_prediction_events)]
                if finish_forward_schedule:
                    try:
                        self.reverse_approach_schedule.finish_forward(
                            self.grasp_candidate_prevalidation_results, feasible)
                    except (KeyError, ValueError) as error:
                        self.finish_failed(str(error))
                        return
                    self.continue_deferred_reverse_approaches()
                    return
                if not feasible:
                    self.finish_failed('first-complete selection: no candidate passed the full nominal suffix' if
                        selection_policy==FIRST_COMPLETE else 'outside selection: no candidate passed the full nominal suffix')
                    return
            bounded_recovery_required = False
            if not feasible and selection_policy not in FIXED_YAWS:
                planned_candidates = [
                    result
                    for result in self.grasp_candidate_prevalidation_results
                    if "score" in result and "candidate" in result
                    and preclose_eligible(self, result)
                    and grasp_candidate_clearance_eligible(
                        result, self.grasp_candidate_min_obstacle_clearance_m,
                    )
                    and (not require_place_endpoint or result.get("place_endpoint_valid") is True)
                    and (not require_loaded_path or result.get("loaded_path_valid") is True)
                ]
                margin_rejected = [
                    result
                    for result in planned_candidates
                    if float(result.get("joint_limit_margin", 0.0))
                    < self.grasp_candidate_prevalidation_min_joint_limit_margin
                ]
                if (
                    margin_rejected
                    and len(margin_rejected) == len(planned_candidates)
                    and self.grasp_candidate_prevalidation_round
                    < self.grasp_candidate_prevalidation_max_rounds
                ):
                    self.resample_grasp_candidate_prevalidation()
                    return
                if not planned_candidates:
                    reasons = "; ".join(
                        f"yaw={float(result.get('yaw_offset_deg', 0.0)):.1f}: "
                        f"{result.get('reason', 'rejected')}"
                        for result in self.grasp_candidate_prevalidation_results
                    )
                    self.finish_failed(
                        "grasp_candidate_prevalidation: no eligible reachable candidate; "
                        + reasons
                    )
                    return
                if margin_rejected and len(margin_rejected) == len(
                    planned_candidates
                ):
                    margins = ", ".join(
                        f"yaw={float(result.get('yaw_offset_deg', 0.0)):.1f}:"
                        f"{float(result.get('joint_limit_margin', 0.0)):.4f}"
                        for result in planned_candidates
                    )
                    self.finish_failed(
                        "grasp_candidate_prevalidation: all planned candidates "
                        "violate the minimum joint-limit margin after "
                        f"{self.grasp_candidate_prevalidation_round} round(s); "
                        + margins
                    )
                    return
                try:
                    selected,self.grasp_selection_audit = select_eligible_result(joint_margin_eligible_fallback_candidates(
                        planned_candidates,
                        self.grasp_candidate_prevalidation_min_joint_limit_margin,
                    ),selection_policy)
                except (ValueError,KeyError,TypeError) as error:
                    self.finish_failed('grasp selection bias: '+str(error))
                    return
                bounded_recovery_required = True
            else:
                try:
                    selected,self.grasp_selection_audit = select_eligible_result(feasible,selection_policy)
                except (ValueError,KeyError,TypeError) as error:
                    self.finish_failed('grasp selection bias: '+str(error))
                    return
            if selected is None:
                self.finish_failed('fixed upright grasp unavailable after normal prevalidation')
                return
            if getattr(self,'grip_compare_ik_prior',None) is not None:
                from .grip_compare_prior import FIELD
                prior=self.grip_compare_ik_prior
                audits=self.open_reverse_branch_audits
                if (selected['candidate']['candidate_id']!=prior['body']['candidate_id']
                        or len(audits)!=1 or audits[0].get('success') is not True
                        or audits[0].get('selected_seed_index')!=0
                        or audits[0]['attempts'][0].get(FIELD)!=prior['prior_id']):
                    self.finish_failed('grip comparison cannot move without its freshly checked seed')
                    return
            if getattr(self,'center_pad_case','none')!='none':
                from .grasp_standoff import PAD_CASE_ID
                if selected['candidate']['candidate_id']!=PAD_CASE_ID:
                    self.finish_failed('center pad comparison did not select the screened grasp')
                    return
            if getattr(self,'stopped_prefix_seeded',False) and not any(
                    a.get('success') and a['candidate_id']==selected['candidate']['candidate_id']
                    and a['selected_seed_index']==0 and a['attempts'][0].get('stopped_prefix_seed_sha256')==self.stopped_prefix_sha256
                    for a in self.open_reverse_branch_audits):
                self.finish_failed('stopped prefix: checked IK branch not selected')
                return
            self.candidate = deepcopy(selected["candidate"])
            self.prevalidated_pre_grasp_trajectory = deepcopy(
                selected.get("pre_grasp_trajectory")
            )
            self.prevalidated_pre_grasp_start_state = deepcopy(
                self.grasp_candidate_prevalidation_start_state
            )
            self.prevalidated_pre_grasp_metrics = {
                "preclose_approach_valid": selected.get('preclose_approach_valid'),
                "score": float(selected.get("score", 0.0)),
                "yaw_offset_deg": float(selected.get("yaw_offset_deg", 0.0)),
                "cartesian_fraction": float(
                    selected.get("cartesian_fraction", 0.0)
                ),
                "planner_id": str(selected.get("planner_id", self.planner_id)),
                "planning_time_s": float(selected.get("planning_time_s", 0.0)),
                "joint_path_length_rad": float(
                    selected.get("joint_path_length_rad", 0.0)
                ),
                "max_joint_step_rad": float(
                    selected.get("max_joint_step_rad", 0.0)
                ),
                "joint_path_tortuosity": float(
                    selected.get("joint_path_tortuosity", 0.0)
                ),
                "joint_limit_margin": float(
                    selected.get("joint_limit_margin", 0.0)
                ),
                "translational_manipulability": float(
                    selected.get("translational_manipulability", 0.0)
                ),
                "translational_isotropy": float(
                    selected.get("translational_isotropy", 0.0)
                ),
                "minimum_singular_value": float(
                    selected.get("minimum_singular_value", 0.0)
                ),
                "minimum_scene_clearance_m": float(
                    selected.get("minimum_scene_clearance_m", 0.0)
                ),
                "minimum_scene_clearance_point_index": int(
                    selected.get("minimum_scene_clearance_point_index", 0)
                ),
                "minimum_scene_clearance_robot_link": str(
                    selected.get("minimum_scene_clearance_robot_link", "")
                ),
                "minimum_scene_clearance_world_object": str(
                    selected.get("minimum_scene_clearance_world_object", "")
                ),
                "scene_clearance_available": bool(
                    selected.get("scene_clearance_available", False)
                ),
                "minimum_obstacle_clearance_m": float(
                    selected.get("minimum_obstacle_clearance_m", 0.0)
                ),
                "minimum_obstacle_clearance_point_index": int(
                    selected.get("minimum_obstacle_clearance_point_index", 0)
                ),
                "minimum_obstacle_clearance_robot_link": str(
                    selected.get("minimum_obstacle_clearance_robot_link", "")
                ),
                "minimum_obstacle_clearance_world_object": str(
                    selected.get("minimum_obstacle_clearance_world_object", "")
                ),
            }
            self.selected_grasp_candidate_metrics = deepcopy(
                self.prevalidated_pre_grasp_metrics
            )
            yaw_offset = float(selected["yaw_offset_deg"])
            self.active_grasp_yaw_offset_deg = yaw_offset
            self.equivalent_grasp_recovery_yaw_offsets_deg = [
                value
                for value in self.equivalent_grasp_yaw_offsets_deg
                if abs(float(value) - yaw_offset) > 1e-9
            ]
            # Keep result telemetry compact and JSON serializable.
            for result in self.grasp_candidate_prevalidation_results:
                result.pop("candidate", None)
                result.pop("pre_grasp_trajectory", None)
            self.publish_active_candidate()
            selection_step = (
                "grasp_candidate_prevalidation_fallback_selected"
                if bounded_recovery_required
                else "grasp_candidate_prevalidation_selected"
            )
            self.record_step(
                selection_step,
                True,
                (
                    f"yaw_offset_deg={yaw_offset:.1f}, score="
                    f"{float(selected['score']):.3f}, feasible="
                    f"{len(feasible)}/"
                    f"{len(self.grasp_candidate_prevalidation_results)}, "
                    f"bounded_recovery_required={str(bounded_recovery_required).lower()}"
                    f", prevalidation_round={self.grasp_candidate_prevalidation_round}"
                ),
            )
            log_message = (
                f"Selected prevalidated grasp yaw={yaw_offset:.1f}deg with "
                f"score={float(selected['score']):.3f}."
            )
            if bounded_recovery_required:
                self.get_logger().warn(
                    log_message
                    + " No candidate passed the strict direct-approach gate; "
                    "continuing with bounded collision-checked recovery."
                )
            else:
                self.get_logger().info(log_message)
            if self.stop_after_grasp_candidate_prevalidation:
                if bounded_recovery_required:
                    reason = (
                        "grasp candidate prevalidation requires bounded recovery; "
                        "no strict-feasible candidate was found"
                    )
                    self.record_step(
                        "grasp_candidate_prevalidation_complete",
                        False,
                        reason,
                    )
                    self.publish_result("FAILED", reason)
                    return
                self.record_step(
                    "grasp_candidate_prevalidation_complete",
                    True,
                    "candidate selected without physical execution",
                )
                self.publish_result(
                    "SUCCESS",
                    "",
                )
                return
            callback = self.grasp_candidate_prevalidation_next_callback
            self.grasp_candidate_prevalidation_next_callback = None
            (callback or self.prepare_gripper_for_approach)()

        def resample_grasp_candidate_prevalidation(self) -> None:
            for result in self.grasp_candidate_prevalidation_results:
                compact = grasp_candidate_report(result)
                compact["round"] = self.grasp_candidate_prevalidation_round
                self.grasp_candidate_prevalidation_history.append(compact)
            self.grasp_candidate_prevalidation_round += 1
            self.grasp_candidate_prevalidation_results = []
            self.grasp_candidate_prevalidation_index = 0
            self.grasp_candidate_cartesian_prevalidation = []
            self.grasp_candidate_cartesian_prevalidation_index = 0
            self.grasp_candidate_prevalidation_start_state = (
                self.measured_robot_state() or self.current_start_state
            )
            self.record_step(
                "grasp_candidate_prevalidation_resample",
                False,
                (
                    "all planned candidates were too close to a joint limit; "
                    f"round={self.grasp_candidate_prevalidation_round}/"
                    f"{self.grasp_candidate_prevalidation_max_rounds}"
                ),
            )
            self.get_logger().warn(
                "Resampling grasp candidate IK branches because every planned "
                "contact path violated the joint-limit margin."
            )
            self.schedule_grasp_candidate_prevalidation(
                self.prevalidate_next_grasp_candidate
            )

        def after_gripper_prepared(self) -> None:
            if self.diagnose_direct_path_to_pre_grasp:
                self.diagnose_direct_path()
                return
            self.plan_to_pre_grasp()

        def diagnose_direct_path(self) -> None:
            if self.candidate is None:
                self.finish_failed("direct_path_diagnostic: candidate missing")
                return
            target_pose = self.candidate.get("pre_grasp_pose")
            if not isinstance(target_pose, dict):
                self.finish_failed("direct_path_diagnostic: pre_grasp_pose missing")
                return
            request = self.make_cartesian_request(target_pose, self.cartesian_max_step)
            request.avoid_collisions = True
            self.get_logger().info(
                "Diagnosing collision-aware direct Cartesian path to pre_grasp."
            )
            future = self.cartesian_client.call_async(request)
            future.add_done_callback(self.on_direct_path_diagnostic)

        def on_direct_path_diagnostic(self, future) -> None:
            try:
                response = future.result()
            except Exception as exc:
                self.record_step("direct_path_obstacle_diagnostic", False, str(exc))
                self.finish_failed(f"direct_path_obstacle_diagnostic: {exc}")
                return
            error_code = int(response.error_code.val)
            self.direct_path_fraction = float(response.fraction)
            if error_code != 1:
                reason = (
                    f"collision_checked_fraction={self.direct_path_fraction:.3f}, "
                    f"moveit_error_code={error_code}"
                )
                self.record_step("direct_path_obstacle_diagnostic", False, reason)
                self.finish_failed(f"direct_path_obstacle_diagnostic: {reason}")
                return
            if self.candidate is None:
                self.finish_failed("direct_path_obstacle_diagnostic: candidate missing")
                return
            target_pose = self.candidate.get("pre_grasp_pose")
            if not isinstance(target_pose, dict):
                self.finish_failed("direct_path_obstacle_diagnostic: pre_grasp_pose missing")
                return
            unchecked_request = self.make_cartesian_request(
                target_pose,
                self.cartesian_max_step,
            )
            unchecked_request.avoid_collisions = False
            unchecked_future = self.cartesian_client.call_async(unchecked_request)
            unchecked_future.add_done_callback(self.on_unchecked_direct_path_diagnostic)

        def on_unchecked_direct_path_diagnostic(self, future) -> None:
            try:
                response = future.result()
            except Exception as exc:
                self.record_step("direct_path_obstacle_diagnostic", False, str(exc))
                self.finish_failed(f"direct_path_obstacle_diagnostic: {exc}")
                return
            error_code = int(response.error_code.val)
            self.direct_path_unchecked_fraction = float(response.fraction)
            collision_checked_blocked = (
                self.direct_path_fraction is not None
                and self.direct_path_fraction < self.direct_path_blocked_fraction_threshold
            )
            unchecked_reachable = (
                self.direct_path_unchecked_fraction
                >= self.direct_path_blocked_fraction_threshold
            )
            self.direct_path_blocked = (
                error_code == 1 and collision_checked_blocked and unchecked_reachable
            )
            reason = (
                f"collision_checked_fraction={self.direct_path_fraction:.3f}, "
                f"unchecked_fraction={self.direct_path_unchecked_fraction:.3f}, "
                f"collision_blocked={str(self.direct_path_blocked).lower()}, "
                f"threshold={self.direct_path_blocked_fraction_threshold:.3f}, "
                f"moveit_error_code={error_code}"
            )
            self.record_step(
                "direct_path_obstacle_diagnostic",
                error_code == 1,
                reason,
            )
            if error_code != 1:
                self.finish_failed(f"direct_path_obstacle_diagnostic: {reason}")
                return
            if self.require_direct_path_blocked and not self.direct_path_blocked:
                self.finish_failed(
                    "challenge scene invalid: direct path was not specifically blocked by collision; "
                    + reason
                )
                return
            self.plan_to_pre_grasp()

        def plan_to_pre_grasp(self) -> None:
            if self.prevalidated_pre_grasp_trajectory is not None:
                trajectory = self.prevalidated_pre_grasp_trajectory
                display_start_state = self.prevalidated_pre_grasp_start_state
                metrics = self.prevalidated_pre_grasp_metrics or {}
                self.prevalidated_pre_grasp_trajectory = None
                self.prevalidated_pre_grasp_start_state = None
                self.prevalidated_pre_grasp_metrics = None
                end_state = self.end_state_from_trajectory(trajectory)
                if end_state is None:
                    self.record_step(
                        "ompl_to_pre_grasp",
                        False,
                        "prevalidated trajectory has no joint endpoint",
                    )
                    self.finish_failed(
                        "ompl_to_pre_grasp: prevalidated trajectory has no joint endpoint"
                    )
                    return
                self.current_start_state = end_state
                self.ompl_metrics.append(
                    {
                        "step": "ompl_to_pre_grasp",
                        "planner_id": str(metrics.get("planner_id", self.planner_id)),
                        "planning_time_s": float(
                            metrics.get("planning_time_s", 0.0)
                        ),
                        "joint_path_length_rad": float(
                            metrics.get("joint_path_length_rad", 0.0)
                        ),
                        "trajectory_points": len(
                            trajectory.joint_trajectory.points
                        ),
                        "joint_limit_margin": float(
                            metrics.get("joint_limit_margin", 0.0)
                        ),
                        "prevalidated": True,
                    }
                )
                self.get_logger().info(
                    "Executing the exact pre-grasp trajectory selected by "
                    "candidate prevalidation."
                )
                self.handle_successful_trajectory(
                    "ompl_to_pre_grasp",
                    "pre_grasp_pose",
                    trajectory,
                    "prevalidated_trajectory",
                    self.after_pre_grasp,
                    display_start_state,
                    self.plan_to_pre_grasp,
                )
                return
            self.plan_ompl_step(
                "ompl_to_pre_grasp",
                "pre_grasp_pose",
                self.after_pre_grasp,
                constrain_orientation=True,
            )

        def requires_joint_state_before_start(self) -> bool:
            return (
                self.execute_trajectories
                and not self.visualize_only_execution
                and self.fail_on_start_state_mismatch
            )

        def check_joint_state_wait_timeout(self) -> None:
            if not self.waiting_for_joint_state:
                return
            if self.latest_joint_state is not None and self.pending_candidate is not None:
                candidate = self.pending_candidate
                self.pending_candidate = None
                self.waiting_for_joint_state = False
                self.joint_state_wait_started_ns = None
                self.stop_joint_state_wait_timer()
                self.start_pipeline(candidate)
                return
            if self.joint_state_wait_started_ns is None:
                self.joint_state_wait_started_ns = self.get_clock().now().nanoseconds
            elapsed_s = (self.get_clock().now().nanoseconds - self.joint_state_wait_started_ns) / 1e9
            if elapsed_s >= self.joint_state_wait_timeout_s:
                self.pending_candidate = None
                self.waiting_for_joint_state = False
                self.joint_state_wait_started_ns = None
                self.stop_joint_state_wait_timer()
                self.publish_result(
                    "FAILED",
                    f"/joint_states unavailable after {self.joint_state_wait_timeout_s:.1f}s",
                )

        def stop_joint_state_wait_timer(self) -> None:
            if self.joint_state_wait_timer is not None:
                self.joint_state_wait_timer.cancel()
                self.joint_state_wait_timer = None

        def plan_reset_to_home(self) -> None:
            goal = MoveGroup.Goal()
            goal.request = self.make_home_motion_plan_request()
            goal.planning_options = self.make_planning_options()

            self.get_logger().info("Planning reset_to_home before execution pipeline.")
            future = self.move_client.send_goal_async(goal)
            future.add_done_callback(self.on_reset_goal_response)

        def on_reset_goal_response(self, future) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.record_step("reset_to_home", False, "goal rejected")
                self.finish_failed("reset_to_home: goal rejected")
                return
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.on_reset_result)

        def on_reset_result(self, future) -> None:
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code.val)
            success = result_wrapper.status == GoalStatus.STATUS_SUCCEEDED and error_code == 1
            if not success:
                reason = f"action_status={result_wrapper.status}, moveit_error_code={error_code}"
                self.record_step("reset_to_home", False, reason)
                self.finish_failed(f"reset_to_home: {reason}")
                return

            trajectory = result_wrapper.result.planned_trajectory
            display_start_state = getattr(result_wrapper.result, "trajectory_start", None)
            self.current_start_state = self.end_state_from_trajectory(trajectory)
            if self.current_start_state is None:
                self.record_step("reset_to_home", False, "planned trajectory has no joint endpoint")
                self.finish_failed("reset_to_home: planned trajectory has no joint endpoint")
                return

            self.handle_successful_trajectory(
                "reset_to_home",
                None,
                trajectory,
                "",
                self.after_reset_to_home,
                display_start_state,
            )

        def after_reset_to_home(self) -> None:
            self.current_start_state = None
            self.begin_grasp_candidate_prevalidation()

        def plan_ompl_step(
            self,
            step_name: str,
            pose_key: str,
            next_callback,
            constrain_orientation: bool = False,
            orientation_tolerance: Optional[float] = None,
            planner_id_override: Optional[str] = None,
        ) -> None:
            if self.candidate is None:
                self.finish_failed("candidate missing")
                return
            pose_data = self.candidate.get(pose_key)
            if pose_data is None:
                self.finish_failed(f"{pose_key} missing")
                return

            active_planner_id = planner_id_override or self.planner_ids[0]
            goal = MoveGroup.Goal()
            goal.request = self.make_motion_plan_request(
                self.to_pose_stamped(pose_data),
                self.current_start_state,
                constrain_orientation=constrain_orientation,
                planner_id=active_planner_id,
                orientation_tolerance=orientation_tolerance,
            )
            goal.planning_options = self.make_ompl_planning_options()

            if getattr(self, "enable_dynamic_replanning", False):
                from .dynamic_recovery import admit_dynamic_plan
                if not admit_dynamic_plan(
                    self, step_name, goal.request.allowed_planning_time,
                    os.environ.get("PANDA_DYNAMIC_DEADLINE"), time.monotonic(),
                ):
                    return
            self.get_logger().info(
                f"Planning {step_name} -> {pose_key} with {active_planner_id}."
            )
            future = self.move_client.send_goal_async(goal)
            future.add_done_callback(
                lambda done_future: self.on_ompl_goal_response(
                    done_future,
                    step_name,
                    pose_key,
                    next_callback,
                    constrain_orientation,
                    0,
                    orientation_tolerance,
                    planner_id_override,
                )
            )

        def retry_ompl_step(
            self,
            step_name: str,
            pose_key: str,
            next_callback,
            constrain_orientation: bool,
            planner_index: int,
            orientation_tolerance: Optional[float] = None,
            planner_id_override: Optional[str] = None,
        ) -> None:
            if self.candidate is None:
                self.finish_failed("candidate missing")
                return
            pose_data = self.candidate.get(pose_key)
            if pose_data is None:
                self.finish_failed(f"{pose_key} missing")
                return

            planner_id = planner_id_override or self.planner_ids[planner_index]
            goal = MoveGroup.Goal()
            goal.request = self.make_motion_plan_request(
                self.to_pose_stamped(pose_data),
                self.current_start_state,
                constrain_orientation=constrain_orientation,
                planner_id=planner_id,
                orientation_tolerance=orientation_tolerance,
            )
            goal.planning_options = self.make_ompl_planning_options()
            if getattr(self, "enable_dynamic_replanning", False):
                from .dynamic_recovery import admit_dynamic_plan
                if not admit_dynamic_plan(
                    self, step_name, goal.request.allowed_planning_time,
                    os.environ.get("PANDA_DYNAMIC_DEADLINE"), time.monotonic(),
                ):
                    return
            self.get_logger().warn(f"Retrying {step_name} -> {pose_key} with {planner_id}.")
            future = self.move_client.send_goal_async(goal)
            future.add_done_callback(
                lambda done_future: self.on_ompl_goal_response(
                    done_future,
                    step_name,
                    pose_key,
                    next_callback,
                    constrain_orientation,
                    planner_index,
                    orientation_tolerance,
                    planner_id_override,
                )
            )

        def on_ompl_goal_response(
            self,
            future,
            step_name: str,
            pose_key: str,
            next_callback,
            constrain_orientation: bool,
            planner_index: int,
            orientation_tolerance: Optional[float],
            planner_id_override: Optional[str],
        ) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.record_step(step_name, False, "goal rejected")
                self.finish_failed(f"{step_name} goal rejected")
                return
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda done_future: self.on_ompl_result(
                    done_future,
                    step_name,
                    pose_key,
                    next_callback,
                    constrain_orientation,
                    planner_index,
                    orientation_tolerance,
                    planner_id_override,
                )
            )

        def on_ompl_result(
            self,
            future,
            step_name: str,
            pose_key: str,
            next_callback,
            constrain_orientation: bool,
            planner_index: int,
            orientation_tolerance: Optional[float],
            planner_id_override: Optional[str],
        ) -> None:
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code.val)
            success = result_wrapper.status == GoalStatus.STATUS_SUCCEEDED and error_code == 1
            if not success:
                planner_id = planner_id_override or self.planner_ids[planner_index]
                reason = (
                    f"planner_id={planner_id}, "
                    f"action_status={result_wrapper.status}, moveit_error_code={error_code}"
                )
                retry_key = f"{step_name}:{planner_id}"
                invalid_plan_retry_count = self.ompl_invalid_plan_retry_counts.get(
                    retry_key,
                    0,
                )
                # INVALID_MOTION_PLAN means MoveIt rejected the sampled path before
                # execution. A bounded replan is safe and gives stochastic planners
                # another chance without weakening collision validation.
                if (
                    error_code == -2
                    and invalid_plan_retry_count < self.ompl_invalid_plan_retries
                ):
                    invalid_plan_retry_count += 1
                    self.ompl_invalid_plan_retry_counts[retry_key] = (
                        invalid_plan_retry_count
                    )
                    self.record_step(
                        f"{step_name}_invalid_plan_replan",
                        False,
                        (
                            f"{reason}, retry={invalid_plan_retry_count}/"
                            f"{self.ompl_invalid_plan_retries}"
                        ),
                    )
                    self.get_logger().warn(
                        f"{step_name} returned INVALID_MOTION_PLAN; replanning with "
                        f"{planner_id} ({invalid_plan_retry_count}/"
                        f"{self.ompl_invalid_plan_retries})."
                    )
                    self.retry_ompl_step(
                        step_name,
                        pose_key,
                        next_callback,
                        constrain_orientation,
                        planner_index,
                        orientation_tolerance,
                        planner_id_override,
                    )
                    return
                recovery_steps = {
                    "ompl_to_pre_grasp_alignment_staging",
                    "ompl_to_strict_pre_grasp",
                    "ompl_to_approach_recovery",
                    "ompl_to_equivalent_grasp_staging",
                    "ompl_to_equivalent_grasp_pre_grasp",
                }
                recovery_suffix = (
                    (
                        f"orientation={self.equivalent_grasp_attempt_count}:"
                        f"approach={self.approach_recovery_attempt_count}"
                    )
                    if step_name == "ompl_to_approach_recovery"
                    else f"orientation={self.equivalent_grasp_attempt_count}"
                )
                recovery_retry_key = (
                    f"{step_name}:{planner_id}:{recovery_suffix}"
                )
                recovery_retry_count = self.recovery_ompl_retry_counts.get(
                    recovery_retry_key,
                    0,
                )
                if (
                    step_name in recovery_steps
                    and error_code == 99999
                    and recovery_retry_count < self.recovery_ompl_retries
                ):
                    recovery_retry_count += 1
                    self.recovery_ompl_retry_counts[recovery_retry_key] = (
                        recovery_retry_count
                    )
                    self.record_step(
                        f"{step_name}_replan",
                        False,
                        (
                            f"{reason}, retry={recovery_retry_count}/"
                            f"{self.recovery_ompl_retries}"
                        ),
                    )
                    self.retry_ompl_step(
                        step_name,
                        pose_key,
                        next_callback,
                        constrain_orientation,
                        planner_index,
                        orientation_tolerance,
                        planner_id_override,
                    )
                    return
                if (
                    step_name == "ompl_to_approach_recovery"
                    and self.has_approach_recovery_candidate()
                ):
                    ratio_text = (
                        "unknown"
                        if self.active_approach_recovery_ratio is None
                        else f"{self.active_approach_recovery_ratio:.2f}"
                    )
                    self.record_step(
                        "ompl_to_approach_recovery_candidate_failed",
                        False,
                        f"{reason}, ratio={ratio_text}",
                    )
                    self.plan_approach_recovery()
                    return
                if (
                    planner_id_override is None
                    and planner_index + 1 < len(self.planner_ids)
                ):
                    self.record_step(f"{step_name}_planner_fallback", False, reason)
                    self.retry_ompl_step(
                        step_name,
                        pose_key,
                        next_callback,
                        constrain_orientation,
                        planner_index + 1,
                        orientation_tolerance,
                        planner_id_override,
                    )
                    return
                if (
                    step_name in {
                        "ompl_to_pre_grasp_alignment_staging",
                        "ompl_to_strict_pre_grasp",
                        "ompl_to_approach_recovery",
                        "ompl_to_equivalent_grasp_staging",
                        "ompl_to_equivalent_grasp_pre_grasp",
                    }
                    and self.has_equivalent_grasp_orientation()
                ):
                    self.record_step(
                        "equivalent_grasp_orientation_triggered",
                        False,
                        f"{step_name}: {reason}",
                    )
                    self.plan_equivalent_grasp_orientation()
                    return
                if step_name == "ompl_to_pre_grasp" and not self.pre_grasp_fallback_used:
                    self.pre_grasp_fallback_used = True
                    self.record_step("ompl_to_pre_grasp_orientation_fallback", False, reason)
                    self.get_logger().warn(
                        "ompl_to_pre_grasp failed with orientation constraint; retrying position-only."
                    )
                    self.plan_ompl_step(
                        "ompl_to_pre_grasp",
                        "pre_grasp_pose",
                        self.after_pre_grasp,
                        constrain_orientation=False,
                    )
                    return
                if (
                    self.execute_trajectories
                    and not self.use_fixed_home_start
                    and step_name == "ompl_to_pre_grasp"
                    and not self.home_diagnostic_used
                ):
                    self.home_diagnostic_used = True
                    self.record_step("ompl_to_pre_grasp", False, reason)
                    self.plan_fixed_home_pre_grasp_diagnostic(reason)
                    return
                self.record_step(step_name, False, reason)
                self.finish_failed(f"{step_name}: {reason}")
                return

            trajectory = result_wrapper.result.planned_trajectory
            planner_id = planner_id_override or self.planner_ids[planner_index]
            position_rows = [
                [float(value) for value in point.positions]
                for point in trajectory.joint_trajectory.points
            ]
            self.ompl_metrics.append(
                {
                    "step": step_name,
                    "planner_id": planner_id,
                    "planning_time_s": float(
                        getattr(result_wrapper.result, "planning_time", 0.0)
                    ),
                    "joint_path_length_rad": joint_path_length(position_rows),
                    "trajectory_points": len(position_rows),
                }
            )
            display_start_state = getattr(result_wrapper.result, "trajectory_start", None)
            self.current_start_state = self.end_state_from_trajectory(trajectory)
            if self.current_start_state is None:
                self.record_step(step_name, False, "planned trajectory has no joint endpoint")
                self.finish_failed(f"{step_name}: planned trajectory has no joint endpoint")
                return

            if self.ompl_was_executed_by_move_group():
                self.record_step(step_name, True, "move_group_executed")
                if display_start_state is not None:
                    self.publish_display_trajectory(display_start_state, trajectory)
                self.publish_demo_state(step_name, pose_key, "executed")
                next_callback()
                return

            replan_callback = lambda: self.retry_ompl_step(
                step_name,
                pose_key,
                next_callback,
                constrain_orientation,
                planner_index,
                orientation_tolerance,
                planner_id_override,
            )
            if (
                step_name == "ompl_to_pre_grasp"
                and self.enable_grasp_candidate_prevalidation
                and self.enable_dynamic_replanning
            ):
                replan_callback = (
                    self.prevalidate_grasp_candidates_after_dynamic_replan
                )

            self.handle_successful_trajectory(
                step_name,
                pose_key,
                trajectory,
                "",
                next_callback,
                display_start_state,
                replan_callback,
            )

        def prevalidate_grasp_candidates_after_dynamic_replan(self) -> None:
            if self.base_candidate is None:
                self.finish_failed(
                    "dynamic grasp candidate prevalidation: base candidate missing"
                )
                return
            self.candidate = deepcopy(self.base_candidate)
            self.pre_grasp_fallback_used = False
            self.home_diagnostic_used = False
            self.approach_recovery_used = False
            self.approach_recovery_attempt_count = 0
            self.active_approach_recovery_ratio = None
            self.pre_grasp_alignment_recovery_used = False
            self.pre_grasp_alignment_prefix_attempt_count = 0
            self.contact_prefix_attempt_counts = {}
            self.cartesian_retry_used = {}
            self.cartesian_timing_retry_counts = {}
            self.equivalent_grasp_attempt_count = 0
            self.active_grasp_yaw_offset_deg = 0.0
            self.equivalent_grasp_recovery_yaw_offsets_deg = list(
                self.equivalent_grasp_yaw_offsets_deg
            )
            # Keep the verified post-cancel seed through candidate re-evaluation.
            self.publish_active_candidate()
            self.record_step(
                "grasp_candidate_prevalidation_triggered",
                True,
                (
                    "updated PlanningScene after dynamic cancellation, "
                    f"replan={self.dynamic_replan_count}/"
                    f"{self.maximum_dynamic_replans}"
                ),
            )
            self.begin_grasp_candidate_prevalidation(
                self.plan_prevalidated_dynamic_grasp
            )

        def plan_prevalidated_dynamic_grasp(self) -> None:
            self.plan_ompl_step(
                "ompl_to_pre_grasp",
                "pre_grasp_pose",
                self.after_pre_grasp,
                constrain_orientation=True,
                orientation_tolerance=self.pre_grasp_orientation_tolerance,
                planner_id_override=self.recovery_planner_id,
            )

        def plan_fixed_home_pre_grasp_diagnostic(self, original_reason: str) -> None:
            if self.candidate is None:
                self.finish_failed(f"ompl_to_pre_grasp: {original_reason}")
                return
            pose_data = self.candidate.get("pre_grasp_pose")
            if pose_data is None:
                self.finish_failed(f"ompl_to_pre_grasp: {original_reason}; pre_grasp_pose missing")
                return

            planner_id = self.planner_ids[0]
            goal = MoveGroup.Goal()
            goal.request = self.make_motion_plan_request(
                self.to_pose_stamped(pose_data),
                self.fixed_home_state(),
                constrain_orientation=False,
                planner_id=planner_id,
            )
            goal.planning_options = self.make_planning_options()
            self.get_logger().warn(
                "Current-state pre-grasp planning failed; running fixed-home diagnostic plan-only request."
            )
            future = self.move_client.send_goal_async(goal)
            future.add_done_callback(
                lambda done_future: self.on_fixed_home_diagnostic_goal_response(
                    done_future,
                    original_reason,
                    planner_id,
                )
            )

        def on_fixed_home_diagnostic_goal_response(
            self,
            future,
            original_reason: str,
            planner_id: str,
        ) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                reason = self.current_home_delta_summary()
                self.record_step(
                    "diagnostic_fixed_home_to_pre_grasp",
                    False,
                    f"goal rejected, {reason}",
                )
                self.finish_failed(
                    f"ompl_to_pre_grasp current-state failed: {original_reason}; "
                    f"fixed-home diagnostic goal rejected; {reason}"
                )
                return
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda done_future: self.on_fixed_home_diagnostic_result(
                    done_future,
                    original_reason,
                    planner_id,
                )
            )

        def on_fixed_home_diagnostic_result(
            self,
            future,
            original_reason: str,
            planner_id: str,
        ) -> None:
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code.val)
            success = result_wrapper.status == GoalStatus.STATUS_SUCCEEDED and error_code == 1
            diagnostic_status = (
                f"planner_id={planner_id}, action_status={result_wrapper.status}, "
                f"moveit_error_code={error_code}, {self.current_home_delta_summary()}"
            )
            self.record_step(
                "diagnostic_fixed_home_to_pre_grasp",
                success,
                diagnostic_status,
            )
            if success:
                self.finish_failed(
                    "ompl_to_pre_grasp current-state planning failed, "
                    "but fixed-home diagnostic planning succeeded; "
                    f"current robot state is likely not a good execution start. "
                    f"original={original_reason}; {diagnostic_status}"
                )
                return
            self.finish_failed(
                "ompl_to_pre_grasp failed from current state and fixed-home diagnostic also failed; "
                f"original={original_reason}; diagnostic={diagnostic_status}"
            )

        def after_pre_grasp(self) -> None:
            self.with_payload_contacts('APPROACH_WORLD', self.after_pre_grasp_contact)

        def after_pre_grasp_contact(self) -> None:
            self.plan_cartesian_step(
                "cartesian_pre_grasp_alignment",
                "pre_grasp_pose",
                self.after_pre_grasp_alignment,
            )

        def after_pre_grasp_alignment(self) -> None:
            if self.approach_scene_settle_s > 0.0:
                if self.approach_scene_settle_timer is not None:
                    self.approach_scene_settle_timer.cancel()
                self.approach_scene_settle_timer = self.create_timer(
                    self.approach_scene_settle_s,
                    self.after_approach_scene_settle,
                )
                return
            self.after_approach_scene_settle()

        def after_approach_scene_settle(self) -> None:
            if self.approach_scene_settle_timer is not None:
                self.approach_scene_settle_timer.cancel()
                self.approach_scene_settle_timer = None
            self.plan_cartesian_step("cartesian_approach", "grasp_pose", self.after_grasp)

        def after_grasp(self) -> None:
            attempts = getattr(self, 'payload_recovery_attempts', [])
            if attempts and attempts[-1]['state'] == 'REPROBING':
                attempts[-1]['reapproach_step_index'] = len(self.steps)-1
                from .preclose_approach import required
                if required(self):
                    try:
                        index = attempts[-1]['preclose_check_index']
                        check = self.recovery_preclose_approach_checks[index]
                        if check['success'] is not True or check['attempt'] != attempts[-1]['attempt']:
                            raise ValueError('recovery approach lacks its planned-open admission')
                        check['motion_step_index'] = len(self.steps)-1
                    except (ValueError, KeyError, IndexError, TypeError) as error:
                        self.finish_failed('planned-open recovery: '+str(error))
                        return
            # A new arm approach gets its own local gripper retry budget. A
            # same-pose gripper retry calls run_gripper_step() directly.
            self.gripper_close_in_place_retry_count = 0
            if self.enable_physical_grasp_verification:
                translation = self.current_target_translation()
                if translation is None:
                    self.finish_failed("preclose_target_stability: target pose unavailable")
                    return
                drift = translation_distance(translation)
                if drift > self.grasp_preclose_max_target_drift_m:
                    reason = (
                        f"target_drift={drift:.4f}m exceeds "
                        f"{self.grasp_preclose_max_target_drift_m:.4f}m"
                    )
                    self.record_step("preclose_target_stability", False, reason)
                    if getattr(self, 'payload_recovery_policy', 'none') != 'none':
                        self.finish_failed('shared failed-lift recovery does not declare preclose drift retries: '+reason)
                        return
                    if (
                        self.preclose_recenter_retry_count
                        >= self.preclose_recenter_max_retries
                    ):
                        self.finish_failed(f"preclose_target_stability failed: {reason}")
                        return
                    self.preclose_recenter_retry_count += 1
                    self.after_grasp_recovery_open()
                    return
                self.record_step(
                    "preclose_target_stability",
                    True,
                    f"target_drift={drift:.4f}m",
                )
            if self.enable_tactile_grasp_supervision:
                self.last_target_contact_ns = {"left": None, "right": None}
                self.latest_tactile_target_collisions = {"left": [], "right": []}
            self.run_gripper_step(
                "gripper_closed",
                self.gripper_closed_position,
                "grasp_pose",
                self.after_gripper_closed,
            )

        def after_gripper_closed(self) -> None:
            if self.enable_tactile_grasp_supervision:
                if self.tactile_contact_settle_timer is not None:
                    self.tactile_contact_settle_timer.cancel()
                self.tactile_contact_settle_timer = self.create_timer(
                    self.tactile_contact_settle_s,
                    self.evaluate_tactile_grasp,
                )
                return
            self.continue_after_tactile_grasp()

        def on_target_object_contacts(self, message: Contacts) -> None:
            now_ns = self.get_clock().now().nanoseconds
            for side, token in self.tactile_finger_tokens.items():
                names = matching_contact_collision_names(message, token)
                self.latest_tactile_target_collisions[side] = names
                if names:
                    self.last_target_contact_ns[side] = now_ns
            measurements = getattr(self, 'payload_recovery_measurements', None)
            if measurements is not None:
                try:
                    measurements.observe_contacts(self.latest_tactile_target_collisions['left'],
                                                  self.latest_tactile_target_collisions['right'], time.monotonic())
                except (ValueError, TypeError, KeyError) as error:
                    if self.active:
                        self.finish_failed(f'payload recovery contact measurement: {error}')

        def tactile_contact_status(self) -> Tuple[bool, str]:
            now_ns = self.get_clock().now().nanoseconds
            success = bilateral_contact_is_recent(
                self.last_target_contact_ns,
                now_ns,
                self.tactile_contact_max_age_s,
            )
            details = []
            for side in ("left", "right"):
                timestamp = self.last_target_contact_ns.get(side)
                age_text = "never"
                if timestamp is not None:
                    age_text = f"{max(0, now_ns - timestamp) / 1e9:.3f}s"
                names = self.latest_tactile_target_collisions.get(side, [])
                details.append(
                    f"{side}=target_contact:{bool(names)},age:{age_text}"
                )
            return success, "; ".join(details)

        def evaluate_tactile_grasp(self) -> None:
            if self.tactile_contact_settle_timer is not None:
                self.tactile_contact_settle_timer.cancel()
                self.tactile_contact_settle_timer = None
            success, reason = self.tactile_contact_status()
            self.record_step("tactile_grasp_check", success, reason)
            if success:
                self.tactile_grasp_verified = True
                self.continue_after_tactile_grasp()
                return
            if self.grasp_probe_retry_count >= self.grasp_probe_max_retries:
                self.finish_failed(f"tactile_grasp_check failed after retries: {reason}")
                return
            if getattr(self, 'payload_recovery_policy', 'none') != 'none':
                self.finish_failed('shared recovery requires an actual failed lift; tactile-only retry is not declared')
                return
            self.grasp_probe_retry_count += 1
            self.run_gripper_step(
                "gripper_recovery_open",
                self.gripper_open_position,
                None,
                self.after_grasp_recovery_open,
            )

        def continue_after_tactile_grasp(self) -> None:
            self.with_payload_contacts('ATTACHED_LIFT', self.continue_after_tactile_grasp_contact)

        def continue_after_tactile_grasp_contact(self) -> None:
            self.publish_demo_state("object_attached", "grasp_pose", "visualized")
            if self.object_attach_scene_settle_s > 0.0:
                if self.object_attach_scene_settle_timer is not None:
                    self.object_attach_scene_settle_timer.cancel()
                self.object_attach_scene_settle_timer = self.create_timer(
                    self.object_attach_scene_settle_s,
                    self.after_object_attach_scene_settle,
                )
                return
            self.after_object_attach_scene_settle()

        def after_object_attach_scene_settle(self) -> None:
            if self.object_attach_scene_settle_timer is not None:
                self.object_attach_scene_settle_timer.cancel()
                self.object_attach_scene_settle_timer = None
            if self.enable_physical_grasp_verification:
                self.start_grasp_probe()
                return
            self.plan_cartesian_step("cartesian_lift", "lift_pose", self.after_lift)

        def on_acquired_target_pose(self, message: TransformStamped) -> None:
            self.loaded_transfer_pose_receipts.push_transform(message,self.get_clock().now().nanoseconds,time.monotonic())

        def on_physical_target_pose(self, message: Pose) -> None:
            if getattr(self,'outside_branch_proposals',False):
                self.outside_pose_receipt=(time.monotonic(),[getattr(message.orientation,k) for k in 'xyzw'])
            measurements = getattr(self, 'payload_recovery_measurements', None)
            receipts=(getattr(self,'loaded_transfer_pose_receipts',None)
                      if getattr(self,'loaded_transfer_pose_clock','receipt')=='receipt' else None)
            if measurements is not None or receipts is not None:
                value=dict(frame_id='world',
                    position=dict(x=float(message.position.x), y=float(message.position.y), z=float(message.position.z)),
                    orientation=dict(x=float(message.orientation.x), y=float(message.orientation.y),
                                     z=float(message.orientation.z), w=float(message.orientation.w)))
                received=time.monotonic()
                if receipts is not None:
                    try:receipts.push(value,self.get_clock().now().nanoseconds,received)
                    except (ValueError,TypeError,AttributeError):receipts.rows.clear()
                try:
                    if measurements is not None:measurements.observe_pose(value,received)
                except (ValueError, TypeError, AttributeError) as error:
                    if self.active:
                        self.finish_failed(f'payload recovery pose measurement: {error}')
                    return
            pose = (
                float(message.position.x),
                float(message.position.y),
                float(message.position.z),
            )
            self.latest_physical_target_pose = pose
            if self.physical_target_reference_pose is None:
                self.physical_target_reference_pose = pose

        def start_grasp_probe(self) -> None:
            if self.candidate is None or self.latest_physical_target_pose is None:
                self.finish_failed("physical_grasp_check: target pose unavailable")
                return
            grasp_pose = self.candidate.get("grasp_pose")
            if not isinstance(grasp_pose, dict):
                self.finish_failed("physical_grasp_check: grasp_pose unavailable")
                return
            self.grasp_probe_initial_z = self.latest_physical_target_pose[2]
            if getattr(self, 'payload_recovery_policy', 'none') != 'none':
                self.grasp_probe_started_monotonic_s = time.monotonic()
                samples = self.payload_recovery_measurements.samples
                if not samples or not 0. <= self.grasp_probe_started_monotonic_s-samples[-1]['received_monotonic_s'] <= .15:
                    self.finish_failed('shared recovery probe start lacks fresh measured world pose')
                    return
                self.grasp_probe_initial_sample = deepcopy(samples[-1])
            probe_pose = {
                "frame_id": grasp_pose["frame_id"],
                "position": dict(grasp_pose["position"]),
                "orientation": dict(grasp_pose["orientation"]),
            }
            probe_pose["position"]["z"] = (
                float(probe_pose["position"]["z"]) + self.grasp_probe_lift_m
            )
            self.candidate["grasp_probe_pose"] = probe_pose
            self.plan_cartesian_step(
                "cartesian_grasp_probe",
                "grasp_probe_pose",
                self.after_grasp_probe_motion,
            )

        def after_grasp_probe_motion(self) -> None:
            if self.grasp_probe_timer is not None:
                self.grasp_probe_timer.cancel()
            self.grasp_probe_timer = self.create_timer(
                self.grasp_probe_settle_s,
                self.evaluate_grasp_probe_once,
            )

        def evaluate_grasp_probe_once(self) -> None:
            if self.grasp_probe_timer is not None:
                self.grasp_probe_timer.cancel()
                self.grasp_probe_timer = None
            initial_z = self.grasp_probe_initial_z
            current_z = (
                self.latest_physical_target_pose[2]
                if self.latest_physical_target_pose is not None
                else None
            )
            delta = None if initial_z is None or current_z is None else current_z - initial_z
            probe_report = None
            if getattr(self, 'payload_recovery_policy', 'none') != 'none':
                try:
                    probe_report = probe_measurement(self.grasp_probe_initial_sample,
                        self.payload_recovery_measurements.samples[-1], self.grasp_probe_started_monotonic_s,
                        time.monotonic(), self.grasp_probe_min_object_lift_m)
                    initial_z, current_z = probe_report['initial_z'], probe_report['current_z']
                    delta = current_z-initial_z
                    self.payload_probe_observations.append(dict(attempt=len(self.payload_recovery_attempts),
                        success=delta >= self.grasp_probe_min_object_lift_m, measurement=deepcopy(probe_report)))
                except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
                    self.finish_failed(f'shared recovery probe measurement: {error}')
                    return
            if physical_grasp_verified(
                initial_z,
                current_z,
                self.grasp_probe_min_object_lift_m,
            ):
                attempts = getattr(self, 'payload_recovery_attempts', [])
                if attempts and attempts[-1]['state'] == 'REPROBING':
                    attempts[-1].update(state='RECOVERED', recovered_probe=probe_report)
                self.record_step(
                    "physical_grasp_check",
                    True,
                    f"object_lift_delta={delta:.4f}m",
                )
                if getattr(self,'owned_attachment_calibration_policy','none')!='none':
                    self.start_owned_attachment_calibration(dict(initial_z=initial_z,current_z=current_z,
                        delta_m=delta,minimum_lift_m=self.grasp_probe_min_object_lift_m),
                        lambda: self.plan_cartesian_step("cartesian_lift","lift_pose",self.after_lift))
                else:
                    if not self.calibrate_physical_object_in_hand_pose():
                        return
                    self.plan_cartesian_step("cartesian_lift", "lift_pose", self.after_lift)
                return

            reason = "target pose unavailable" if delta is None else f"object_lift_delta={delta:.4f}m"
            self.record_step("physical_grasp_check", False, reason)
            if getattr(self, 'payload_recovery_policy', 'none') != 'none':
                if delta is None:
                    self.finish_failed('shared recovery requires a measured failed lift, not missing target feedback')
                    return
                if self.payload_recovery_attempts and self.payload_recovery_attempts[-1]['state'] == 'REPROBING':
                    self.payload_recovery_attempts[-1].update(state='RETRY_FAILED', retry_failed_probe=probe_report)
                if len(self.payload_recovery_attempts) >= self.effective_recovery_attempt_limit:
                    self.finish_failed(f'physical_grasp_check exhausted declared shared recovery attempts: {reason}')
                    return
                self.payload_recovery_attempts.append(dict(attempt=len(self.payload_recovery_attempts)+1,
                    state='OPENING', failed_probe=probe_report,
                    open_result_index=len(self.gripper_execution_results), observation=None, scene_event_sequence=None))
            if self.grasp_probe_retry_count >= self.grasp_probe_max_retries:
                self.finish_failed(f"physical_grasp_check failed after retries: {reason}")
                return
            self.grasp_probe_retry_count += 1
            self.run_gripper_step(
                "gripper_recovery_open",
                self.gripper_open_position,
                None,
                self.after_grasp_recovery_open,
            )

        def freeze_owned_attachment_reference(self) -> bool:
            from .attachment_calibration import reference,xyz
            try:
                samples=self.payload_recovery_measurements.samples
                if not samples:raise ValueError('initial physical reference unavailable')
                frozen=reference(samples[-1],time.monotonic())
                self.owned_attachment_calibration_reference=frozen
                self.physical_target_reference_pose=xyz(frozen['sample']['pose'])
                return True
            except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
                self.finish_failed('owned attachment reference: '+str(error))
                return False

        def start_owned_attachment_calibration(self, probe, next_callback, *, settled=False) -> None:
            from .attachment_calibration import observe,proposal
            session=self.payload_contact_session
            if (session is None or session.phase!='ATTACHED_LIFT' or session.expected is None
                    or self.candidate is None or self.owned_attachment_calibration_reference is None):
                self.finish_failed('owned attachment calibration: verified owner/reference unavailable')
                return
            if getattr(self,'payload_settling_policy','none')!='none' and not settled:
                from .payload_settling import observe as observe_settling
                observe_settling(self,lambda event:self.start_owned_attachment_calibration(probe,next_callback,settled=True),
                    lambda reason:self.finish_failed('payload settling: '+str(reason)))
                return
            nominal_object=deepcopy(self.candidate['object_pose'])
            nominal_local=deepcopy(self.candidate['object_in_hand_pose'])
            frame=nominal_object['frame_id']
            def failed(reason):
                if self.active:self.finish_failed('owned attachment calibration: '+str(reason))
            def proposed(observation):
                try:
                    if getattr(self,'payload_settling_policy','none')!='none':
                        from .payload_settling import measurement_bridge
                        measurement_bridge(self.payload_settling_events[-1],observation['sample'],
                            observation['feedback'],observation['observed_monotonic_s'])
                    value=proposal(nominal_object,nominal_local,self.owned_attachment_calibration_reference,observation,probe,
                        policy=self.owned_attachment_calibration_policy)
                except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
                    failed(error)
                    return
                def committed():
                    if not self.active:return
                    if self.candidate is None or self.candidate.get('object_in_hand_pose')!=nominal_local:
                        failed('candidate changed while its attached scene was being calibrated')
                        return
                    self.candidate['object_in_hand_pose']=deepcopy(value['measured_object_in_hand_pose'])
                    self.payload_grasp_calibration_delta_m=value['translation_delta_m']
                    self.publish_active_candidate()
                    self.record_step('payload_grasp_calibration',True,
                        'owned model applied and read back; translation_delta='+
                        f"{value['translation_delta_m']:.4f}m")
                    next_callback()
                session.calibrate_attachment(value,committed,
                    lambda success,failure: observe(self,frame,success,failure))
            observe(self,frame,proposed,failed)

        def calibrate_physical_object_in_hand_pose(self) -> bool:
            if (
                self.candidate is None
                or self.latest_physical_target_pose is None
                or self.physical_target_reference_pose is None
            ):
                self.finish_failed("payload_grasp_calibration: target pose unavailable")
                return False
            object_pose = self.candidate.get("object_pose")
            nominal_local = self.candidate.get("object_in_hand_pose")
            if not isinstance(object_pose, dict) or not isinstance(nominal_local, dict):
                self.finish_failed("payload_grasp_calibration: nominal transform unavailable")
                return False
            frame_id = str(object_pose["frame_id"])
            try:
                transform = self.tf_buffer.lookup_transform(
                    frame_id,
                    self.end_effector_link,
                    Time(),
                )
            except TransformException as exc:
                self.finish_failed(f"payload_grasp_calibration: hand TF unavailable: {exc}")
                return False
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            hand_pose = {
                "frame_id": frame_id,
                "position": {
                    "x": float(translation.x),
                    "y": float(translation.y),
                    "z": float(translation.z),
                },
                "orientation": {
                    "x": float(rotation.x),
                    "y": float(rotation.y),
                    "z": float(rotation.z),
                    "w": float(rotation.w),
                },
            }
            measured_local = calibrated_object_in_hand_pose(
                hand_pose,
                object_pose,
                self.latest_physical_target_pose,
                self.physical_target_reference_pose,
            )
            nominal_position = nominal_local["position"]
            measured_position = measured_local["position"]
            self.payload_grasp_calibration_delta_m = translation_distance(
                tuple(
                    float(measured_position[axis]) - float(nominal_position[axis])
                    for axis in ("x", "y", "z")
                )
            )
            self.candidate["object_in_hand_pose"] = measured_local
            self.publish_active_candidate()
            self.record_step(
                "payload_grasp_calibration",
                True,
                f"translation_delta={self.payload_grasp_calibration_delta_m:.4f}m",
            )
            return True

        def after_grasp_recovery_open(self) -> None:
            session = getattr(self, 'payload_contact_session', None)
            if session is not None and session.phase == 'ATTACHED_LIFT':
                if getattr(self, 'payload_recovery_policy', 'none') == PAYLOAD_RECOVERY_POLICY:
                    self.start_measured_payload_recovery()
                    return
                self.finish_failed('shared payload contacts: failed-lift recovery needs verified ownership rollback')
                return
            if not self.recenter_recovery_poses():
                return
            self.plan_cartesian_step(
                "cartesian_grasp_recovery_retreat",
                "pre_grasp_pose",
                self.after_grasp_recovery_retreat,
            )

        def start_measured_payload_recovery(self) -> None:
            attempt = self.payload_recovery_attempts[-1]
            index = attempt['open_result_index']
            if index != len(self.gripper_execution_results)-1:
                self.finish_failed('shared recovery open result ownership differs')
                return
            outcome = self.gripper_execution_results[index]
            opened = outcome.get('completed_monotonic_s')
            if not isinstance(opened, (int, float)) or not isfinite(opened):
                self.finish_failed('shared recovery open completion clock unavailable')
                return

            def feedback():
                return shared_hand_feedback(self.latest_joint_state, self.get_clock().now().nanoseconds*1e-9,
                    time.monotonic()-self.latest_joint_state_received_monotonic_s)

            def ready(evidence):
                if not self.active:
                    return
                attempt['state'] = 'APPLYING'
                self.payload_contact_session.rollback_failed_lift(evidence, self.after_measured_payload_rollback,
                    self.payload_recovery_observation.refresh)

            observation = RecoveryObservation(self, outcome, opened, feedback, ready,
                lambda reason: self.finish_failed('shared recovery: '+reason), Clock(clock_type=ClockType.STEADY_TIME))
            self.payload_recovery_observation = observation
            attempt.update(state='OBSERVING', observation=observation.record)
            observation.start()

        def after_measured_payload_rollback(self) -> None:
            from .execution_scene_readback import _pose
            event = self.payload_contact_session.events[-1]
            obj = event['expected']['world']['collision_objects'][0]
            world_pose = dict(frame_id='world', position=deepcopy(obj['pose']['position']),
                              orientation=deepcopy(obj['pose']['orientation']))
            frame = self.candidate['object_pose']['frame_id']
            try:
                transform = self.tf_buffer.lookup_transform('world', frame, Time()).transform
                raw = dict(position=dict(x=transform.translation.x, y=transform.translation.y, z=transform.translation.z),
                           orientation=dict(x=transform.rotation.x, y=transform.rotation.y, z=transform.rotation.z, w=transform.rotation.w))
                updated, correction = measured_candidate(self.candidate, world_pose, raw)
            except (ValueError, KeyError, TypeError, AttributeError, TransformException) as error:
                self.finish_failed(f'shared recovery candidate projection: {error}')
                return
            attempt = self.payload_recovery_attempts[-1]
            attempt.update(state='RETREATING', scene_event_sequence=event['sequence'],
                           frame_to_world=raw, candidate_before=deepcopy(self.candidate),
                           candidate_after=deepcopy(updated), correction_m=correction)
            self.candidate = updated
            self.physical_target_reference_pose = tuple(getattr(_pose(world_pose).position, axis) for axis in ('x', 'y', 'z'))
            if getattr(self,'owned_attachment_calibration_policy','none')!='none':
                if not self.freeze_owned_attachment_reference():
                    return
            self.pending_finger_center_correction = (0., 0., 0.)
            self.current_start_state = None
            self.prevalidated_place_descent_trajectory = None
            self.prevalidated_place_descent_start_state = None
            self.pre_place_joint_target_positions = []
            self.place_descent_object_in_hand_pose = None
            self.publish_active_candidate()
            self.record_step('payload_ownership_rollback', True, 'measured world owner acknowledged and read back')
            self.plan_cartesian_step('cartesian_grasp_recovery_retreat', 'pre_grasp_pose', self.after_grasp_recovery_retreat)

        def after_grasp_recovery_retreat(self) -> None:
            if getattr(self, 'payload_recovery_policy', 'none') != 'none':
                self.payload_recovery_attempts[-1].update(state='REPROBING', retreat_step_index=len(self.steps)-1)
            self.plan_cartesian_step(
                "cartesian_grasp_recovery_reapproach",
                "grasp_pose",
                self.after_grasp,
            )

        def current_target_translation(self) -> Optional[Tuple[float, float, float]]:
            if (
                self.latest_physical_target_pose is None
                or self.physical_target_reference_pose is None
            ):
                return None
            return tuple(
                current - reference
                for current, reference in zip(
                    self.latest_physical_target_pose,
                    self.physical_target_reference_pose,
                )
            )

        def recenter_recovery_poses(self) -> bool:
            if (
                self.candidate is None
                or self.latest_physical_target_pose is None
                or self.physical_target_reference_pose is None
            ):
                self.finish_failed("grasp_recenter: physical target pose unavailable")
                return False
            translation = self.current_target_translation()
            if translation is None:
                self.finish_failed("grasp_recenter: target translation unavailable")
                return False
            distance = translation_distance(translation)
            if distance > self.grasp_recovery_max_translation_m:
                self.record_step(
                    "grasp_recenter",
                    False,
                    f"translation_distance={distance:.4f}m exceeds recovery limit "
                    f"{self.grasp_recovery_max_translation_m:.4f}m",
                )
                self.finish_failed(
                    f"grasp_recenter: target moved {distance:.4f}m outside recovery envelope"
                )
                return False
            finger_correction = self.pending_finger_center_correction
            applied_translation = tuple(
                observed + correction
                for observed, correction in zip(translation, finger_correction)
            )
            for pose_key in ("pre_grasp_pose", "grasp_pose", "lift_pose"):
                pose = self.candidate.get(pose_key)
                if not isinstance(pose, dict):
                    self.finish_failed(f"grasp_recenter: {pose_key} unavailable")
                    return False
                self.candidate[pose_key] = translated_pose_dict(
                    pose,
                    applied_translation,
                )
            self.physical_target_reference_pose = self.latest_physical_target_pose
            self.pending_finger_center_correction = (0.0, 0.0, 0.0)
            self.publish_active_candidate()
            self.record_step(
                "grasp_recenter",
                True,
                "observed_translation=["
                + ", ".join(f"{value:.4f}" for value in translation)
                + "]m, finger_correction=["
                + ", ".join(f"{value:.4f}" for value in finger_correction)
                + "]m, applied_translation=["
                + ", ".join(f"{value:.4f}" for value in applied_translation)
                + f"]m, distance={distance:.4f}m",
            )
            return True

        def plan_cartesian_step(self, step_name: str, pose_key: str, next_callback) -> None:
            if self.candidate is None:
                self.finish_failed("candidate missing")
                return
            target_pose = self.candidate.get(pose_key)
            if target_pose is None:
                self.finish_failed(f"{pose_key} missing")
                return

            request = self.make_cartesian_request(
                target_pose,
                self.cartesian_max_step,
                step_name=step_name,
            )

            self.get_logger().info(f"Planning {step_name} -> {pose_key}.")
            self.dispatch_cartesian_request(request, step_name, pose_key, next_callback)

        def dispatch_cartesian_request(self, request, step_name, pose_key, next_callback) -> None:
            if getattr(self,'online_outside_connection',False) and step_name.startswith(
                    ('cartesian_pre_place_transfer_stage_','cartesian_place_descent_stage_')):
                from .outside_route import live_step
                live_step(self,step_name,pose_key,next_callback);return
            from .velocity_limited_descent import active as descent_active
            if descent_active(self) and step_name.startswith('cartesian_place_descent_stage_'):
                from concurrent.futures import Future
                from .velocity_limited_descent import plan

                def completed(response):
                    future = Future()
                    future.set_result(response)
                    self.on_cartesian_result(future, step_name, pose_key, next_callback, cartesian_request=request)

                options={}
                if getattr(self,'enable_continuous_loaded_descent',False):
                    index=self.place_descent_stage_index+1
                    if index<len(self.place_descent_stage_pose_keys):
                        following=[self.candidate.get(key) for key in self.place_descent_stage_pose_keys[index:index+2]]
                        if not all(isinstance(pose,dict) for pose in following):
                            self.finish_failed('continuous descent following stage pose missing')
                            return
                        options['following']=following
                plan(self, request, step_name, completed,
                     lambda reason: self.finish_failed(f'{step_name}: velocity-limited descent: {reason}'),**options)
                return
            from .preclose_approach import required, recovery_request_for, endpoint_record, SPEC
            if step_name == 'cartesian_grasp_recovery_reapproach' and required(self):
                from concurrent.futures import Future
                from .payload_prediction import call_prediction
                check = dict(SPEC, success=False, executed=False)
                self.recovery_preclose_approach_checks.append(check)

                def rejected(reason):
                    check.update(success=False, reason=str(reason))
                    self.record_step(step_name, False, 'planned-open recovery: '+str(reason))
                    self.finish_failed(step_name+': planned-open recovery: '+str(reason))

                try:
                    attempt = self.payload_recovery_attempts[-1]
                    attempt.pop('preclose_check_index', None)
                    check.update(attempt=attempt['attempt'], candidate_id=self.candidate['candidate_id'],
                                 scene_event_sequence=attempt['scene_event_sequence'])
                    query, check['measured_feedback'] = recovery_request_for(self, request)
                except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
                    rejected(str(error))
                    return

                def admitted(response):
                    if not self.active:
                        return
                    check['fraction'] = float(response.fraction)
                    try:
                        value, endpoint = endpoint_record(query, response)
                    except (ValueError, TypeError, AttributeError) as error:
                        rejected(str(error))
                        return
                    check.update(endpoint)
                    attempt['preclose_check_index'] = len(self.recovery_preclose_approach_checks)-1
                    completed = Future()
                    completed.set_result(value)
                    self.on_cartesian_result(completed, step_name, pose_key, next_callback)

                call_prediction(self, query, check, admitted, rejected)
                return
            future = self.cartesian_client.call_async(request)
            future.add_done_callback(
                lambda done_future: self.on_cartesian_result(done_future, step_name, pose_key, next_callback,
                                                            cartesian_request=request)
            )

        def make_cartesian_request(
            self,
            target_pose: Dict[str, object],
            max_step: float,
            start_state_override: Optional[RobotState] = None,
            step_name: Optional[str] = None,
        ):
            request = GetCartesianPath.Request()
            request.header.stamp = self.get_clock().now().to_msg()
            request.header.frame_id = str(target_pose["frame_id"])
            measured_start_state = self.measured_robot_state()
            if start_state_override is not None:
                request.start_state = start_state_override
            elif measured_start_state is not None:
                request.start_state = measured_start_state
            elif self.current_start_state is not None:
                request.start_state = self.current_start_state
            else:
                request.start_state.is_diff = True
            request.group_name = self.group_name
            request.link_name = self.end_effector_link
            request.waypoints = [self.to_pose(target_pose)]
            request.max_step = max_step
            request.jump_threshold = self.cartesian_jump_threshold
            request.avoid_collisions = self.cartesian_avoid_collisions
            contact_approach_steps = {
                "cartesian_approach",
                "cartesian_approach_recovery_alignment",
                "cartesian_grasp_recovery_reapproach",
            }
            payload_transfer_steps = {
                "cartesian_to_place",
                "cartesian_place_feedback_lift",
                "cartesian_place_feedback_translate",
            }
            place_descent_steps = {
                "cartesian_place_descent",
                "cartesian_place_correction",
            }
            if step_name in contact_approach_steps:
                request.max_velocity_scaling_factor = (
                    self.contact_approach_velocity_scaling_factor
                )
                request.max_acceleration_scaling_factor = (
                    self.contact_approach_acceleration_scaling_factor
                )
            elif step_name in place_descent_steps or (step_name or "").startswith(
                "cartesian_place_descent_stage_"
            ):
                descent_velocity = self.place_descent_velocity_scaling_factor
                stage_number = place_descent_stage_number(step_name)
                if (
                    stage_number is not None
                    and stage_number > 1
                    and self.payload_transfer_execution_replan_count > 0
                ):
                    descent_velocity = (
                        self.place_descent_recovery_velocity_scaling_factor
                    )
                request.max_velocity_scaling_factor = (
                    descent_velocity
                )
                request.max_acceleration_scaling_factor = (
                    descent_velocity
                )
            elif step_name in payload_transfer_steps:
                request.max_velocity_scaling_factor = (
                    self.payload_transfer_velocity_scaling_factor
                )
                request.max_acceleration_scaling_factor = (
                    self.payload_transfer_velocity_scaling_factor
                )
            else:
                request.max_velocity_scaling_factor = (
                    self.cartesian_velocity_scaling_factor
                )
                request.max_acceleration_scaling_factor = (
                    self.cartesian_acceleration_scaling_factor
                )
            return request

        def measured_robot_state(self) -> Optional[RobotState]:
            if (
                not self.execute_trajectories
                or self.visualize_only_execution
                or self.latest_joint_state is None
            ):
                return None
            if not self.latest_joint_state.name or not self.latest_joint_state.position:
                return None
            state = RobotState()
            state.joint_state.header.stamp = self.get_clock().now().to_msg()
            state.joint_state.name = list(self.latest_joint_state.name)
            state.joint_state.position = clamp_near_joint_limits(
                state.joint_state.name,
                list(self.latest_joint_state.position),
            )
            # Only joint values are supplied; retain the scene's attached payload.
            state.is_diff = True
            return state

        def on_cartesian_result(self, future, step_name: str, pose_key: str, next_callback,cartesian_request=None) -> None:
            try:
                response = future.result()
            except Exception as exc:
                self.record_step(step_name, False, str(exc))
                self.finish_failed(f"{step_name}: {exc}")
                return

            fraction = float(response.fraction)
            error_code = int(response.error_code.val)
            required_fraction = self.required_cartesian_fraction(step_name)
            success = fraction >= required_fraction and error_code == 1
            if not success:
                reason = (
                    f"fraction={fraction:.3f}, required={required_fraction:.3f}, "
                    f"moveit_error_code={error_code}"
                )
                if error_code == 1 and not self.cartesian_retry_used.get(step_name, False):
                    self.cartesian_retry_used[step_name] = True
                    self.record_step(f"{step_name}_retry_max_step", False, reason)
                    self.get_logger().warn(
                        f"{step_name} fraction below threshold; retrying with max_step={self.cartesian_retry_max_step}."
                    )
                    if self.candidate is None or self.candidate.get(pose_key) is None:
                        self.record_step(step_name, False, "candidate missing during retry")
                        self.finish_failed(f"{step_name}: candidate missing during retry")
                        return
                    retry_request = self.make_cartesian_request(
                        self.candidate[pose_key],
                        self.cartesian_retry_max_step,
                        step_name=step_name,
                    )
                    self.dispatch_cartesian_request(retry_request, step_name, pose_key, next_callback)
                    return
                if self.try_execute_pre_grasp_alignment_prefix(
                    response,
                    step_name,
                    fraction,
                ):
                    return
                if self.try_execute_contact_prefix(
                    response,
                    step_name,
                    pose_key,
                    next_callback,
                    fraction,
                ):
                    return
                if self.should_try_pre_grasp_alignment_recovery(step_name):
                    self.pre_grasp_alignment_recovery_used = True
                    self.record_step("pre_grasp_alignment_recovery_triggered", False, reason)
                    self.plan_pre_grasp_alignment_recovery()
                    return
                if self.should_try_approach_recovery(step_name):
                    self.approach_recovery_used = True
                    self.record_step("cartesian_approach_recovery_triggered", False, reason)
                    self.plan_approach_recovery()
                    return
                # After the last intermediate pose, a short alignment can still
                # use an untried cube orientation. Never execute its partial path.
                exhausted_alignment = (
                    step_name == "cartesian_approach_recovery_alignment"
                    and getattr(self, "enable_dynamic_replanning", False)
                    and self.dynamic_replan_count > 0
                    and self.execute_trajectories and not self.visualize_only_execution
                    and error_code == 1 and isfinite(fraction)
                    and 0.0 <= fraction < required_fraction
                    and not self.has_approach_recovery_candidate()
                    and self.base_candidate is not None
                    and self.has_equivalent_grasp_orientation()
                )
                if exhausted_alignment or self.should_try_equivalent_grasp_orientation(step_name):
                    self.record_step(
                        "equivalent_grasp_orientation_triggered",
                        False,
                        f"{step_name}: {reason}" if exhausted_alignment else reason,
                    )
                    self.plan_equivalent_grasp_orientation()
                    return
                if (step_name.startswith('cartesian_pre_place_transfer_stage_')
                        and self.execute_trajectories and not self.visualize_only_execution
                        and error_code==1 and isfinite(fraction) and 0.<=fraction<required_fraction):
                    if self.try_pre_place_transfer_ompl_fallback(step_name,pose_key,planning_failure=reason):
                        return
                    if not self.active:
                        return
                if (
                    step_name == "cartesian_retreat"
                    and self.use_ompl_for_place
                    and self.allow_ompl_release_retreat_fallback
                    and not self.retreat_ompl_fallback_used
                ):
                    self.retreat_ompl_fallback_used = True
                    self.record_step("cartesian_retreat_ompl_fallback", False, reason)
                    self.get_logger().warn(
                        "Cartesian release retreat failed; planning a bounded OMPL clearance."
                    )
                    self.plan_bounded_release_retreat(pose_key, next_callback)
                    return
                self.record_step(step_name, False, reason)
                self.fail_cartesian_with_diagnostic(step_name, pose_key, reason)
                return

            timing_error = self.trajectory_timing_error(response.solution)
            if timing_error is not None:
                reason = (
                    f"invalid trajectory timing: {timing_error}, "
                    f"fraction={fraction:.3f}"
                )
                if self.retry_cartesian_after_timing_error(
                    step_name,
                    pose_key,
                    next_callback,
                    reason,
                ):
                    return
                if self.should_try_pre_grasp_alignment_recovery(step_name):
                    self.pre_grasp_alignment_recovery_used = True
                    self.record_step(
                        "pre_grasp_alignment_recovery_triggered",
                        False,
                        reason,
                    )
                    self.plan_pre_grasp_alignment_recovery()
                    return
                if self.should_try_approach_recovery(step_name):
                    self.approach_recovery_used = True
                    self.record_step(
                        "cartesian_approach_recovery_triggered",
                        False,
                        reason,
                    )
                    self.plan_approach_recovery()
                    return
                if self.should_try_equivalent_grasp_orientation(step_name):
                    self.record_step(
                        "equivalent_grasp_orientation_triggered",
                        False,
                        reason,
                    )
                    self.plan_equivalent_grasp_orientation()
                    return
                self.record_step(step_name, False, reason)
                self.finish_failed(f"{step_name}: {reason}")
                return

            trajectory_metrics = joint_trajectory_quality_metrics(
                list(response.solution.joint_trajectory.joint_names),
                list(response.solution.joint_trajectory.points),
            )
            trajectory_metrics.update(
                {
                    "step": step_name,
                    "fraction": fraction,
                    "timing_retry": self.cartesian_timing_retry_counts.get(
                        step_name,
                        0,
                    ),
                }
            )
            self.cartesian_trajectory_metrics.append(trajectory_metrics)
            self.get_logger().info(
                "Cartesian trajectory quality: "
                + json.dumps(trajectory_metrics, sort_keys=True)
            )
            if step_name=='cartesian_pre_grasp_alignment' and trajectory_metrics['point_count']==1:
                from .stationary_alignment import try_alignment
                if try_alignment(self,step_name,pose_key,cartesian_request,response,next_callback):
                    return
            quality_error = place_descent_trajectory_quality_error(
                step_name,
                trajectory_metrics,
                self.place_descent_max_trajectory_duration_s,
                self.place_descent_max_joint_path_length_rad,
            )
            if quality_error is not None:
                reason = f"unsafe Cartesian trajectory: {quality_error}"
                self.record_step(
                    f"{step_name}_trajectory_quality",
                    False,
                    reason,
                )
                self.finish_failed(f"{step_name}: {reason}")
                return

            if self.execute_trajectories and not self.visualize_only_execution:
                start_check = self.execution_start_check(response.solution)
                if not start_check["success"]:
                    attempt = self.cartesian_start_state_replan_counts.get(step_name, 0)
                    if (
                        attempt < self.cartesian_start_state_replan_max_retries
                        and self.candidate is not None
                        and self.candidate.get(pose_key) is not None
                    ):
                        self.cartesian_start_state_replan_counts[step_name] = attempt + 1
                        reason = str(start_check["reason"])
                        self.record_step(
                            f"{step_name}_start_state_replan",
                            False,
                            reason,
                        )
                        self.get_logger().warn(
                            f"{step_name} was planned from a stale measured state; "
                            "discarding the trajectory and replanning from the latest "
                            f"/joint_states ({attempt + 1}/"
                            f"{self.cartesian_start_state_replan_max_retries})."
                        )
                        self.current_start_state = None
                        retry_request = self.make_cartesian_request(
                            self.candidate[pose_key],
                            self.cartesian_max_step,
                            step_name=step_name,
                        )
                        self.dispatch_cartesian_request(retry_request, step_name, pose_key, next_callback)
                        return

            display_start_state = response.start_state
            self.current_start_state = self.end_state_from_trajectory(response.solution)
            if self.current_start_state is None:
                self.record_step(step_name, False, "trajectory has no joint endpoint")
                self.finish_failed(f"{step_name}: trajectory has no joint endpoint")
                return

            self.handle_successful_trajectory(
                step_name,
                pose_key,
                response.solution,
                f"fraction={fraction:.3f}",
                next_callback,
                display_start_state,
                (
                    (
                        lambda: self.plan_cartesian_step(
                            step_name,
                            pose_key,
                            next_callback,
                        )
                    )
                    if (
                        step_name in {
                            "cartesian_pre_grasp_alignment",
                            "cartesian_approach",
                            "cartesian_grasp_recovery_reapproach",
                            "cartesian_to_pre_place",
                        }
                        or step_name.startswith(
                            "cartesian_pre_place_transfer_stage_"
                        )
                        or step_name.startswith(
                            "cartesian_place_descent_stage_"
                        )
                    )
                    else None
                ),
            )

        def retry_cartesian_after_timing_error(
            self,
            step_name: str,
            pose_key: str,
            next_callback,
            reason: str,
        ) -> bool:
            attempt = self.cartesian_timing_retry_counts.get(step_name, 0)
            if attempt >= len(self.cartesian_timing_retry_max_steps):
                return False
            if self.candidate is None or self.candidate.get(pose_key) is None:
                return False
            max_step = self.cartesian_timing_retry_max_steps[attempt]
            self.cartesian_timing_retry_counts[step_name] = attempt + 1
            self.record_step(
                f"{step_name}_timing_replan",
                False,
                f"{reason}, retry_max_step={max_step:.4f}",
            )
            self.get_logger().warn(
                f"{step_name} returned invalid timing; recomputing the "
                f"collision-checked path with max_step={max_step:.4f} "
                f"({attempt + 1}/{len(self.cartesian_timing_retry_max_steps)})."
            )
            retry_request = self.make_cartesian_request(
                self.candidate[pose_key],
                max_step,
                step_name=step_name,
            )
            self.dispatch_cartesian_request(retry_request, step_name, pose_key, next_callback)
            return True

        def try_execute_pre_grasp_alignment_prefix(
            self,
            response,
            step_name: str,
            fraction: float,
        ) -> bool:
            if (
                step_name != "cartesian_pre_grasp_alignment"
                or not self.pre_grasp_alignment_recovery_used
                or int(response.error_code.val) != 1
                or fraction < self.pre_grasp_alignment_prefix_min_fraction
                or self.pre_grasp_alignment_prefix_attempt_count
                >= self.pre_grasp_alignment_prefix_max_attempts
            ):
                return False
            timing_error = self.trajectory_timing_error(response.solution)
            if timing_error is not None:
                return False
            self.current_start_state = self.end_state_from_trajectory(response.solution)
            if self.current_start_state is None:
                return False
            self.pre_grasp_alignment_prefix_attempt_count += 1
            reason = (
                f"fraction={fraction:.3f}, prefix_attempt="
                f"{self.pre_grasp_alignment_prefix_attempt_count}/"
                f"{self.pre_grasp_alignment_prefix_max_attempts}"
            )
            self.get_logger().warn(
                "Executing a collision-checked pre-grasp alignment prefix, "
                "then replanning the residual motion from measured joints."
            )
            self.handle_successful_trajectory(
                "cartesian_pre_grasp_alignment_prefix",
                None,
                response.solution,
                reason,
                self.after_pre_grasp_alignment_prefix,
                response.start_state,
            )
            return True

        def try_execute_contact_prefix(
            self,
            response,
            step_name: str,
            pose_key: str,
            next_callback,
            fraction: float,
        ) -> bool:
            supported_steps = {
                "cartesian_approach",
                "cartesian_grasp_probe",
            }
            attempt = self.contact_prefix_attempt_counts.get(step_name, 0)
            if (
                step_name not in supported_steps
                or int(response.error_code.val) != 1
                or fraction < self.contact_prefix_min_fraction
                or attempt >= self.contact_prefix_max_attempts
            ):
                return False
            timing_error = self.trajectory_timing_error(response.solution)
            if timing_error is not None:
                return False
            self.current_start_state = self.end_state_from_trajectory(response.solution)
            if self.current_start_state is None:
                return False
            attempt += 1
            self.contact_prefix_attempt_counts[step_name] = attempt
            reason = (
                f"fraction={fraction:.3f}, prefix_attempt={attempt}/"
                f"{self.contact_prefix_max_attempts}"
            )
            self.get_logger().warn(
                f"Executing the collision-checked {step_name} prefix, then "
                "replanning the residual motion from measured joints."
            )
            self.handle_successful_trajectory(
                f"{step_name}_prefix",
                None,
                response.solution,
                reason,
                lambda: self.after_contact_prefix(
                    step_name,
                    pose_key,
                    next_callback,
                ),
                response.start_state,
            )
            return True

        def after_contact_prefix(
            self,
            step_name: str,
            pose_key: str,
            next_callback,
        ) -> None:
            self.cartesian_retry_used.pop(step_name, None)
            self.cartesian_timing_retry_counts.pop(step_name, None)
            self.plan_cartesian_step(step_name, pose_key, next_callback)

        def after_pre_grasp_alignment_prefix(self) -> None:
            self.cartesian_retry_used.pop("cartesian_pre_grasp_alignment", None)
            self.cartesian_timing_retry_counts.pop(
                "cartesian_pre_grasp_alignment",
                None,
            )
            self.plan_cartesian_step(
                "cartesian_pre_grasp_alignment",
                "pre_grasp_pose",
                self.after_pre_grasp_alignment,
            )

        def required_cartesian_fraction(self, step_name: str) -> float:
            if (
                step_name == "cartesian_pre_grasp_alignment"
                and self.pre_grasp_alignment_recovery_used
            ):
                # This is a non-contact staging move. Keep it stricter than the
                # general Cartesian threshold, while contact moves remain at 0.98.
                return max(
                    self.cartesian_min_fraction,
                    self.pre_grasp_alignment_recovery_min_fraction,
                    0.95,
                )
            critical_cartesian_steps = {
                "cartesian_pre_grasp_alignment",
                "cartesian_approach",
                "cartesian_approach_recovery_alignment",
                "cartesian_grasp_probe",
                "cartesian_lift",
                "cartesian_to_pre_place",
                "cartesian_to_place",
                "cartesian_place_descent",
                "cartesian_place_correction",
                "cartesian_retreat",
                "cartesian_grasp_recovery_retreat",
                "cartesian_grasp_recovery_reapproach",
            }
            if (
                step_name in critical_cartesian_steps
                or step_name.startswith("cartesian_place_descent_stage_")
                or step_name.startswith("cartesian_pre_place_transfer_stage_")
            ):
                return max(self.cartesian_min_fraction, 0.98)
            return self.cartesian_min_fraction

        def trajectory_timing_error(self, trajectory) -> Optional[str]:
            previous_time_s = None
            for index, point in enumerate(trajectory.joint_trajectory.points):
                current_time_s = (
                    float(point.time_from_start.sec)
                    + float(point.time_from_start.nanosec) * 1e-9
                )
                if (
                    previous_time_s is not None
                    and current_time_s <= previous_time_s
                ):
                    return (
                        f"points {index - 1} and {index} are not strictly "
                        f"increasing ({previous_time_s:.9f}s, "
                        f"{current_time_s:.9f}s)"
                    )
                previous_time_s = current_time_s
            return None

        def after_lift(self) -> None:
            if getattr(self,'post_lift_refresh_policy','none')!='none':
                from .post_lift_refresh import start
                start(self,lambda:self.with_payload_contacts('ATTACHED_TRANSFER',self.after_lift_contact))
                return
            self.with_payload_contacts('ATTACHED_TRANSFER', self.after_lift_contact)

        def after_lift_contact(self) -> None:
            if self.candidate is None:
                self.finish_failed("place planning: candidate missing")
                return
            if not self.payload_place_compensation_applied:
                place_pose = self.candidate.get("place_pose")
                object_in_hand_pose = self.candidate.get("object_in_hand_pose")
                object_pose = self.candidate.get("object_pose")
                if not isinstance(place_pose, dict) or not isinstance(
                    object_in_hand_pose,
                    dict,
                ) or not isinstance(object_pose, dict):
                    self.finish_failed("place planning: payload transform unavailable")
                    return
                try:
                    calibration=None
                    if getattr(self,'outside_branch_proposals',False):
                        commits=[e for e in self.payload_contact_session.events if 'calibration' in e]
                        if len(commits)!=1:raise ValueError('outside transfer requires one verified attachment calibration')
                        calibration=commits[0]
                    desired_object_pose = placement_object_goal(
                        self.candidate, self.place_object_clearance_m,
                        getattr(self, "shared_grasp_contract", None),
                        calibration_event=calibration,
                        object_pose_goal=getattr(self,'owned_attachment_calibration_policy','none')==
                            'python_owned_attachment_pose_calibration_v2',
                    )
                except (ValueError, KeyError, TypeError) as error:
                    self.finish_failed(f"place planning: {error}")
                    return
                self.candidate["desired_place_object_pose"] = deepcopy(
                    desired_object_pose
                )
                compensate = (object_aligned_place_pose if
                    getattr(self,'owned_attachment_calibration_policy','none')=='python_owned_attachment_pose_calibration_v2'
                    else payload_compensated_place_pose)
                compensated_place = compensate(
                    desired_object_pose,
                    object_in_hand_pose,
                )
                original_position = place_pose["position"]
                compensated_position = compensated_place["position"]
                delta_x = float(compensated_position["x"]) - float(
                    original_position["x"]
                )
                delta_y = float(compensated_position["y"]) - float(
                    original_position["y"]
                )
                delta_z = float(compensated_position["z"]) - float(
                    original_position["z"]
                )
                self.payload_place_compensation_m = sqrt(
                    delta_x * delta_x + delta_y * delta_y + delta_z * delta_z
                )
                self.candidate["place_pose"] = compensated_place
                self.payload_place_compensation_applied = True
                self.record_step(
                    "payload_place_compensation",
                    True,
                    (
                        f"dx={delta_x:.4f}m, dy={delta_y:.4f}m, "
                        f"dz={delta_z:.4f}m, object_clearance="
                        f"{self.place_object_clearance_m:.4f}m, "
                        f"magnitude={self.payload_place_compensation_m:.4f}m"
                    ),
                )
            if self.use_ompl_for_place:
                place_pose = self.candidate.get("place_pose")
                if not isinstance(place_pose, dict):
                    self.finish_failed("pre-place planning: place_pose missing")
                    return
                self.candidate["pre_place_pose"] = translated_pose_dict(
                    place_pose,
                    (0.0, 0.0, max(0.05, self.pre_place_height_offset)),
                )
                if getattr(self,'enable_calibrated_suffix',False):
                    from .calibrated_suffix import Execution
                    try:
                        if self.private_loaded_execution is not None:
                            raise ValueError('calibrated suffix cannot start a second live transfer')
                        self.private_loaded_execution=Execution(self)
                        self.private_loaded_execution.start()
                    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
                        self.finish_failed('calibrated suffix admission: '+str(error))
                    return
                if getattr(self, 'direct_place_diagnostic', False):
                    self.plan_direct_place_candidate()
                    return
                if self.use_cartesian_pre_place_transfer:
                    self.begin_cartesian_pre_place_transfer()
                    return
                self.plan_pre_place_candidate()
                return
            self.plan_cartesian_step(
                "cartesian_to_place",
                "place_pose",
                self.after_place_descent,
            )

        def begin_cartesian_pre_place_transfer(self) -> None:
            if self.candidate is None:
                self.finish_failed("pre-place transfer: candidate missing")
                return
            lift_pose = self.candidate.get("lift_pose")
            pre_place_pose = self.candidate.get("pre_place_pose")
            if not isinstance(lift_pose, dict) or not isinstance(
                pre_place_pose,
                dict,
            ):
                self.finish_failed("pre-place transfer: staged poses unavailable")
                return
            stages = interpolated_place_descent_poses(
                lift_pose,
                pre_place_pose,
                self.pre_place_transfer_stage_count,
            )
            self.pre_place_transfer_stage_index = 0
            self.pre_place_transfer_stage_pose_keys = []
            for index, pose in enumerate(stages, start=1):
                key = f"pre_place_transfer_stage_{index}_pose"
                self.candidate[key] = pose
                self.pre_place_transfer_stage_pose_keys.append(key)
            self.plan_next_pre_place_transfer_stage()

        def plan_next_pre_place_transfer_stage(self) -> None:
            if self.pre_place_transfer_stage_index >= len(
                self.pre_place_transfer_stage_pose_keys
            ):
                self.after_pre_place()
                return
            key = self.pre_place_transfer_stage_pose_keys[
                self.pre_place_transfer_stage_index
            ]
            stage_number = self.pre_place_transfer_stage_index + 1
            self.plan_cartesian_step(
                (
                    f"cartesian_pre_place_transfer_stage_{stage_number}_of_"
                    f"{len(self.pre_place_transfer_stage_pose_keys)}"
                ),
                key,
                self.after_pre_place_transfer_stage,
            )

        def after_pre_place_transfer_stage(self) -> None:
            key = self.pre_place_transfer_stage_pose_keys[
                self.pre_place_transfer_stage_index
            ]
            if not self.verify_payload_after_transfer(
                key,
                tolerance_m=self.place_descent_stage_payload_tolerance_m,
                step_name="pre_place_transfer_payload_check",
            ):
                return
            tactile_success, tactile_reason = self.tactile_contact_status()
            self.record_step(
                "pre_place_transfer_tactile_check",
                tactile_success,
                (
                    f"stage={self.pre_place_transfer_stage_index + 1}/"
                    f"{len(self.pre_place_transfer_stage_pose_keys)}; "
                    f"{tactile_reason}"
                ),
            )
            if self.enable_tactile_grasp_supervision and not tactile_success:
                self.finish_failed(
                    "pre_place_transfer_tactile_check failed: "
                    f"{tactile_reason}"
                )
                return
            self.payload_transfer_execution_replan_count = 0
            self.pre_place_transfer_stage_index += 1
            self.plan_next_pre_place_transfer_stage()

        def plan_pre_place_candidate(self) -> None:
            if getattr(self,'loaded_reverse_branch_policy','none')!='none':
                if self.private_loaded_execution is not None:
                    self.finish_failed('private loaded transfer cannot restart its measured search');return
                from .private_loaded_reverse import Execution
                try:
                    self.private_loaded_execution=Execution(self)
                    self.private_loaded_execution.start()
                except (ValueError,KeyError,TypeError,AttributeError) as error:
                    self.finish_failed('private loaded transfer source: '+str(error))
                return
            if self.candidate is None:
                self.finish_failed("pre-place candidate planning: candidate missing")
                return
            pre_place_pose = self.candidate.get("pre_place_pose")
            if not isinstance(pre_place_pose, dict):
                self.finish_failed("pre-place candidate planning: pre_place_pose missing")
                return
            self.pre_place_candidate_attempt_count += 1
            height_step = float(self.get_parameter("pre_place_candidate_height_step_m").value)
            if height_step and not self.pre_place_joint_replay_positions:
                if self.pre_place_candidate_attempt_count == 1:
                    self.nominal_pre_place_candidate = deepcopy(pre_place_pose)
                pre_place_pose = pre_place_height_candidate(
                    self.nominal_pre_place_candidate, self.candidate["place_pose"],
                    self.pre_place_candidate_attempt_count, height_step,
                )
                self.candidate["pre_place_pose"] = pre_place_pose
                self.record_step("pre_place_height_candidate", True,
                                 f"attempt={self.pre_place_candidate_attempt_count}, "
                                 f"z={pre_place_pose['position']['z']:.4f}m")
            if (abs(float(self.candidate.get("grasp_pitch_offset_deg", 0.0))) > 0
                    and not self.pre_place_joint_replay_positions):
                self.probe_measured_pre_place_branch(pre_place_pose)
                return
            self.submit_pre_place_candidate(pre_place_pose)

        def accept_private_loaded_transfer(self,operation) -> None:
            trial=getattr(operation,'trial',None)
            if (self.private_loaded_execution is not operation or trial is None
                    or not operation.audit.get('whole_suffix_passed') or not operation.audit.get('confirmed_anchor')
                    or not trial.checks or not all(c['success'] for c in trial.checks) or trial.checks[-1]['stage']!='home'):
                self.finish_failed('private loaded transfer lacks a verified whole calibrated suffix');return
            trajectory=trial.trajectories['transfer']
            state=trial.trajectory_starts['transfer'];report=operation.audit
            self.pre_place_candidate_attempt_count=1
            self.pre_place_joint_target_positions=ordered_joint_positions(
                list(trajectory.joint_trajectory.joint_names),list(trajectory.joint_trajectory.points[-1].positions))
            if self.pre_place_joint_target_positions is None:
                self.finish_failed('private loaded transfer endpoint incomplete');return
            transfer_check=next(c for c in trial.checks if c['stage']=='transfer')
            sequence=transfer_check['private_prediction_sequence']
            request=deepcopy(self.private_prediction_events[sequence-1]['request']['motion_plan_request'])
            self.pre_place_goal_requests.append(dict(attempt=1,executed=False,request=request))
            self.ompl_metrics.append(dict(step='ompl_to_pre_place',planner_id=request['planner_id'],
                planning_time_s=float(self.private_prediction_events[sequence-1]['wall_time_s']),
                planning_time_scope='private_prediction_wall_not_exclusive_ompl_kernel',
                joint_path_length_rad=joint_path_length([list(p.positions) for p in trajectory.joint_trajectory.points]),
                trajectory_points=len(trajectory.joint_trajectory.points),private_prediction_sequence=sequence))
            if transfer_check.get('geometric_hint',{}).get('applied'):
                self.ompl_metrics[-1]['trajectory_origin']='position_only_hint_bound_to_fresh_private_query'
            self.record_step('private_loaded_branch_selected',True,
                             'measured calibrated whole suffix checked; seed='+str(report['selected_seed_index']))
            self.current_start_state=self.end_state_from_trajectory(trajectory)
            report['transfer_admitted']=True
            self.handle_successful_trajectory('ompl_to_pre_place','pre_place_pose',trajectory,
                'private_calibrated_whole_suffix_prevalidated',self.after_pre_place,state)

        def probe_measured_pre_place_branch(self, pre_place_pose) -> None:
            virtual = not self.execute_trajectories or self.visualize_only_execution
            start = (deepcopy(self.current_start_state) if virtual
                     else self.measured_robot_state())
            state_source = "virtual" if virtual else "measured"
            if start is None:
                self.retry_or_fail_pre_place_candidate(
                    f"{state_source} state unavailable for reverse placement")
                return
            candidate = deepcopy(self.candidate)
            # place_pose is already compensated using the post-grasp payload transform.
            candidate["grasp_pose"] = deepcopy(candidate["place_pose"])
            candidate["pre_grasp_pose"] = deepcopy(pre_place_pose)

            def completed(checks):
                self.get_logger().info(json.dumps({
                    "diagnostic": "measured_reverse_place_branch",
                    "state_source": state_source,
                    "attempt": self.pre_place_candidate_attempt_count,
                    "checks": checks,
                }))
                branches = rank_reverse_joint_branches(start, checks)
                if not branches:
                    self.retry_or_fail_pre_place_candidate("no valid measured-payload reverse descent branch")
                    return
                selected_index = (self.pre_place_candidate_attempt_count - 1) % len(branches)
                branch = branches[selected_index]
                self.record_step(
                    "measured_reverse_place_branch_selected", True,
                    f"candidate={selected_index + 1}/{len(branches)}, "
                    f"state_source={state_source}, "
                    f"max_joint_delta={branch['loaded_state_max_joint_delta_rad']:.4f}rad")
                positions = ordered_joint_positions(
                    branch["pre_grasp_joint_names"], branch["pre_grasp_joint_positions"])
                if positions is None:
                    self.retry_or_fail_pre_place_candidate("reverse placement joint endpoint incomplete")
                    return
                self.submit_pre_place_candidate(pre_place_pose, positions)

            ReverseApproachProbe(self, candidate, start, normalized_joint_limit_margin,
                                 completed, collect_all=True).start()

        def submit_pre_place_candidate(self, pre_place_pose, reverse_joint_target=None) -> None:
            planner_id = self.planner_ids[0]
            start_state = self.measured_robot_state() or self.current_start_state
            goal = MoveGroup.Goal()
            if reverse_joint_target is not None:
                goal.request = self.make_joint_motion_plan_request(
                    reverse_joint_target, start_state, planner_id, 0.002)
            elif self.pre_place_joint_replay_positions:
                goal.request = self.make_joint_motion_plan_request(
                    self.pre_place_joint_replay_positions,
                    start_state,
                    planner_id,
                    self.pre_place_joint_replay_tolerance_rad,
                )
            else:
                # Match the existing loaded-path lookahead's placement bound.
                placement_orientation_tolerance = (
                    min(self.pre_grasp_orientation_tolerance, 0.04)
                    if getattr(self, 'payload_contact_policy', 'legacy') != 'legacy' else None
                )
                goal.request = self.make_motion_plan_request(
                    self.to_pose_stamped(pre_place_pose),
                    start_state,
                    constrain_orientation=True,
                    planner_id=planner_id,
                    orientation_tolerance=placement_orientation_tolerance,
                )
            # Shared planning limits are separate from loaded controller retiming.
            if self.numeric_limits_policy == 'none':
                goal.request.max_velocity_scaling_factor = self.payload_transfer_velocity_scaling_factor
                goal.request.max_acceleration_scaling_factor = self.payload_transfer_velocity_scaling_factor
            # The candidate must be inspected together with its Cartesian descent
            # before any arm motion is executed.
            goal.planning_options = self.make_planning_options()
            goal.planning_options.plan_only = True
            from rosidl_runtime_py.convert import message_to_ordereddict
            if len(self.pre_place_goal_requests) >= self.pre_place_candidate_attempts:
                self.finish_failed('pre-place goal request count exceeds candidate bound')
                return
            self.pre_place_goal_requests.append(dict(
                attempt=self.pre_place_candidate_attempt_count, executed=False,
                request=message_to_ordereddict(goal.request)))
            self.get_logger().info(
                "Planning pre-place candidate "
                f"{self.pre_place_candidate_attempt_count}/"
                f"{self.pre_place_candidate_attempts} with {planner_id}"
                + (
                    " using the paired joint-state replay target."
                    if self.pre_place_joint_replay_positions
                    else "."
                )
            )
            future = self.move_client.send_goal_async(goal)
            future.add_done_callback(self.on_pre_place_candidate_goal)

        def on_pre_place_candidate_goal(self, future) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.retry_or_fail_pre_place_candidate("goal rejected")
                return
            goal_handle.get_result_async().add_done_callback(
                self.on_pre_place_candidate_result
            )

        def on_pre_place_candidate_result(self, future) -> None:
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code.val)
            success = result_wrapper.status == GoalStatus.STATUS_SUCCEEDED and error_code == 1
            if not success:
                self.retry_or_fail_pre_place_candidate(
                    f"planner_id={self.planner_ids[0]}, "
                    f"action_status={result_wrapper.status}, moveit_error_code={error_code}"
                )
                return
            trajectory = result_wrapper.result.planned_trajectory
            endpoint_positions = ordered_joint_positions(
                list(trajectory.joint_trajectory.joint_names),
                list(trajectory.joint_trajectory.points[-1].positions)
                if trajectory.joint_trajectory.points
                else [],
            )
            if endpoint_positions is None:
                self.retry_or_fail_pre_place_candidate(
                    "planned trajectory has no complete Panda arm endpoint"
                )
                return
            replay_delta = None
            if self.pre_place_joint_replay_positions:
                replay_delta = max_joint_position_delta(
                    endpoint_positions,
                    self.pre_place_joint_replay_positions,
                )
                self.pre_place_joint_replay_max_plan_delta_rad = replay_delta
                if (
                    replay_delta is None
                    or replay_delta > self.pre_place_joint_replay_tolerance_rad
                ):
                    self.retry_or_fail_pre_place_candidate(
                        "joint replay endpoint mismatch: "
                        f"max_delta={replay_delta}, tolerance="
                        f"{self.pre_place_joint_replay_tolerance_rad:.4f}rad"
                    )
                    return
            position_rows = [
                [float(value) for value in point.positions]
                for point in trajectory.joint_trajectory.points
            ]
            path_length = joint_path_length(position_rows)
            if path_length > self.place_transfer_max_joint_path_length:
                self.retry_or_fail_pre_place_candidate(
                    f"joint_path_length={path_length:.3f}rad exceeds transfer limit "
                    f"{self.place_transfer_max_joint_path_length:.3f}rad"
                )
                return
            end_state = self.end_state_from_trajectory(trajectory)
            if end_state is None:
                self.retry_or_fail_pre_place_candidate(
                    "planned trajectory has no joint endpoint"
                )
                return
            if self.candidate is None or not isinstance(
                self.candidate.get("place_pose"),
                dict,
            ):
                self.finish_failed("pre-place descent validation: place_pose missing")
                return
            request = self.make_cartesian_request(
                self.candidate["place_pose"],
                self.cartesian_retry_max_step,
                start_state_override=end_state,
                step_name="cartesian_place_descent",
            )
            # OMPL pose goals end within configured tolerances. Validate and
            # preserve the short exact alignment before the vertical descent,
            # otherwise that residual error is folded into the contact motion.
            request.waypoints = [
                self.to_pose(self.candidate["pre_place_pose"]),
                self.to_pose(self.candidate["place_pose"]),
            ]
            if getattr(self, 'payload_contact_policy', 'legacy') != 'legacy':
                from concurrent.futures import Future
                from types import SimpleNamespace
                from .payload_prediction import call_prediction
                from .placement_fallback import descent_request_for
                check = dict(stage='pre_place_descent', executed=False,
                             required_fraction=self.required_cartesian_fraction('cartesian_place_descent'),
                             success=False)
                self.placement_fallback_checks.append(check)
                try:
                    query = descent_request_for(self, trajectory, request)
                except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
                    check['reason'] = str(error)
                    self.finish_failed('pre-place descent source: ' + str(error))
                    return

                def predicted(response):
                    check.update(fraction=float(response.fraction), moveit_error_code=int(response.error_code.val),
                                 success=response.fraction >= check['required_fraction'] and response.error_code.val == 1)
                    completed = Future()
                    completed.set_result(SimpleNamespace(fraction=response.fraction, error_code=response.error_code,
                        solution=response.trajectory, start_state=deepcopy(query.start_state)))
                    self.on_pre_place_descent_validation(completed, trajectory,
                        getattr(result_wrapper.result, 'trajectory_start', None),
                        float(getattr(result_wrapper.result, 'planning_time', 0.0)), endpoint_positions)

                def rejected(reason):
                    check['reason'] = str(reason)
                    self.retry_or_fail_pre_place_candidate(str(reason))

                call_prediction(self, query, check, predicted, rejected)
                return
            descent_future = self.cartesian_client.call_async(request)
            descent_future.add_done_callback(
                lambda done_future: self.on_pre_place_descent_validation(
                    done_future,
                    trajectory,
                    getattr(result_wrapper.result, "trajectory_start", None),
                    float(getattr(result_wrapper.result, "planning_time", 0.0)),
                    endpoint_positions,
                )
            )

        def fail_cartesian_with_diagnostic(self, step_name, pose_key, reason) -> None:
            original = f"{step_name}: {reason}"
            if (not step_name.startswith("cartesian_place_descent")
                    or not bool(self.get_parameter("diagnose_execution_descent").value)
                    or self.candidate is None or self.candidate.get(pose_key) is None):
                self.finish_failed(original)
                return

            def completed(report):
                self.rejected_execution_descent_diagnostics = [report]
                self.get_logger().info(json.dumps(report, sort_keys=True))
                self.finish_failed(original)

            RejectedExecutionDescent(
                self, step_name, self.candidate[pose_key], original, completed).start()

        def diagnose_descent_endpoint(self, trajectory, seed_variant="pre_place", yaw_degrees=0.0) -> None:
            # Read-only IK is never submitted to an execution action.
            report = {"diagnostic": "rejected_descent_endpoint",
                      "attempt": self.pre_place_candidate_attempt_count,
                      "seed_variant": seed_variant,
                      "yaw_degrees": yaw_degrees,
                      "executed": False}

            def emit(reason):
                report["reason"] = reason
                self.get_logger().info(json.dumps(report))

            if not (self.diagnostic_ik_client.service_is_ready()
                    and self.diagnostic_validity_client.service_is_ready()):
                emit("diagnostic services unavailable")
                return
            state = self.end_state_from_trajectory(trajectory)
            if seed_variant != "pre_place":
                state = self.fixed_home_state()
                if seed_variant in ("elbow_positive", "elbow_negative"):
                    sign = 1.0 if seed_variant == "elbow_positive" else -1.0
                    state.joint_state.position[0] = 0.5 * sign
                    state.joint_state.position[2] = 1.5 * sign
                    state.joint_state.position[4] = -1.0 * sign
            if state is None or self.candidate is None:
                emit("diagnostic seed unavailable")
                return
            request = GetPositionIK.Request()
            request.ik_request.group_name = self.group_name
            request.ik_request.ik_link_name = self.end_effector_link
            request.ik_request.robot_state = state
            target = deepcopy(self.candidate["place_pose"])
            if yaw_degrees:
                target = cube_symmetric_hand_goal(target, self.candidate["object_in_hand_pose"], yaw_degrees)
            report["target_hand_pose"] = target
            request.ik_request.pose_stamped = self.to_pose_stamped(target)
            request.ik_request.timeout.sec = 1
            request.ik_request.avoid_collisions = False

            def on_validity(done):
                try:
                    response = done.result()
                    report["endpoint_valid"] = response.valid
                    report["contacts"] = [[c.contact_body_1, c.contact_body_2]
                                          for c in response.contacts]
                    emit("endpoint valid; intermediate path failure unresolved" if response.valid
                         else "endpoint IK solution is invalid; inspect contact pairs")
                except Exception as exc:
                    emit(f"validity diagnostic error: {exc}")

            def on_ik(done):
                try:
                    response = done.result()
                    report["ik_error_code"] = int(response.error_code.val)
                    if response.error_code.val != 1:
                        emit("no IK solution from this seed within diagnostic timeout")
                        return
                    check = GetStateValidity.Request()
                    report["ik_joint_names"] = list(response.solution.joint_state.name)
                    report["ik_joint_positions"] = list(response.solution.joint_state.position)
                    check.robot_state = response.solution
                    check.robot_state.is_diff = True
                    check.group_name = self.group_name
                    self.diagnostic_validity_client.call_async(check).add_done_callback(on_validity)
                except Exception as exc:
                    emit(f"IK diagnostic error: {exc}")

            self.diagnostic_ik_client.call_async(request).add_done_callback(on_ik)

        def diagnose_descent_trajectory_clearance(self, trajectory) -> None:
            report = {
                "diagnostic": "rejected_descent_clearance",
                "attempt": self.pre_place_candidate_attempt_count,
                "executed": False,
            }
            request = EvaluateTrajectoryClearance.Request()
            request.group_name = self.group_name
            request.trajectory = deepcopy(trajectory)

            def emit(response) -> None:
                report.update(
                    success=bool(response.success),
                    message=str(response.message),
                    minimum_clearance_m=float(response.minimum_clearance_m),
                    minimum_point_index=int(response.minimum_point_index),
                    robot_link=str(response.robot_link),
                    world_object=str(response.world_object),
                    unfiltered_minimum_clearance_m=float(
                        response.unfiltered_minimum_clearance_m
                    ),
                    unfiltered_robot_link=str(response.unfiltered_robot_link),
                    unfiltered_world_object=str(response.unfiltered_world_object),
                )
                self.get_logger().info(json.dumps(report, sort_keys=True))

            def failed(reason: str) -> None:
                report.update(success=False, message=reason)
                self.get_logger().info(json.dumps(report, sort_keys=True))

            self.call_place_precheck_service(
                self.trajectory_clearance_client,
                request,
                emit,
                failed,
            )

        def on_pre_place_descent_validation(
            self,
            future,
            trajectory,
            display_start_state: Optional[RobotState],
            planning_time_s: float,
            endpoint_positions: List[float],
        ) -> None:
            try:
                response = future.result()
            except Exception as exc:
                self.retry_or_fail_pre_place_candidate(str(exc))
                return
            fraction = float(response.fraction)
            error_code = int(response.error_code.val)
            required_fraction = self.required_cartesian_fraction(
                "cartesian_place_descent"
            )
            reason = (
                f"fraction={fraction:.3f}, required={required_fraction:.3f}, "
                f"moveit_error_code={error_code}"
            )
            if not isfinite(fraction) or not required_fraction <= fraction <= 1.0 or error_code != 1:
                if (
                    bool(self.get_parameter("diagnose_rejected_descent").value)
                    and self.pre_place_candidate_attempt_count == 1
                ):
                    self.diagnose_descent_trajectory_clearance(response.solution)
                    for seed in ("pre_place", "home", "elbow_positive", "elbow_negative"):
                        self.diagnose_descent_endpoint(trajectory, seed)
                    if bool(self.get_parameter("cube_symmetric_placement").value):
                        for yaw in (90.0, 180.0, 270.0):
                            self.diagnose_descent_endpoint(trajectory, "home", yaw)
                self.retry_or_fail_pre_place_candidate(reason)
                return

            position_rows = [
                [float(value) for value in point.positions]
                for point in trajectory.joint_trajectory.points
            ]
            self.ompl_metrics.append(
                {
                    "step": "ompl_to_pre_place",
                    "planner_id": self.planner_ids[0],
                    "planning_time_s": planning_time_s,
                    "joint_path_length_rad": joint_path_length(position_rows),
                    "trajectory_points": len(position_rows),
                }
            )
            self.record_step("pre_place_descent_validation", True, reason)
            self.pre_place_joint_target_positions = list(endpoint_positions)
            if not self.execute_trajectories or self.visualize_only_execution:
                self.prevalidated_place_descent_trajectory = response.solution
                self.prevalidated_place_descent_start_state = response.start_state
            if self.pre_place_joint_replay_positions:
                self.record_step(
                    "pre_place_joint_replay",
                    True,
                    "collision-checked joint target accepted, max_plan_delta="
                    f"{self.pre_place_joint_replay_max_plan_delta_rad:.6f}rad",
                )
            self.current_start_state = self.end_state_from_trajectory(trajectory)
            self.handle_successful_trajectory(
                "ompl_to_pre_place",
                "pre_place_pose",
                trajectory,
                "descent_prevalidated",
                self.after_pre_place,
                display_start_state,
                self.plan_pre_place_candidate,
            )

        def retry_or_fail_pre_place_candidate(self, reason: str) -> None:
            self.record_step(
                "pre_place_candidate_rejected",
                False,
                (
                    f"{reason}, candidate={self.pre_place_candidate_attempt_count}/"
                    f"{self.pre_place_candidate_attempts}"
                ),
            )
            if self.pre_place_candidate_attempt_count < self.pre_place_candidate_attempts:
                self.get_logger().warn(
                    "Pre-place candidate cannot complete the vertical descent; replanning."
                )
                self.plan_pre_place_candidate()
                return
            self.record_step(
                "direct_place_fallback_triggered",
                False,
                f"pre-place candidates exhausted: {reason}",
            )
            self.plan_direct_place_candidate()

        def plan_direct_place_candidate(self) -> None:
            if self.candidate is None:
                self.finish_failed("direct-place candidate planning: candidate missing")
                return
            place_pose = self.candidate.get("place_pose")
            if not isinstance(place_pose, dict):
                self.finish_failed("direct-place candidate planning: place_pose missing")
                return
            self.direct_place_candidate_attempt_count += 1
            planner_id = self.planner_ids[0]
            goal = MoveGroup.Goal()
            goal.request = self.make_motion_plan_request(
                self.to_pose_stamped(place_pose),
                self.measured_robot_state() or self.current_start_state,
                constrain_orientation=True,
                planner_id=planner_id,
            )
            if self.numeric_limits_policy == 'none':
                goal.request.max_velocity_scaling_factor = self.payload_transfer_velocity_scaling_factor
                goal.request.max_acceleration_scaling_factor = self.payload_transfer_velocity_scaling_factor
            goal.planning_options = self.make_planning_options()
            goal.planning_options.plan_only = True
            self.get_logger().warn(
                "Planning direct-place candidate with retreat prevalidation "
                f"({self.direct_place_candidate_attempt_count}/"
                f"{self.direct_place_candidate_attempts})."
            )
            from rosidl_runtime_py.convert import message_to_ordereddict
            if len(self.direct_place_goal_requests) >= self.direct_place_candidate_attempts:
                self.finish_failed('direct-place goal request count exceeds candidate bound')
                return
            self.direct_place_goal_requests.append(dict(
                attempt=self.direct_place_candidate_attempt_count, executed=False,
                target_hand_pose=deepcopy(place_pose), request=message_to_ordereddict(goal.request)))
            future = self.move_client.send_goal_async(goal)
            future.add_done_callback(self.on_direct_place_candidate_goal)

        def on_direct_place_candidate_goal(self, future) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.retry_or_fail_direct_place_candidate("goal rejected")
                return
            goal_handle.get_result_async().add_done_callback(
                self.on_direct_place_candidate_result
            )

        def on_direct_place_candidate_result(self, future) -> None:
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code.val)
            success = result_wrapper.status == GoalStatus.STATUS_SUCCEEDED and error_code == 1
            if not success:
                self.retry_or_fail_direct_place_candidate(
                    f"planner_id={self.planner_ids[0]}, "
                    f"action_status={result_wrapper.status}, moveit_error_code={error_code}"
                )
                return
            trajectory = result_wrapper.result.planned_trajectory
            position_rows = [
                [float(value) for value in point.positions]
                for point in trajectory.joint_trajectory.points
            ]
            path_length = joint_path_length(position_rows)
            if path_length > self.place_transfer_max_joint_path_length:
                self.retry_or_fail_direct_place_candidate(
                    f"joint_path_length={path_length:.3f}rad exceeds transfer limit "
                    f"{self.place_transfer_max_joint_path_length:.3f}rad"
                )
                return
            end_state = self.end_state_from_trajectory(trajectory)
            if end_state is None:
                self.retry_or_fail_direct_place_candidate(
                    "planned trajectory has no joint endpoint"
                )
                return
            if self.candidate is None or not isinstance(
                self.candidate.get("pre_place_pose"),
                dict,
            ):
                self.finish_failed("direct-place retreat validation: pre_place_pose missing")
                return
            request = self.make_cartesian_request(
                self.candidate["pre_place_pose"],
                self.cartesian_retry_max_step,
                start_state_override=end_state,
                step_name="cartesian_retreat",
            )
            if getattr(self, 'payload_contact_policy', 'legacy') != 'legacy':
                from concurrent.futures import Future
                from types import SimpleNamespace
                from .placement_fallback import prevalidate_direct_retreat
                check = dict(stage='direct_place_retreat', executed=False,
                    required_fraction=self.required_cartesian_fraction('cartesian_retreat'), success=False,
                    goal_attempt=self.direct_place_candidate_attempt_count,
                    target_hand_pose=deepcopy(self.candidate['place_pose']))
                self.placement_fallback_checks.append(check)

                def predicted(response):
                    fraction = float(response.fraction)
                    check.update(fraction=fraction, moveit_error_code=int(response.error_code.val),
                        success=isfinite(fraction) and check['required_fraction'] <= fraction <= 1.
                        and response.error_code.val == 1)
                    completed = Future()
                    completed.set_result(SimpleNamespace(fraction=response.fraction, error_code=response.error_code,
                        solution=response.trajectory))
                    self.on_direct_place_retreat_validation(completed, trajectory,
                        getattr(result_wrapper.result, 'trajectory_start', None),
                        float(getattr(result_wrapper.result, 'planning_time', 0.0)), path_length)

                def rejected(reason):
                    check['reason'] = str(reason)
                    self.retry_or_fail_direct_place_candidate(str(reason))

                try:
                    prevalidate_direct_retreat(self, trajectory, request, check, predicted, rejected)
                except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
                    check['reason'] = str(error)
                    self.finish_failed('direct-place retreat source: ' + str(error))
                return
            retreat_future = self.cartesian_client.call_async(request)
            retreat_future.add_done_callback(
                lambda done_future: self.on_direct_place_retreat_validation(
                    done_future,
                    trajectory,
                    getattr(result_wrapper.result, "trajectory_start", None),
                    float(getattr(result_wrapper.result, "planning_time", 0.0)),
                    path_length,
                )
            )

        def on_direct_place_retreat_validation(
            self,
            future,
            trajectory,
            display_start_state: Optional[RobotState],
            planning_time_s: float,
            path_length: float,
        ) -> None:
            try:
                response = future.result()
            except Exception as exc:
                self.retry_or_fail_direct_place_candidate(str(exc))
                return
            fraction = float(response.fraction)
            error_code = int(response.error_code.val)
            required_fraction = self.required_cartesian_fraction("cartesian_retreat")
            reason = (
                f"fraction={fraction:.3f}, required={required_fraction:.3f}, "
                f"moveit_error_code={error_code}"
            )
            if not isfinite(fraction) or not required_fraction <= fraction <= 1.0 or error_code != 1:
                self.retry_or_fail_direct_place_candidate(reason)
                return
            self.ompl_metrics.append(
                {
                    "step": "ompl_to_place_fallback",
                    "planner_id": self.planner_ids[0],
                    "planning_time_s": planning_time_s,
                    "joint_path_length_rad": path_length,
                    "trajectory_points": len(trajectory.joint_trajectory.points),
                }
            )
            self.record_step("direct_place_retreat_validation", True, reason)
            self.current_start_state = self.end_state_from_trajectory(trajectory)
            self.handle_successful_trajectory(
                "ompl_to_place_fallback",
                "place_pose",
                trajectory,
                "retreat_prevalidated",
                self.after_direct_place_transfer,
                display_start_state,
            )

        def retry_or_fail_direct_place_candidate(self, reason: str) -> None:
            self.record_step(
                "direct_place_candidate_rejected",
                False,
                (
                    f"{reason}, candidate={self.direct_place_candidate_attempt_count}/"
                    f"{self.direct_place_candidate_attempts}"
                ),
            )
            if self.direct_place_candidate_attempt_count < self.direct_place_candidate_attempts:
                self.plan_direct_place_candidate()
                return
            self.finish_failed(f"direct-place candidate validation failed: {reason}")

        def after_pre_place(self) -> None:
            if getattr(self,'loaded_reverse_branch_policy','none')!='none':
                from .private_loaded_reverse import verify_post_transfer
                verify_post_transfer(self,lambda:self.with_payload_contacts('ATTACHED_DESCENT',self.after_pre_place_contact))
                return
            self.with_payload_contacts('ATTACHED_DESCENT', self.after_pre_place_contact)

        def after_pre_place_contact(self) -> None:
            if (
                (not self.execute_trajectories or self.visualize_only_execution)
                and self.prevalidated_place_descent_trajectory is not None
            ):
                trajectory = self.prevalidated_place_descent_trajectory
                display_start_state = self.prevalidated_place_descent_start_state
                self.prevalidated_place_descent_trajectory = None
                self.prevalidated_place_descent_start_state = None
                self.current_start_state = self.end_state_from_trajectory(trajectory)
                if self.current_start_state is None:
                    self.finish_failed(
                        "cartesian_place_descent_prevalidated: trajectory has no joint endpoint"
                    )
                    return
                self.record_step(
                    "place_descent_start_readiness",
                    True,
                    "prevalidated virtual trajectory reused without measured TF",
                )
                self.handle_successful_trajectory(
                    "cartesian_place_descent_prevalidated",
                    "place_pose",
                    trajectory,
                    "collision_checked_prevalidated_descent",
                    self.after_place_descent,
                    display_start_state,
                )
                return
            self.place_descent_start_wait_count = 0
            self.wait_for_place_descent_start()

        def wait_for_place_descent_start(self) -> None:
            if self.place_descent_start_wait_timer is not None:
                self.place_descent_start_wait_timer.cancel()
                self.place_descent_start_wait_timer = None
            if self.candidate is None:
                self.finish_failed("place descent readiness: candidate missing")
                return
            pre_place_pose = self.candidate.get("pre_place_pose")
            if not isinstance(pre_place_pose, dict):
                self.finish_failed("place descent readiness: pre_place_pose missing")
                return
            if not self.execute_trajectories or self.visualize_only_execution:
                self.record_step(
                    "place_descent_start_readiness",
                    True,
                    "virtual planned state accepted without measured TF",
                )
                self.begin_staged_place_descent()
                return
            if self.pre_place_joint_replay_positions:
                self.wait_for_replayed_place_descent_start()
                return
            current_hand = self.current_end_effector_position(
                str(pre_place_pose["frame_id"])
            )
            target_position = tuple(
                float(pre_place_pose["position"][axis])
                for axis in ("x", "y", "z")
            )
            error = (
                translation_distance(
                    tuple(
                        current - target
                        for current, target in zip(current_hand, target_position)
                    )
                )
                if current_hand is not None
                else None
            )
            delta = (
                tuple(
                    current - target
                    for current, target in zip(current_hand, target_position)
                )
                if current_hand is not None
                else None
            )
            if error is not None and error <= self.place_descent_start_tolerance_m:
                self.record_step(
                    "place_descent_start_readiness",
                    True,
                    (
                        f"position_error={error:.4f}m, tolerance="
                        f"{self.place_descent_start_tolerance_m:.4f}m, polls="
                        f"{self.place_descent_start_wait_count}, alignments="
                        f"{self.place_descent_start_alignment_retry_count}"
                    ),
                )
                self.begin_staged_place_descent()
                return
            maximum_polls = max(
                1,
                int(
                    self.place_descent_start_timeout_s
                    / self.place_descent_start_poll_s
                ),
            )
            if self.place_descent_start_wait_count >= maximum_polls:
                reason = (
                    "hand transform unavailable"
                    if error is None
                    else (
                        f"position_error={error:.4f}m exceeds tolerance="
                        f"{self.place_descent_start_tolerance_m:.4f}m, "
                        f"dx={delta[0]:.4f}m, dy={delta[1]:.4f}m, "
                        f"dz={delta[2]:.4f}m"
                    )
                )
                if (
                    error is not None
                    and self.place_descent_start_alignment_retry_count
                    < self.place_descent_start_max_alignment_retries
                ):
                    self.place_descent_start_alignment_retry_count += 1
                    self.record_step(
                        "place_descent_start_alignment_recovery",
                        True,
                        (
                            f"{reason}, attempt="
                            f"{self.place_descent_start_alignment_retry_count}/"
                            f"{self.place_descent_start_max_alignment_retries}"
                        ),
                    )
                    self.place_descent_start_wait_count = 0
                    self.plan_cartesian_step(
                        "cartesian_pre_place_alignment",
                        "pre_place_pose",
                        self.after_pre_place_alignment_recovery,
                    )
                    return
                self.record_step("place_descent_start_readiness", False, reason)
                self.finish_failed(f"place_descent_start_readiness failed: {reason}")
                return
            self.place_descent_start_wait_count += 1
            self.place_descent_start_wait_timer = self.create_timer(
                self.place_descent_start_poll_s,
                self.wait_for_place_descent_start,
            )

        def wait_for_replayed_place_descent_start(self) -> None:
            current_positions = None
            if self.latest_joint_state is not None:
                current_positions = ordered_joint_positions(
                    list(self.latest_joint_state.name),
                    list(self.latest_joint_state.position),
                )
            joint_error = max_joint_position_delta(
                current_positions or [],
                self.pre_place_joint_replay_positions,
            )
            tolerance = max(
                self.pre_place_joint_replay_tolerance_rad,
                self.arm_execution_endpoint_acceptance_tolerance_rad,
            )
            if joint_error is not None and joint_error <= tolerance:
                self.record_step(
                    "place_descent_start_readiness",
                    True,
                    (
                        "paired joint-state replay accepted without Cartesian "
                        f"realignment, max_joint_delta={joint_error:.4f}rad, "
                        f"tolerance={tolerance:.4f}rad, polls="
                        f"{self.place_descent_start_wait_count}"
                    ),
                )
                self.begin_staged_place_descent()
                return
            maximum_polls = max(
                1,
                int(
                    self.place_descent_start_timeout_s
                    / self.place_descent_start_poll_s
                ),
            )
            if self.place_descent_start_wait_count >= maximum_polls:
                reason = (
                    "measured Panda arm joints unavailable"
                    if joint_error is None
                    else (
                        f"max_joint_delta={joint_error:.4f}rad exceeds paired "
                        f"replay tolerance={tolerance:.4f}rad"
                    )
                )
                self.record_step("place_descent_start_readiness", False, reason)
                self.finish_failed(f"place_descent_start_readiness failed: {reason}")
                return
            self.place_descent_start_wait_count += 1
            self.place_descent_start_wait_timer = self.create_timer(
                self.place_descent_start_poll_s,
                self.wait_for_place_descent_start,
            )

        def after_pre_place_alignment_recovery(self) -> None:
            self.place_descent_start_wait_count = 0
            self.wait_for_place_descent_start()

        def on_servo_status(self, message: ServoStatus) -> None:
            code = int(message.code)
            text = str(message.message)
            self.latest_servo_status_code = code
            self.latest_servo_status_message = text
            item = {"code": code, "message": text}
            if not self.servo_status_history or item != self.servo_status_history[-1]:
                self.servo_status_history.append(item)
            if self.servo_descent_active and code == 4:
                self.servo_collision_deceleration_seen_in_stage = True

        def publish_servo_descent_velocity(self, velocity_z: float) -> None:
            message = TwistStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.servo_descent_frame_id or "panda_link0"
            message.twist.linear.z = float(velocity_z)
            self.servo_twist_publisher.publish(message)

        def stop_servo_descent_output(self) -> None:
            if getattr(self, "servo_descent_timer", None) is not None:
                self.servo_descent_timer.cancel()
                self.servo_descent_timer = None
            if getattr(self, "servo_descent_active", False):
                self.publish_servo_descent_velocity(0.0)
            self.servo_descent_target_z = None
            self.servo_descent_stage_started_ns = None
            self.servo_watchdog_last_check_ns = None

        def begin_servo_place_descent(self) -> None:
            if not self.servo_switch_client.service_is_ready():
                self.finish_failed(
                    f"servo_place_descent: service unavailable: {self.servo_switch_service}"
                )
                return
            if not self.servo_pause_client.service_is_ready():
                self.finish_failed(
                    f"servo_place_descent: service unavailable: {self.servo_pause_service}"
                )
                return
            self.latest_servo_status_code = None
            self.latest_servo_status_message = ""
            self.servo_status_history = []
            request = ServoCommandType.Request()
            request.command_type = ServoCommandType.Request.TWIST
            self.servo_switch_client.call_async(request).add_done_callback(
                self.on_servo_command_type_switched
            )

        def on_servo_command_type_switched(self, future) -> None:
            try:
                response = future.result()
            except Exception as exc:
                self.finish_failed(f"servo_place_descent: command switch failed: {exc}")
                return
            if not response.success:
                self.finish_failed("servo_place_descent: TWIST command mode rejected")
                return
            request = SetBool.Request()
            request.data = False
            self.servo_pause_client.call_async(request).add_done_callback(
                self.on_servo_descent_unpaused
            )

        def on_servo_descent_unpaused(self, future) -> None:
            try:
                response = future.result()
            except Exception as exc:
                self.finish_failed(f"servo_place_descent: unpause failed: {exc}")
                return
            if not response.success:
                self.finish_failed(
                    f"servo_place_descent: unpause rejected: {response.message}"
                )
                return
            self.servo_descent_active = True
            self.record_step(
                "servo_place_descent_started",
                True,
                (
                    f"speed={self.servo_descent_speed_mps:.4f}m/s, "
                    f"period={self.servo_command_period_s:.3f}s"
                ),
            )
            self.plan_next_place_descent_stage()

        def pause_servo_place_descent(self, next_callback) -> None:
            self.stop_servo_descent_output()
            if not self.servo_descent_active:
                next_callback()
                return

            request = SetBool.Request()
            request.data = True

            def paused(future) -> None:
                try:
                    response = future.result()
                except Exception as exc:
                    self.servo_descent_active = False
                    self.finish_failed(f"servo_place_descent: pause failed: {exc}")
                    return
                self.servo_descent_active = False
                if not response.success:
                    self.finish_failed(
                        f"servo_place_descent: pause rejected: {response.message}"
                    )
                    return
                self.record_step(
                    "servo_place_descent_paused",
                    True,
                    "Servo paused before gripper release",
                )
                next_callback()

            self.servo_pause_client.call_async(request).add_done_callback(paused)

        def abort_servo_place_descent(self, reason: str) -> None:
            self.stop_servo_descent_output()
            stop_command_ns = self.get_clock().now().nanoseconds
            stop_monotonic_ns = time.monotonic_ns()
            if "watchdog:" in reason.lower():
                self.servo_watchdog_abort_stop_command_ns = stop_command_ns
                self.servo_watchdog_abort_stop_monotonic_ns = stop_monotonic_ns
                self.servo_watchdog_abort_stage = self.place_descent_stage_index + 1
                self.servo_watchdog_abort_reason = reason
            if (
                self.servo_fault_injection_triggered
                and self.servo_fault_injection_expected_ns is not None
                and self.servo_fault_stop_command_ns is None
            ):
                self.servo_fault_stop_command_ns = stop_command_ns
                self.servo_watchdog_stop_latency_s = max(
                    0.0,
                    (
                        self.servo_fault_stop_command_ns
                        - self.servo_fault_injection_expected_ns
                    )
                    * 1e-9,
                )
                self.record_step(
                    "servo_watchdog_safe_stop",
                    True,
                    (
                        f"fault={self.servo_fault_injection_type}, "
                        f"stage={self.servo_fault_injection_observed_stage}, "
                        f"latency={self.servo_watchdog_stop_latency_s:.4f}s"
                    ),
                )
            if self.servo_descent_active and self.servo_pause_client.service_is_ready():
                request = SetBool.Request()
                request.data = True
                self.servo_pause_client.call_async(request)
            self.servo_descent_active = False
            self.finish_failed(reason)

        def start_servo_cartesian_fallback(self, reason: str) -> None:
            """Pause Servo and replan the current and remaining stages from feedback."""
            self.stop_servo_descent_output()

            def continue_with_cartesian(pause_reason: str) -> None:
                self.servo_descent_active = False
                self.servo_cartesian_fallback_used = True
                self.servo_cartesian_fallback_count += 1
                self.record_step(
                    "servo_place_descent_cartesian_fallback",
                    False,
                    f"{reason}; {pause_reason}",
                )
                self.current_start_state = (
                    self.measured_robot_state() or self.current_start_state
                )
                self.plan_next_place_descent_stage()

            if not self.servo_pause_client.service_is_ready():
                self.servo_descent_active = False
                self.finish_failed(
                    f"{reason}; Servo pause service unavailable for fallback"
                )
                return
            request = SetBool.Request()
            request.data = True

            def paused(future) -> None:
                try:
                    response = future.result()
                except Exception as exc:
                    self.servo_descent_active = False
                    self.finish_failed(f"{reason}; Servo pause failed: {exc}")
                    return
                if not response.success:
                    self.servo_descent_active = False
                    self.finish_failed(
                        f"{reason}; Servo pause rejected: {response.message}"
                    )
                    return
                continue_with_cartesian("Servo paused; collision-checked replan")

            self.servo_pause_client.call_async(request).add_done_callback(paused)

        def start_servo_place_descent_stage(
            self,
            target_pose: Dict[str, object],
        ) -> None:
            position = target_pose.get("position")
            if not isinstance(position, dict):
                self.abort_servo_place_descent(
                    "servo_place_descent: target position unavailable"
                )
                return
            self.servo_descent_frame_id = str(target_pose["frame_id"])
            measured = self.current_end_effector_position(
                self.servo_descent_frame_id
            )
            if measured is None:
                self.abort_servo_place_descent(
                    "servo_place_descent: measured hand transform unavailable"
                )
                return
            horizontal_error = sqrt(
                (measured[0] - float(position["x"])) ** 2
                + (measured[1] - float(position["y"])) ** 2
            )
            if horizontal_error > self.place_descent_stage_max_horizontal_motion_m:
                self.abort_servo_place_descent(
                    "servo_place_descent: horizontal target mismatch "
                    f"{horizontal_error:.4f}m exceeds "
                    f"{self.place_descent_stage_max_horizontal_motion_m:.4f}m"
                )
                return
            self.servo_descent_target_z = float(position["z"])
            distance = abs(self.servo_descent_target_z - measured[2])
            self.servo_descent_stage_timeout_s = (
                distance / self.servo_descent_speed_mps
                + self.servo_stage_timeout_margin_s
            )
            self.servo_descent_stage_started_ns = self.get_clock().now().nanoseconds
            self.servo_watchdog_last_check_ns = None
            self.servo_collision_deceleration_seen_in_stage = False
            stage_number = self.place_descent_stage_index + 1
            self.publish_demo_state(
                (
                    f"servo_place_descent_stage_{stage_number}_of_"
                    f"{len(self.place_descent_stage_pose_keys)}"
                ),
                self.place_descent_stage_pose_keys[self.place_descent_stage_index],
                "executing",
            )
            self.servo_descent_timer = self.create_timer(
                self.servo_command_period_s,
                self.update_servo_place_descent_stage,
            )

        def update_servo_place_descent_stage(self) -> None:
            if (
                not self.active
                or not self.servo_descent_active
                or self.servo_descent_target_z is None
                or self.servo_descent_stage_started_ns is None
            ):
                self.stop_servo_descent_output()
                return
            if self.latest_servo_status_code in SERVO_HALT_STATUS_CODES:
                reason = (
                    "servo_place_descent: Servo halted with code="
                    f"{self.latest_servo_status_code}, message="
                    f"{self.latest_servo_status_message}"
                )
                if servo_halt_allows_cartesian_fallback(
                    self.latest_servo_status_code,
                    self.enable_servo_cartesian_fallback,
                ):
                    self.start_servo_cartesian_fallback(reason)
                else:
                    self.abort_servo_place_descent(reason)
                return
            measured = self.current_end_effector_position(
                self.servo_descent_frame_id
            )
            if measured is None:
                self.abort_servo_place_descent(
                    "servo_place_descent: hand transform lost during execution"
                )
                return
            elapsed_s = (
                self.get_clock().now().nanoseconds
                - self.servo_descent_stage_started_ns
            ) * 1e-9
            now_ns = self.get_clock().now().nanoseconds
            watchdog_due = (
                self.servo_watchdog_last_check_ns is None
                or (now_ns - self.servo_watchdog_last_check_ns) * 1e-9
                >= self.servo_watchdog_period_s
            )
            if watchdog_due:
                self.servo_watchdog_last_check_ns = now_ns
                self.servo_watchdog_check_count += 1
                injected_fault = "none"
                if (
                    not self.servo_fault_injection_triggered
                    and servo_fault_injection_due(
                        self.servo_fault_injection_type,
                        self.servo_fault_injection_stage,
                        self.place_descent_stage_index,
                        elapsed_s,
                        self.servo_fault_injection_delay_s,
                    )
                ):
                    injected_fault = self.servo_fault_injection_type
                    self.servo_fault_injection_triggered = True
                    self.servo_fault_injection_observed_stage = (
                        self.place_descent_stage_index + 1
                    )
                    self.servo_fault_injection_expected_ns = int(
                        self.servo_descent_stage_started_ns
                        + self.servo_fault_injection_delay_s * 1e9
                    )
                    self.record_step(
                        "servo_watchdog_fault_injected",
                        False,
                        (
                            f"fault={injected_fault}, "
                            f"stage={self.servo_fault_injection_observed_stage}, "
                            f"configured_delay={self.servo_fault_injection_delay_s:.3f}s"
                        ),
                    )
                if self.enable_tactile_grasp_supervision:
                    tactile_success, tactile_reason = self.tactile_contact_status()
                    if injected_fault == "contact_loss":
                        tactile_success = False
                        tactile_reason = "synthetic bilateral contact loss"
                    if not tactile_success:
                        self.abort_servo_place_descent(
                            "servo_place_descent watchdog: bilateral contact lost; "
                            + tactile_reason
                        )
                        return
                if self.enable_physical_grasp_verification:
                    pose_key = self.place_descent_stage_pose_keys[
                        self.place_descent_stage_index
                    ]
                    payload_error, unavailable_reason = (
                        self.current_payload_transfer_error(
                            pose_key,
                            self.place_descent_object_in_hand_pose,
                        )
                    )
                    if injected_fault == "payload_drift":
                        payload_error = (
                            self.servo_fault_injection_payload_drift_m
                        )
                        unavailable_reason = ""
                    if payload_error is None:
                        self.abort_servo_place_descent(
                            "servo_place_descent watchdog: " + unavailable_reason
                        )
                        return
                    if payload_error > self.place_descent_stage_payload_tolerance_m:
                        self.abort_servo_place_descent(
                            "servo_place_descent watchdog: payload drift="
                            f"{payload_error:.4f}m exceeds "
                            f"{self.place_descent_stage_payload_tolerance_m:.4f}m"
                        )
                        return
            remaining = self.servo_descent_target_z - measured[2]
            velocity = bounded_servo_velocity(
                remaining,
                self.servo_descent_speed_mps,
                self.servo_command_period_s,
                self.servo_stage_position_tolerance_m,
            )
            if velocity == 0.0:
                stage_number = self.place_descent_stage_index + 1
                final_error = abs(remaining)
                self.stop_servo_descent_output()
                self.record_step(
                    (
                        f"servo_place_descent_stage_{stage_number}_of_"
                        f"{len(self.place_descent_stage_pose_keys)}"
                    ),
                    True,
                    (
                        f"endpoint_error={final_error:.4f}m, "
                        f"elapsed={elapsed_s:.2f}s, status="
                        f"{self.latest_servo_status_code}"
                    ),
                )
                self.after_place_descent_stage()
                return
            if elapsed_s > self.servo_descent_stage_timeout_s:
                if servo_collision_limited_endpoint_acceptable(
                    remaining,
                    self.place_descent_stage_index,
                    len(self.place_descent_stage_pose_keys),
                    self.servo_collision_deceleration_seen_in_stage,
                    self.servo_collision_limited_acceptance_m,
                ):
                    stage_number = self.place_descent_stage_index + 1
                    self.stop_servo_descent_output()
                    self.record_step(
                        (
                            f"servo_place_descent_stage_{stage_number}_of_"
                            f"{len(self.place_descent_stage_pose_keys)}"
                        ),
                        True,
                        (
                            "collision_limited_endpoint, remaining="
                            f"{remaining:.4f}m, elapsed={elapsed_s:.2f}s, "
                            f"acceptance={self.servo_collision_limited_acceptance_m:.4f}m"
                        ),
                    )
                    self.after_place_descent_stage()
                    return
                self.abort_servo_place_descent(
                    "servo_place_descent: stage timeout, remaining="
                    f"{remaining:.4f}m after {elapsed_s:.2f}s"
                )
                return
            self.publish_servo_descent_velocity(velocity)

        def begin_staged_place_descent(self) -> None:
            if not self.verify_payload_after_transfer("pre_place_pose"):
                return
            if not self.capture_place_descent_payload_anchor():
                return
            self.capture_place_descent_reference()
            if self.candidate is None:
                self.finish_failed("place descent: candidate missing")
                return
            pre_place_pose = self.candidate.get("pre_place_pose")
            place_pose = self.candidate.get("place_pose")
            if not isinstance(pre_place_pose, dict) or not isinstance(
                place_pose,
                dict,
            ):
                self.finish_failed("place descent: staged poses unavailable")
                return
            if not self.execute_trajectories or self.visualize_only_execution:
                measured_start_position = tuple(
                    float(pre_place_pose["position"][axis])
                    for axis in ("x", "y", "z")
                )
            else:
                measured_start_position = self.current_end_effector_position(
                    str(pre_place_pose["frame_id"])
                )
            if measured_start_position is None:
                self.finish_failed("place descent: measured hand transform unavailable")
                return
            stages, path_anchor_offset = anchored_place_descent_poses(
                pre_place_pose,
                place_pose,
                measured_start_position,
                self.place_descent_stage_count,
            )
            fixed_goal=(getattr(self,'loaded_reverse_branch_policy','none')!='none'
                        or getattr(self,'enable_calibrated_suffix',False) or getattr(self,'online_outside_connection',False))
            if fixed_goal:
                stages=interpolated_place_descent_poses(pre_place_pose,place_pose,self.place_descent_stage_count)
                self.record_step('private_loaded_fixed_object_goal',True,
                    'measured start residual retained as diagnostics; placement goal not translated')
            self.record_step(
                "place_descent_path_anchor",
                True,
                (
                    f"dx={path_anchor_offset[0]:.4f}m, "
                    f"dy={path_anchor_offset[1]:.4f}m, "
                    f"dz={path_anchor_offset[2]:.4f}m, " +
                    ("fixed placement goal retained; measured residual diagnostic only"
                     if fixed_goal else
                     "contact-zone descent translated to measured pre-place pose")
                ),
            )
            self.place_descent_stage_pose_keys = []
            self.place_descent_stage_diagnostics = []
            self.place_descent_stage_index = 0
            for index, pose in enumerate(stages, start=1):
                key = f"place_descent_stage_{index}_pose"
                self.candidate[key] = pose
                self.place_descent_stage_pose_keys.append(key)
            if self.place_descent_backend == "servo":
                self.begin_servo_place_descent()
            else:
                self.plan_next_place_descent_stage()

        def plan_next_place_descent_stage(self) -> None:
            if self.place_descent_stage_index >= len(
                self.place_descent_stage_pose_keys
            ):
                if self.place_descent_backend == "servo":
                    self.pause_servo_place_descent(self.after_place_descent)
                else:
                    self.after_place_descent()
                return
            key = self.place_descent_stage_pose_keys[
                self.place_descent_stage_index
            ]
            target_pose = self.candidate.get(key) if self.candidate is not None else None
            if not isinstance(target_pose, dict):
                self.finish_failed(f"place descent: {key} unavailable")
                return
            if self.latest_physical_target_pose is not None:
                self.place_descent_stage_reference_target_pose = tuple(
                    float(value) for value in self.latest_physical_target_pose
                )
            if not self.execute_trajectories or self.visualize_only_execution:
                self.place_descent_stage_reference_hand_pose = tuple(
                    float(target_pose["position"][axis])
                    for axis in ("x", "y", "z")
                )
            else:
                self.place_descent_stage_reference_hand_pose = (
                    self.current_end_effector_position(str(target_pose["frame_id"]))
                )
            if self.place_descent_stage_reference_hand_pose is None:
                self.finish_failed("place descent: hand transform unavailable")
                return
            stage_number = self.place_descent_stage_index + 1
            if (
                self.place_descent_backend == "servo"
                and not self.servo_cartesian_fallback_used
            ):
                self.start_servo_place_descent_stage(target_pose)
                return
            self.plan_cartesian_step(
                (
                    f"cartesian_place_descent_stage_{stage_number}_of_"
                    f"{len(self.place_descent_stage_pose_keys)}"
                ),
                key,
                self.after_place_descent_stage,
            )

        def after_place_descent_stage(self) -> None:
            stage_number = self.place_descent_stage_index + 1
            key = self.place_descent_stage_pose_keys[
                self.place_descent_stage_index
            ]
            if not self.verify_place_descent_stage_motion(stage_number):
                return
            if not self.verify_payload_after_transfer(
                key,
                tolerance_m=self.place_descent_stage_payload_tolerance_m,
                step_name="place_descent_payload_check",
                object_in_hand_pose_override=(
                    self.place_descent_object_in_hand_pose
                ),
            ):
                return
            tactile_success, tactile_reason = self.tactile_contact_status()
            self.record_step(
                "place_descent_tactile_check",
                tactile_success,
                f"stage={stage_number}; {tactile_reason}",
            )
            if self.enable_tactile_grasp_supervision and not tactile_success:
                self.finish_failed(
                    f"place_descent_tactile_check failed at stage {stage_number}: "
                    f"{tactile_reason}"
                )
                return
            self.payload_transfer_execution_replan_count = 0
            self.place_descent_stage_index += 1
            self.plan_next_place_descent_stage()

        def verify_place_descent_stage_motion(self, stage_number: int) -> bool:
            if not self.enable_physical_grasp_verification:
                self.record_step(
                    "place_descent_stage_motion",
                    True,
                    (
                        f"stage={stage_number}/{len(self.place_descent_stage_pose_keys)}; "
                        "payload-motion check skipped for unloaded control trial"
                    ),
                )
                return True
            before = self.place_descent_stage_reference_target_pose
            after = self.latest_physical_target_pose
            before_hand = self.place_descent_stage_reference_hand_pose
            key = self.place_descent_stage_pose_keys[
                self.place_descent_stage_index
            ]
            target_pose = self.candidate.get(key) if self.candidate is not None else None
            frame_id = (
                str(target_pose["frame_id"])
                if isinstance(target_pose, dict)
                else ""
            )
            after_hand = self.current_end_effector_position(frame_id)
            if (
                before is None
                or after is None
                or before_hand is None
                or after_hand is None
            ):
                self.finish_failed(
                    f"place_descent_stage_{stage_number}: target or hand pose unavailable"
                )
                return False
            motion = place_descent_stage_motion_diagnostic(
                before,
                after,
                before_hand,
                after_hand,
            )
            horizontal = motion["horizontal_motion_m"]
            success = place_descent_stage_path_is_safe(
                motion,
                self.place_descent_stage_max_horizontal_motion_m,
            )
            diagnostic = {"stage": stage_number, **motion, "success": success}
            self.place_descent_stage_diagnostics.append(diagnostic)
            reason = (
                f"stage={stage_number}/{len(self.place_descent_stage_pose_keys)}, "
                f"dx={motion['dx_m']:.4f}m, dy={motion['dy_m']:.4f}m, "
                f"dz={motion['dz_m']:.4f}m, "
                f"horizontal={horizontal:.4f}m, max_horizontal="
                f"{self.place_descent_stage_max_horizontal_motion_m:.4f}m, "
                f"hand_horizontal={motion['hand_horizontal_motion_m']:.4f}m, "
                f"translation_only_payload_residual="
                f"{motion['payload_relative_horizontal_m']:.4f}m"
            )
            self.record_step("place_descent_stage_motion", success, reason)
            if not success:
                self.finish_failed(f"place_descent_stage_motion failed: {reason}")
            return success

        def current_end_effector_position(
            self,
            frame_id: str,
        ) -> Optional[Tuple[float, float, float]]:
            if not frame_id:
                return None
            try:
                transform = self.tf_buffer.lookup_transform(
                    frame_id,
                    self.end_effector_link,
                    Time(),
                )
            except TransformException as exc:
                self.get_logger().warn(
                    f"End-effector transform unavailable in {frame_id}: {exc}"
                )
                return None
            translation = transform.transform.translation
            return (
                float(translation.x),
                float(translation.y),
                float(translation.z),
            )

        def after_direct_place_transfer(self) -> None:
            self.with_payload_contacts('ATTACHED_DESCENT', self.after_direct_place_transfer_contact)

        def after_direct_place_transfer_contact(self) -> None:
            if not self.verify_payload_after_transfer("place_pose"):
                return
            self.capture_place_descent_reference()
            self.after_place_descent()

        def capture_place_descent_reference(self) -> None:
            if self.latest_physical_target_pose is None:
                return
            self.place_descent_reference_target_pose = tuple(
                float(value) for value in self.latest_physical_target_pose
            )
            self.place_descent_diagnostic_recorded = False

        def capture_place_descent_payload_anchor(self) -> bool:
            if getattr(self,'loaded_reverse_branch_policy','none')!='none':
                if self.candidate is None or not isinstance(self.candidate.get('object_in_hand_pose'),dict):
                    self.finish_failed('private loaded descent calibrated anchor unavailable');return False
                self.place_descent_object_in_hand_pose=deepcopy(self.candidate['object_in_hand_pose'])
                self.place_descent_payload_reanchor_delta_m=0.
                self.record_step('place_descent_payload_reanchor',True,'verified owned calibrated anchor retained without nominal correction')
                return True
            if not self.enable_physical_grasp_verification:
                if self.candidate is None:
                    self.finish_failed(
                        "place_descent_payload_reanchor: candidate unavailable"
                    )
                    return False
                nominal_local = self.candidate.get("object_in_hand_pose")
                if not isinstance(nominal_local, dict):
                    self.finish_failed(
                        "place_descent_payload_reanchor: payload transform unavailable"
                    )
                    return False
                self.place_descent_object_in_hand_pose = deepcopy(nominal_local)
                self.place_descent_payload_reanchor_delta_m = 0.0
                self.record_step(
                    "place_descent_payload_reanchor",
                    True,
                    "nominal hand/object anchor used for unloaded control trial",
                )
                return True
            if (
                self.candidate is None
                or self.latest_physical_target_pose is None
                or self.physical_target_reference_pose is None
            ):
                self.finish_failed("place_descent_payload_reanchor: target unavailable")
                return False
            object_pose = self.candidate.get("object_pose")
            original_local = self.candidate.get("object_in_hand_pose")
            if not isinstance(object_pose, dict) or not isinstance(
                original_local,
                dict,
            ):
                self.finish_failed(
                    "place_descent_payload_reanchor: payload transform unavailable"
                )
                return False
            frame_id = str(object_pose["frame_id"])
            try:
                transform = self.tf_buffer.lookup_transform(
                    frame_id,
                    self.end_effector_link,
                    Time(),
                )
            except TransformException as exc:
                self.finish_failed(
                    f"place_descent_payload_reanchor: hand TF unavailable: {exc}"
                )
                return False
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            measured_hand_pose = {
                "frame_id": frame_id,
                "position": {
                    "x": float(translation.x),
                    "y": float(translation.y),
                    "z": float(translation.z),
                },
                "orientation": {
                    "x": float(rotation.x),
                    "y": float(rotation.y),
                    "z": float(rotation.z),
                    "w": float(rotation.w),
                },
            }
            measured_local = calibrated_object_in_hand_pose(
                measured_hand_pose,
                object_pose,
                self.latest_physical_target_pose,
                self.physical_target_reference_pose,
            )
            original_position = original_local["position"]
            measured_position = measured_local["position"]
            self.place_descent_payload_reanchor_delta_m = translation_distance(
                tuple(
                    float(measured_position[axis]) - float(original_position[axis])
                    for axis in ("x", "y", "z")
                )
            )
            self.place_descent_object_in_hand_pose = measured_local
            self.record_step(
                "place_descent_payload_reanchor",
                True,
                (
                    "fixed pre-place hand/object anchor captured, inherited_offset="
                    f"{self.place_descent_payload_reanchor_delta_m:.4f}m"
                ),
            )
            return True

        def record_place_descent_diagnostics(self) -> None:
            if (
                self.place_descent_diagnostic_recorded
                or self.place_descent_reference_target_pose is None
                or self.latest_physical_target_pose is None
            ):
                return
            before = self.place_descent_reference_target_pose
            after = self.latest_physical_target_pose
            dx = float(after[0]) - float(before[0])
            dy = float(after[1]) - float(before[1])
            dz = float(after[2]) - float(before[2])
            horizontal = sqrt(dx * dx + dy * dy)
            total = sqrt(horizontal * horizontal + dz * dz)
            self.place_descent_horizontal_motion_m = horizontal
            self.place_descent_vertical_motion_m = abs(dz)
            self.place_descent_motion_m = total
            tactile_success, tactile_reason = self.tactile_contact_status()
            self.record_step(
                "place_descent_payload_motion",
                horizontal <= self.place_feedback_tolerance_m,
                (
                    f"dx={dx:.4f}m, dy={dy:.4f}m, dz={dz:.4f}m, "
                    f"horizontal={horizontal:.4f}m, total={total:.4f}m, "
                    f"bilateral_contact={tactile_success}; {tactile_reason}"
                ),
            )
            self.place_descent_diagnostic_recorded = True

        def after_place_descent(self) -> None:
            if not self.enable_physical_grasp_verification:
                self.finish_success()
                return
            if self.place_feedback_settle_s <= 0.0:
                self.evaluate_place_feedback()
                return
            if self.place_feedback_timer is not None:
                self.place_feedback_timer.cancel()
            self.place_feedback_timer = self.create_timer(
                self.place_feedback_settle_s,
                self.evaluate_place_feedback,
            )

        def evaluate_place_feedback(self) -> None:
            if self.place_feedback_timer is not None:
                self.place_feedback_timer.cancel()
                self.place_feedback_timer = None
            if (
                self.candidate is None
                or self.latest_physical_target_pose is None
                or self.physical_target_reference_pose is None
            ):
                self.finish_failed("place_feedback_check: target pose unavailable")
                return
            self.record_place_descent_diagnostics()
            if getattr(self,'outside_branch_proposals',False) and not self.check_outside_upright('place_feedback'):return
            object_pose = self.candidate.get("object_pose")
            desired_pose = self.candidate.get("desired_place_object_pose")
            if not isinstance(object_pose, dict) or not isinstance(desired_pose, dict):
                self.finish_failed("place_feedback_check: desired object pose unavailable")
                return
            actual = target_position_in_measurement_frame(
                self.latest_physical_target_pose,
                self.physical_target_reference_pose,
                object_pose,
            )
            desired_position = desired_pose["position"]
            desired = tuple(
                float(desired_position[axis]) for axis in ("x", "y", "z")
            )
            correction = tuple(
                desired_value - actual_value
                for desired_value, actual_value in zip(desired, actual)
            )
            error = translation_distance(correction)
            self.place_feedback_error_m = error
            if self.place_feedback_previous_error_m is not None:
                self.place_feedback_improvement_m = (
                    self.place_feedback_previous_error_m - error
                )
            if error <= self.place_feedback_tolerance_m:
                self.record_step(
                    "place_feedback_check",
                    True,
                    (
                        f"position_error={error:.4f}m, tolerance="
                        f"{self.place_feedback_tolerance_m:.4f}m, retries="
                        f"{self.place_feedback_retry_count}"
                    ),
                )
                self.finish_success()
                return
            if (
                self.place_feedback_retry_count > 0
                and self.place_feedback_previous_error_m is not None
                and self.place_feedback_improvement_m is not None
                and self.place_feedback_improvement_m
                < self.place_feedback_min_improvement_m
            ):
                reason = (
                    "correction ineffective: before="
                    f"{self.place_feedback_previous_error_m:.4f}m, after="
                    f"{error:.4f}m, improvement="
                    f"{self.place_feedback_improvement_m:.4f}m, required="
                    f"{self.place_feedback_min_improvement_m:.4f}m"
                )
                self.record_step("place_feedback_check", False, reason)
                self.finish_failed(f"place_feedback_check failed: {reason}")
                return
            if (
                error > self.place_feedback_max_correction_m
                or self.place_feedback_retry_count >= self.place_feedback_max_retries
            ):
                reason = (
                    f"position_error={error:.4f}m, tolerance="
                    f"{self.place_feedback_tolerance_m:.4f}m, max_correction="
                    f"{self.place_feedback_max_correction_m:.4f}m, retries="
                    f"{self.place_feedback_retry_count}/"
                    f"{self.place_feedback_max_retries}"
                )
                self.record_step("place_feedback_check", False, reason)
                self.finish_failed(f"place_feedback_check failed: {reason}")
                return
            frame_id = str(desired_pose["frame_id"])
            try:
                transform = self.tf_buffer.lookup_transform(
                    frame_id,
                    self.end_effector_link,
                    Time(),
                )
            except TransformException as exc:
                self.finish_failed(f"place_feedback_check: hand TF unavailable: {exc}")
                return
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            current_hand_pose = {
                "frame_id": frame_id,
                "position": {
                    "x": float(translation.x),
                    "y": float(translation.y),
                    "z": float(translation.z),
                },
                "orientation": {
                    "x": float(rotation.x),
                    "y": float(rotation.y),
                    "z": float(rotation.z),
                    "w": float(rotation.w),
                },
            }
            raised_pose, translated_pose, correction_pose = (
                staged_place_feedback_poses(
                    current_hand_pose,
                    correction,
                    self.place_feedback_recovery_height_m,
                )
            )
            self.place_feedback_previous_error_m = error
            self.place_feedback_retry_count += 1
            self.candidate["place_feedback_raise_pose"] = raised_pose
            self.candidate["place_feedback_translate_pose"] = translated_pose
            self.candidate["place_feedback_correction_pose"] = correction_pose
            self.record_step(
                "place_feedback_correction",
                True,
                (
                    f"dx={correction[0]:.4f}m, dy={correction[1]:.4f}m, "
                    f"dz={correction[2]:.4f}m, attempt="
                    f"{self.place_feedback_retry_count}/"
                    f"{self.place_feedback_max_retries}, recovery_height="
                    f"{self.place_feedback_recovery_height_m:.4f}m"
                ),
            )
            self.plan_cartesian_step(
                "cartesian_place_feedback_lift",
                "place_feedback_raise_pose",
                self.after_place_feedback_lift,
            )

        def after_place_feedback_lift(self) -> None:
            self.plan_cartesian_step(
                "cartesian_place_feedback_translate",
                "place_feedback_translate_pose",
                self.after_place_feedback_translate,
            )

        def after_place_feedback_translate(self) -> None:
            self.plan_cartesian_step(
                "cartesian_place_correction",
                "cartesian_pre_place_alignment",
                "place_feedback_correction_pose",
                self.after_place_descent,
            )

        def current_payload_transfer_error(
            self,
            hand_pose_key: str,
            object_in_hand_pose_override: Optional[Dict[str, object]] = None,
        ) -> Tuple[Optional[float], str]:
            """Return current rigid hand-object translation error without side effects."""
            if not self.enable_physical_grasp_verification:
                return 0.0, "physical payload verification disabled"
            if (
                self.candidate is None
                or self.latest_physical_target_pose is None
                or self.physical_target_reference_pose is None
            ):
                return None, "target pose unavailable"
            hand_pose = self.candidate.get(hand_pose_key)
            object_in_hand_pose = (
                object_in_hand_pose_override
                if object_in_hand_pose_override is not None
                else self.candidate.get("object_in_hand_pose")
            )
            object_pose = self.candidate.get("object_pose")
            if (
                not isinstance(hand_pose, dict)
                or not isinstance(object_in_hand_pose, dict)
                or not isinstance(object_pose, dict)
            ):
                return None, "payload transform unavailable"
            frame_id = str(hand_pose["frame_id"])
            try:
                transform = self.tf_buffer.lookup_transform(
                    frame_id,
                    self.end_effector_link,
                    Time(),
                )
            except TransformException as exc:
                return None, f"hand TF unavailable: {exc}"
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            measured_hand_pose = {
                "frame_id": frame_id,
                "position": {
                    "x": float(translation.x),
                    "y": float(translation.y),
                    "z": float(translation.z),
                },
                "orientation": {
                    "x": float(rotation.x),
                    "y": float(rotation.y),
                    "z": float(rotation.z),
                    "w": float(rotation.w),
                },
            }
            object_position = object_pose["position"]
            measurement_frame_translation = tuple(
                reference - float(object_position[axis])
                for reference, axis in zip(
                    self.physical_target_reference_pose,
                    ("x", "y", "z"),
                )
            )
            error = rigid_payload_translation_error(
                self.latest_physical_target_pose,
                measured_hand_pose,
                object_in_hand_pose,
                measurement_frame_translation,
            )
            return error, ""

        def check_outside_upright(self,stage):
            if not getattr(self,'outside_branch_proposals',False):return True
            from .outside_grasp import upright_checkpoint
            try:receipt=upright_checkpoint(self.outside_pose_receipt,time.monotonic())
            except ValueError as error:
                self.outside_upright_checks.append(dict(stage=stage,accepted=False,reason=str(error)))
                self.finish_failed(f'outside upright checkpoint {stage}: {error}');return False
            self.outside_upright_checks.append(dict(stage=stage,**receipt))
            if not receipt['accepted']:
                self.finish_failed(f"outside upright checkpoint {stage}: tilt={receipt['tilt_deg']:.3f}deg exceeds {receipt['limit_deg']:.1f}deg")
                return False
            return True

        def verify_payload_after_transfer(
            self,
            hand_pose_key: str,
            tolerance_m: Optional[float] = None,
            step_name: str = "physical_transfer_check",
            object_in_hand_pose_override: Optional[Dict[str, object]] = None,
        ) -> bool:
            if not self.enable_physical_grasp_verification:
                return True
            if getattr(self,'outside_branch_proposals',False) and step_name in (
                    'pre_place_transfer_payload_check','place_descent_payload_check') and not self.check_outside_upright(hand_pose_key):
                return False
            error, unavailable_reason = self.current_payload_transfer_error(
                hand_pose_key,
                object_in_hand_pose_override,
            )
            if error is None:
                self.finish_failed(
                    f"physical_transfer_check: {unavailable_reason}"
                )
                return False
            tolerance = (
                self.payload_transfer_tolerance_m
                if tolerance_m is None
                else max(0.0, float(tolerance_m))
            )
            success = error <= tolerance
            self.record_step(
                step_name,
                success,
                (
                    f"pose_error={error:.4f}m, tolerance="
                    f"{tolerance:.4f}m, waypoint={hand_pose_key}"
                ),
            )
            if not success:
                self.finish_failed(
                    f"{step_name} failed: payload pose error {error:.4f}m"
                )
            return success

        def has_equivalent_grasp_orientation(self) -> bool:
            return self.equivalent_grasp_attempt_count < len(
                self.equivalent_grasp_recovery_yaw_offsets_deg
            )

        def should_try_equivalent_grasp_orientation(
            self,
            step_name: str,
        ) -> bool:
            return (
                step_name in {
                    "cartesian_pre_grasp_alignment",
                    "cartesian_approach",
                }
                and self.has_equivalent_grasp_orientation()
                and self.base_candidate is not None
            )

        def plan_equivalent_grasp_orientation(self) -> None:
            if self.base_candidate is None:
                self.finish_failed("equivalent grasp orientation: base candidate missing")
                return
            if not self.has_equivalent_grasp_orientation():
                self.finish_failed("equivalent grasp orientation: candidates exhausted")
                return
            yaw_offset = self.equivalent_grasp_recovery_yaw_offsets_deg[
                self.equivalent_grasp_attempt_count
            ]
            self.equivalent_grasp_attempt_count += 1
            self.active_grasp_yaw_offset_deg = yaw_offset
            self.candidate = equivalent_grasp_candidate(
                self.base_candidate,
                yaw_offset,
            )
            pre_grasp = self.candidate.get("pre_grasp_pose")
            if not isinstance(pre_grasp, dict):
                self.finish_failed("equivalent grasp orientation: pre_grasp_pose missing")
                return
            self.candidate["equivalent_grasp_staging_pose"] = translated_pose_dict(
                pre_grasp,
                (0.0, 0.0, max(0.05, self.pre_grasp_alignment_staging_height)),
            )
            self.approach_recovery_attempt_count = 0
            self.active_approach_recovery_ratio = None
            self.pre_grasp_alignment_recovery_used = True
            self.pre_grasp_alignment_prefix_attempt_count = 0
            self.contact_prefix_attempt_counts.pop("cartesian_approach", None)
            for step in (
                "cartesian_pre_grasp_alignment",
                "cartesian_approach",
            ):
                self.cartesian_retry_used.pop(step, None)
                self.cartesian_timing_retry_counts.pop(step, None)
            self.current_start_state = (
                self.measured_robot_state() or self.current_start_state
            )
            self.publish_active_candidate()
            self.record_step(
                "equivalent_grasp_orientation_selected",
                True,
                (
                    f"yaw_offset_deg={yaw_offset:.1f}, candidate="
                    f"{self.equivalent_grasp_attempt_count}/"
                    f"{len(self.equivalent_grasp_recovery_yaw_offsets_deg)}"
                ),
            )
            self.get_logger().warn(
                "Switching to cube-equivalent grasp orientation "
                f"yaw_offset={yaw_offset:.1f}deg."
            )
            self.plan_ompl_step(
                "ompl_to_equivalent_grasp_staging",
                "equivalent_grasp_staging_pose",
                self.after_equivalent_grasp_staging,
                constrain_orientation=True,
                orientation_tolerance=self.recovery_orientation_tolerance,
                planner_id_override=self.recovery_planner_id,
            )

        def after_equivalent_grasp_staging(self) -> None:
            self.plan_ompl_step(
                "ompl_to_equivalent_grasp_pre_grasp",
                "pre_grasp_pose",
                self.after_equivalent_grasp_pre_grasp,
                constrain_orientation=True,
                orientation_tolerance=self.pre_grasp_orientation_tolerance,
                planner_id_override=self.recovery_planner_id,
            )

        def after_equivalent_grasp_pre_grasp(self) -> None:
            self.record_step(
                "equivalent_grasp_pre_grasp_ready",
                True,
                (
                    "OMPL pose goal reached; contact approach remains subject "
                    "to the strict Cartesian threshold"
                ),
            )
            self.after_pre_grasp_alignment()

        def should_try_approach_recovery(self, step_name: str) -> bool:
            return (
                self.enable_cartesian_approach_recovery
                and step_name in {
                    "cartesian_approach",
                    "cartesian_approach_recovery_alignment",
                }
                and self.has_approach_recovery_candidate()
                and self.candidate is not None
                and self.candidate.get("pre_grasp_pose") is not None
                and self.candidate.get("grasp_pose") is not None
            )

        def has_approach_recovery_candidate(self) -> bool:
            return self.approach_recovery_attempt_count < len(
                self.approach_recovery_ratios
            )

        def should_try_pre_grasp_alignment_recovery(self, step_name: str) -> bool:
            return (
                self.enable_pre_grasp_alignment_recovery
                and step_name == "cartesian_pre_grasp_alignment"
                and not self.pre_grasp_alignment_recovery_used
                and self.candidate is not None
                and self.candidate.get("pre_grasp_pose") is not None
            )

        def plan_pre_grasp_alignment_recovery(self) -> None:
            if self.candidate is None:
                self.finish_failed("pre-grasp alignment recovery: candidate missing")
                return
            pre_grasp = self.candidate.get("pre_grasp_pose")
            if not isinstance(pre_grasp, dict):
                self.finish_failed("pre-grasp alignment recovery: pre_grasp_pose missing")
                return
            staging_height = max(0.05, self.pre_grasp_alignment_staging_height)
            self.candidate["pre_grasp_alignment_staging_pose"] = translated_pose_dict(
                pre_grasp,
                (0.0, 0.0, staging_height),
            )
            self.get_logger().warn(
                "Pre-grasp alignment failed; moving above the obstacle to align before descending."
            )
            self.plan_ompl_step(
                "ompl_to_pre_grasp_alignment_staging",
                "pre_grasp_alignment_staging_pose",
                self.after_pre_grasp_alignment_staging,
                constrain_orientation=True,
                orientation_tolerance=self.recovery_orientation_tolerance,
                planner_id_override=self.recovery_planner_id,
            )

        def after_pre_grasp_alignment_staging(self) -> None:
            self.cartesian_retry_used.pop("cartesian_pre_grasp_alignment", None)
            self.plan_ompl_step(
                "ompl_to_strict_pre_grasp",
                "pre_grasp_pose",
                self.after_strict_pre_grasp,
                constrain_orientation=True,
                orientation_tolerance=self.recovery_orientation_tolerance,
                planner_id_override=self.recovery_planner_id,
            )

        def after_strict_pre_grasp(self) -> None:
            self.record_step(
                "strict_pre_grasp_ready",
                True,
                "OMPL reached the strict pose goal without Cartesian IK branch switching",
            )
            self.after_pre_grasp_alignment()

        def plan_approach_recovery(self) -> None:
            if self.candidate is None:
                self.finish_failed("cartesian_approach recovery: candidate missing")
                return
            if not self.has_approach_recovery_candidate():
                self.finish_failed("cartesian_approach recovery: candidates exhausted")
                return
            ratio = self.approach_recovery_ratios[
                self.approach_recovery_attempt_count
            ]
            orientation_tolerance = min(
                self.pre_grasp_orientation_tolerance,
                self.recovery_orientation_tolerance
                + self.recovery_orientation_tolerance_step
                * self.approach_recovery_attempt_count,
            )
            self.approach_recovery_attempt_count += 1
            self.active_approach_recovery_ratio = ratio
            recovery_pose = self.make_approach_recovery_pose(ratio)
            if recovery_pose is None:
                self.finish_failed("cartesian_approach recovery: recovery pose missing")
                return
            self.candidate["approach_recovery_pose"] = recovery_pose
            self.cartesian_retry_used.pop(
                "cartesian_approach_recovery_alignment",
                None,
            )
            self.cartesian_timing_retry_counts.pop(
                "cartesian_approach_recovery_alignment",
                None,
            )
            self.get_logger().warn(
                "Cartesian approach failed; planning to intermediate recovery "
                f"candidate {self.approach_recovery_attempt_count}/"
                f"{len(self.approach_recovery_ratios)} at ratio={ratio:.2f}, "
                f"orientation_tolerance={orientation_tolerance:.3f}rad."
            )
            self.plan_ompl_step(
                "ompl_to_approach_recovery",
                "approach_recovery_pose",
                self.after_approach_recovery,
                constrain_orientation=True,
                orientation_tolerance=orientation_tolerance,
                planner_id_override=self.recovery_planner_id,
            )

        def after_approach_recovery(self) -> None:
            self.plan_cartesian_step(
                "cartesian_approach_recovery_alignment",
                "approach_recovery_pose",
                self.after_approach_recovery_alignment,
            )

        def after_approach_recovery_alignment(self) -> None:
            self.cartesian_retry_used.pop("cartesian_approach", None)
            self.plan_cartesian_step("cartesian_approach", "grasp_pose", self.after_grasp)

        def make_approach_recovery_pose(
            self,
            ratio: float,
        ) -> Optional[Dict[str, object]]:
            if self.candidate is None:
                return None
            pre_grasp = self.candidate.get("pre_grasp_pose")
            grasp = self.candidate.get("grasp_pose")
            if not isinstance(pre_grasp, dict) or not isinstance(grasp, dict):
                return None
            ratio = min(0.9, max(0.1, ratio))
            pre_position = pre_grasp["position"]
            grasp_position = grasp["position"]
            position = {
                axis: float(pre_position[axis])
                + (float(grasp_position[axis]) - float(pre_position[axis])) * ratio
                for axis in ("x", "y", "z")
            }
            return {
                "frame_id": grasp["frame_id"],
                "position": position,
                "orientation": grasp["orientation"],
            }

        def run_gripper_step(
            self,
            step_name: str,
            finger_position: float,
            pose_key: Optional[str],
            next_callback,
        ) -> None:
            if getattr(self,'upright_grasp_policy','none')!='none' and step_name.startswith('gripper_closed'):
                from .upright_grasp import before_close
                if not before_close(self,step_name):return
            operation=getattr(self,'arm_action_operation',None)
            if operation is not None and (not operation.finished or operation.record['outcome']!='SUCCESS'):
                self.finish_failed('hand command blocked by pending/failed owned arm action')
                return
            if self.validate_plan_only_gripper and (
                not self.execute_trajectories or self.visualize_only_execution
            ):
                self.run_plan_only_gripper_step(
                    step_name, finger_position, pose_key, next_callback
                )
                return
            if not self.execute_gripper or not self.execute_trajectories or self.visualize_only_execution:
                self.publish_demo_state(step_name, pose_key, "visualized")
                next_callback()
                return

            if self.gripper_execution_backend == "follow_joint_trajectory":
                self.run_gripper_trajectory_step(
                    step_name,
                    finger_position,
                    pose_key,
                    next_callback,
                )
                return
            if self.gripper_execution_backend != "move_group":
                self.record_step(
                    step_name,
                    False,
                    f"unknown gripper_execution_backend={self.gripper_execution_backend}",
                )
                self.finish_failed(
                    f"{step_name}: unknown gripper backend {self.gripper_execution_backend}"
                )
                return

            goal = MoveGroup.Goal()
            goal.request = self.make_gripper_motion_plan_request(finger_position)
            goal.planning_options = self.make_gripper_planning_options()
            self.get_logger().info(
                f"Executing {step_name} with {self.gripper_group_name} "
                f"finger_position={finger_position:.3f}."
            )
            future = self.move_client.send_goal_async(goal)
            future.add_done_callback(
                lambda done_future: self.on_gripper_goal_response(
                    done_future,
                    step_name,
                    pose_key,
                    next_callback,
                )
            )

        def run_plan_only_gripper_step(self, step_name, finger_position, pose_key, next_callback):
            start = self.current_start_state
            if start is None:
                self.record_step(step_name, False, "explicit virtual start state unavailable")
                self.finish_failed(f"{step_name}: explicit virtual start state unavailable")
                return
            try:
                names, samples = virtual_gripper_samples(
                    start.joint_state.name, start.joint_state.position, finger_position
                )
            except (TypeError, ValueError) as exc:
                self.record_step(step_name, False, str(exc))
                self.finish_failed(f"{step_name}: {exc}")
                return
            self.virtual_gripper_generation += 1
            generation = self.virtual_gripper_generation
            deadline = time.monotonic() + 5.0
            report = {
                "step": step_name, "execution_performed": False,
                "joint_names": names, "start_positions": samples[0],
                "target_positions": samples[-1], "max_finger_step_m": 0.001,
                "requested_samples": len(samples), "validated_samples": 0,
                "success": False, "contacts": [],
            }
            self.virtual_gripper_checks.append(report)

            def current():
                return self.active and generation == self.virtual_gripper_generation

            def failed(reason):
                if not current():
                    return
                report["reason"] = reason
                self.record_step(step_name, False, reason)
                self.finish_failed(f"{step_name}: {reason}")

            def check(index):
                if not current():
                    return
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    failed("virtual gripper audit exceeded 5s wall-time budget")
                    return
                if index == len(samples):
                    endpoint = deepcopy(start)
                    endpoint.joint_state.name = list(names)
                    endpoint.joint_state.position = list(samples[-1])
                    endpoint.is_diff = True
                    self.current_start_state = endpoint
                    report["success"] = True
                    self.record_step(step_name, True, f"virtual_collision_checked, samples={len(samples)}")
                    self.get_logger().info("Virtual gripper audit: " + json.dumps(report, sort_keys=True))
                    self.publish_demo_state(step_name, pose_key, "planned_only")
                    next_callback()
                    return
                request = GetStateValidity.Request()
                request.robot_state = deepcopy(start)
                request.robot_state.joint_state.name = list(names)
                request.robot_state.joint_state.position = list(samples[index])
                request.robot_state.is_diff = True
                # Empty group checks the whole robot and attached payload.
                request.group_name = ""

                def received(response):
                    if not current():
                        return
                    if not response.valid:
                        report["contacts"] = [
                            [item.contact_body_1, item.contact_body_2]
                            for item in response.contacts
                        ]
                        failed(f"virtual gripper collision at sample {index + 1}/{len(samples)}: {report['contacts']}")
                        return
                    report["validated_samples"] += 1
                    check(index + 1)

                self.call_place_precheck_service(
                    self.diagnostic_validity_client, request, received, failed,
                    timeout_s=remaining,
                )

            check(0)

        def run_gripper_trajectory_step(
            self,
            step_name: str,
            finger_position: float,
            pose_key: Optional[str],
            next_callback,
        ) -> None:
            if getattr(self, "gripper_execution_policy", "legacy") in (SHARED_HAND_EXECUTION,HAND_EFFORT_EXECUTION):
                self.run_shared_hand_trajectory_step(step_name, finger_position, pose_key, next_callback)
                return
            if self.latest_joint_state is None:
                self.record_step(step_name, False, "/joint_states unavailable for gripper")
                self.finish_failed(f"{step_name}: /joint_states unavailable for gripper")
                return
            current_by_name = dict(
                zip(self.latest_joint_state.name, self.latest_joint_state.position)
            )
            observed_finger_joints = ["panda_finger_joint1", "panda_finger_joint2"]
            missing = [name for name in observed_finger_joints if name not in current_by_name]
            if missing:
                self.record_step(step_name, False, f"missing gripper joints: {missing}")
                self.finish_failed(f"{step_name}: missing gripper joints: {missing}")
                return
            start_finger_positions = [
                float(current_by_name[name]) for name in observed_finger_joints
            ]

            start_point = JointTrajectoryPoint()
            start_point.positions = list(start_finger_positions)
            start_point.time_from_start = Duration(sec=0, nanosec=100_000_000)

            duration_s = self.gripper_motion_duration_s
            seconds = int(duration_s)
            target_point = JointTrajectoryPoint()
            target_point.positions = [finger_position, finger_position]
            target_point.time_from_start = Duration(
                sec=seconds,
                nanosec=int((duration_s - seconds) * 1_000_000_000),
            )

            goal = FollowJointTrajectory.Goal()
            # Gazebo's default physics engine does not create URDF mimic
            # constraints, so command both physical finger joints explicitly.
            goal.trajectory.joint_names = list(observed_finger_joints)
            goal.trajectory.points = [start_point, target_point]
            self.gripper_command_history.append({
                "stage": step_name, "action": self.gripper_action_name,
                "policy": self.gripper_command_policy,
                "joint_names": list(goal.trajectory.joint_names),
                "points": [{"positions": list(point.positions),
                            "time_from_start_s": point.time_from_start.sec + point.time_from_start.nanosec * 1e-9}
                           for point in goal.trajectory.points],
                "goal_time_tolerance_s": goal.goal_time_tolerance.sec + goal.goal_time_tolerance.nanosec * 1e-9,
            })
            self.get_logger().info(
                f"Executing {step_name} through {self.gripper_action_name}: "
                f"finger_position={finger_position:.3f}."
            )
            future = self.gripper_trajectory_client.send_goal_async(goal)
            future.add_done_callback(
                lambda done_future: self.on_gripper_trajectory_goal_response(
                    done_future,
                    step_name,
                    finger_position,
                    start_finger_positions,
                    pose_key,
                    next_callback,
                )
            )

        def observe_shared_hand_cancellation(self, handle, result_future, stage, reason, done=None):
            self.shared_hand_cancel_inflight = getattr(self, 'shared_hand_cancel_inflight', 0) + 1

            def observed(report):
                self.shared_hand_cancel_inflight -= 1
                if not report['verified']:
                    self.shared_hand_stop_unconfirmed = True
                self.get_logger().info('Hand cancellation: ' + json.dumps(report, allow_nan=False))
                if done is not None:
                    done()
                if self.shared_hand_cancel_inflight == 0:
                    deferred = getattr(self, 'shared_hand_deferred_result', None)
                    self.shared_hand_deferred_result = None
                    if deferred is not None:
                        self.publish_result(*deferred)

            observation = CancellationObservation(self, handle, result_future, stage, reason, observed,
                                                   Clock(clock_type=ClockType.STEADY_TIME))
            self.shared_hand_cancellations.append(observation.record)
            observation.start()

        def run_shared_hand_trajectory_step(self, step_name, target, pose_key, next_callback):
            effort_runtime=getattr(self,'hand_effort_runtime',None)
            operation=getattr(self,'arm_action_operation',None)
            if operation is not None and (not operation.finished or operation.record['outcome']!='SUCCESS'):
                self.finish_failed('hand command blocked by pending/failed owned arm action')
                return
            previous = getattr(self, 'shared_hand_cancel_pending', None)
            if previous is not None:
                previous()
            if (getattr(self, 'shared_hand_cancel_inflight', 0)
                    or getattr(self, 'shared_hand_stop_unconfirmed', False)):
                self.finish_failed('shared hand command blocked pending verified owned-goal stop')
                return
            generation = getattr(self, 'shared_hand_execution_generation', 0) + 1
            self.shared_hand_execution_generation = generation
            context = dict(finished=False, handle=None, timer=None, probe_timer=None,
                           result_future=None, goal_sent=False, probe_expected=False, status=None, code=None,
                           effort_prepared=False,effort_preparing=False,effort_admission=None,effort_hold_started=False)
            result_record = dict(stage=step_name, policy=getattr(self,'gripper_execution_policy',SHARED_HAND_EXECUTION), action_status=None,
                                 error_code=None, success=False, action_failure_promoted=False)
            self.gripper_execution_results.append(result_record)

            def cancel_timer():
                for key in ('timer', 'probe_timer'):
                    if context[key] is not None:
                        context[key].cancel()
                        self.destroy_timer(context[key])
                        context[key] = None

            def abandon():
                if context['finished']:
                    return
                context['finished'] = True
                cancel_timer()
                if context['handle'] is not None:
                    self.observe_shared_hand_cancellation(context['handle'], context['result_future'], step_name,
                                                          'shared hand operation stopped or superseded')
                    context['handle'] = None
                elif context['goal_sent'] and result_record['action_status'] is None:
                    self.shared_hand_stop_unconfirmed = True
                result_record['reason'] = 'shared hand operation stopped or superseded'

            self.shared_hand_cancel_pending = abandon

            def current():
                if (not self.active or self.shared_hand_execution_generation != generation):
                    abandon()
                return not context['finished']

            def failed(reason):
                if not current():
                    return
                context['finished'] = True
                cancel_timer()
                result_record['reason'] = reason
                self.record_step(step_name, False, reason)
                if context['handle'] is not None:
                    self.observe_shared_hand_cancellation(context['handle'], context['result_future'], step_name, reason,
                                                          lambda: self.finish_failed(f"{step_name}: {reason}"))
                    context['handle'] = None
                else:
                    if (context['goal_sent'] and reason != 'strict hand goal rejected; no hand-goal retry'
                            and (effort_runtime is None or result_record['action_status'] is None)):
                        self.shared_hand_stop_unconfirmed = True
                    self.finish_failed(f"{step_name}: {reason}")

            def feedback():
                if self.latest_joint_state is None:
                    raise ValueError('shared hand joint feedback unavailable')
                return shared_hand_feedback(self.latest_joint_state,
                    self.get_clock().now().nanoseconds * 1e-9,
                    time.monotonic() - self.latest_joint_state_received_monotonic_s)

            measured, samples, goal, audit, deadline = None, [], None, None, None

            def endpoint():
                if not current():
                    return
                try:
                    observed = feedback()
                    errors = shared_hand_endpoint_errors(observed, target)
                except (ValueError, TypeError, AttributeError) as error:
                    observed, errors = None, [str(error)]
                if not errors:
                    cancel_timer()
                    def verified():
                        if not current():return
                        context['finished']=True
                        result_record.update(success=True,measured_feedback=observed,completed_monotonic_s=time.monotonic(),
                            reason='strict controller, endpoint and effort hold verified' if effort_runtime else 'strict controller and endpoint verified')
                        self.record_step(step_name,True,result_record['reason'])
                        self.publish_demo_state(step_name,pose_key,'executed');next_callback()
                    if effort_runtime:
                        if not context['effort_hold_started']:
                            context['effort_hold_started']=True
                            proof=effort_runtime.verify_terminal(target,context['terminal_ros_ns'],context['terminal_monotonic_s'],verified,failed)
                            if proof is not None:result_record['effort_hold_sequence']=proof['sequence']
                    else:verified()
                elif time.monotonic() >= context['endpoint_deadline']:
                    failed('shared hand endpoint verification failed: ' + '; '.join(errors))

            def completed(future):
                if not current():
                    return
                cancel_timer()
                try:
                    wrapped = future.result()
                except Exception as error:
                    failed(f'strict hand result error: {error}')
                    return
                context['handle'] = None
                result_record.update(action_status=wrapped.status, error_code=int(wrapped.result.error_code))
                context['terminal_ros_ns']=self.get_clock().now().nanoseconds
                context['terminal_monotonic_s']=time.monotonic()
                if effort_runtime:
                    result_record.update(terminal_ros_ns=context['terminal_ros_ns'],terminal_monotonic_s=context['terminal_monotonic_s'])
                if context['probe_expected']:
                    failed('development hand cancellation probe goal finished before motion trigger')
                    return
                if wrapped.status != GoalStatus.STATUS_SUCCEEDED or wrapped.result.error_code != 0:
                    failed(f"strict hand action failed: status={wrapped.status}, code={wrapped.result.error_code}")
                    return
                context['endpoint_deadline'] = time.monotonic() + 5.
                context['timer'] = self.create_timer(.02, endpoint, clock=Clock(clock_type=ClockType.STEADY_TIME))
                endpoint()

            def accepted(future):
                try:
                    handle = future.result()
                except Exception as error:
                    failed(f'strict hand acceptance error: {error}')
                    return
                if not current():
                    if handle.accepted:
                        self.observe_shared_hand_cancellation(handle, None, step_name, 'late acceptance after task stop')
                    return
                cancel_timer()
                if not handle.accepted:
                    failed('strict hand goal rejected; no hand-goal retry')
                    return
                context['handle'] = handle
                if effort_runtime:
                    result_record.update(goal_uuid=uuid_values(handle.goal_id),accepted_monotonic_s=time.monotonic())
                context['probe_expected'] = bool(getattr(self, 'shared_hand_cancel_probe', False)
                    and not getattr(self, 'shared_hand_cancel_probe_used', False))
                if context['probe_expected']:
                    self.shared_hand_cancel_probe_used = True
                context['timer'] = self.create_timer(15., lambda: failed('strict hand result timed out'),
                                                    clock=Clock(clock_type=ClockType.STEADY_TIME))
                try:
                    context['result_future'] = handle.get_result_async()
                    context['result_future'].add_done_callback(completed)
                except Exception as error:
                    failed(f'strict hand result request error: {error}')
                    return
                if not context['finished'] and context['probe_expected']:
                    probe_started = time.monotonic()

                    def probe():
                        if not current():
                            return
                        elapsed = time.monotonic() - probe_started
                        if elapsed > HAND_CANCEL_PROBE_SPEC['wall_wait_s']:
                            failed('development hand cancellation probe motion wait timed out')
                            return
                        try:
                            observation = probe_motion_feedback(self.latest_joint_state,
                                self.get_clock().now().nanoseconds * 1e-9,
                                time.monotonic() - self.latest_joint_state_received_monotonic_s,
                                measured['positions'][-2:])
                        except (ValueError, TypeError, AttributeError, IndexError):
                            return
                        self.shared_hand_cancel_probe_observation = dict(elapsed_s=elapsed, **observation)
                        failed('development hand cancellation probe')

                    context['probe_timer'] = self.create_timer(HAND_CANCEL_PROBE_SPEC['sample_period_s'], probe,
                        clock=Clock(clock_type=ClockType.STEADY_TIME))

            def checked(index):
                if not current():
                    return
                remaining = deadline - time.monotonic()
                if remaining <= 0.:
                    failed('shared hand collision audit exceeded wall-time budget')
                    return
                if index == len(samples):
                    audit['success'] = True
                    # Never issue the motion if feedback changed while auditing.
                    try:
                        fresh = feedback()
                        if any(abs(a - b) > (0.001 if i < 7 else 0.0001)
                               for i, (a, b) in enumerate(zip(fresh['positions'], measured['positions']))):
                            raise ValueError('shared hand state changed during collision audit')
                    except (ValueError, TypeError, AttributeError) as error:
                        failed(str(error))
                        return
                    context['timer'] = self.create_timer(5., lambda: failed('strict hand acceptance timed out'),
                                                        clock=Clock(clock_type=ClockType.STEADY_TIME))
                    try:
                        if effort_runtime:effort_runtime.before_dispatch(context['effort_admission'])
                        context['goal_sent'] = True
                        self.gripper_trajectory_client.send_goal_async(goal).add_done_callback(accepted)
                    except Exception as error:
                        failed(f'strict hand goal request error: {error}')
                    return
                request = GetStateValidity.Request()
                request.robot_state = RobotState()
                request.robot_state.joint_state.name = measured['joint_names'][:]
                request.robot_state.joint_state.position = samples[index][:]
                request.robot_state.is_diff = True
                request.group_name = ''

                def received(response):
                    if not current():
                        return
                    if not response.valid:
                        audit['contacts'] = [[c.contact_body_1, c.contact_body_2] for c in response.contacts]
                        failed(f"shared hand collision audit failed at sample {index + 1}/{len(samples)}")
                        return
                    audit['validated_samples'] += 1
                    checked(index + 1)

                self.call_place_precheck_service(self.diagnostic_validity_client, request, received, failed,
                                                timeout_s=remaining)

            admission_deadline = time.monotonic() + 10.
            result_record['snapshot_rejections'] = 0

            def admit():
                nonlocal measured, samples, goal, audit, deadline
                if not current():
                    return
                if time.monotonic() >= admission_deadline:
                    failed('shared hand snapshot wait timed out: ' + result_record.get('last_snapshot_rejection', 'feedback unavailable'))
                    return
                if effort_runtime and not context['effort_prepared']:
                    if not context['effort_preparing']:
                        context['effort_preparing']=True
                        def configured():
                            if not current():return
                            context['effort_prepared']=True;context['effort_preparing']=False;admit()
                        effort_runtime.prepare(configured,failed)
                    return
                try:
                    measured = feedback()
                except (ValueError, TypeError, AttributeError) as error:
                    result_record['snapshot_rejections'] += 1
                    result_record['last_snapshot_rejection'] = str(error)
                    if time.monotonic() >= admission_deadline:
                        failed('shared hand snapshot wait timed out: ' + str(error))
                    elif context['timer'] is None:
                        context['timer'] = self.create_timer(.02, admit, clock=Clock(clock_type=ClockType.STEADY_TIME))
                    return
                cancel_timer()
                try:
                    if any(not PANDA_JOINT_LIMITS[name][0] <= position <= PANDA_JOINT_LIMITS[name][1]
                           for name, position in zip(PANDA_ARM_JOINTS, measured['positions'][:7])):
                        raise ValueError('shared hand measured arm state violates bounds')
                    if effort_runtime:
                        specification,samples,context['effort_admission']=effort_runtime.reference(
                            measured,target,release=step_name=='gripper_open')
                    else:
                        specification=shared_hand_command(measured['positions'][-2:],target)
                        samples=shared_hand_samples(measured['positions'],target)
                except ObservationPending as error:
                    result_record['snapshot_rejections']+=1;result_record['last_snapshot_rejection']=str(error)
                    if context['timer'] is None:
                        context['timer']=self.create_timer(.02,admit,clock=Clock(clock_type=ClockType.STEADY_TIME))
                    return
                except (ValueError, TypeError, AttributeError) as error:
                    failed(str(error))
                    return
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = specification['joint_names'][:]
                for item in specification['points']:
                    point = JointTrajectoryPoint()
                    point.positions = item['positions'][:]
                    point.velocities = item['velocities'][:]
                    point.accelerations = item['accelerations'][:]
                    point.effort=item['effort'][:]
                    point.time_from_start = Duration(sec=int(item['time_from_start_s']), nanosec=0 if effort_runtime else 100_000_000)
                    goal.trajectory.points.append(point)
                goal.goal_time_tolerance = Duration(sec=4, nanosec=0)
                for field in ('path_tolerance', 'goal_tolerance'):
                    setattr(goal, field, [JointTolerance(**item) for item in specification[field]])
                audit = dict(measured_feedback=measured, samples=samples, validated_samples=0,
                             collision_policy_modified=False, success=False)
                entry = dict(stage=step_name, action=self.gripper_action_name, policy=self.gripper_command_policy,
                             execution_policy=getattr(self,'gripper_execution_policy',SHARED_HAND_EXECUTION),path_audit=audit,**specification)
                if effort_runtime:
                    entry.update(effort_admission_sequence=context['effort_admission']['sequence'],
                        reference_audit_policy=context['effort_admission']['reference_audit_policy'])
                entry['registered_monotonic_ns']=time.monotonic_ns()
                self.gripper_command_history.append(entry)
                deadline = time.monotonic() + 5.
                checked(0)

            admit()

        def on_gripper_trajectory_goal_response(
            self,
            future,
            step_name: str,
            target_position: float,
            start_finger_positions: List[float],
            pose_key: Optional[str],
            next_callback,
        ) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                if (
                    self.gripper_goal_rejection_retry_count
                    < self.gripper_goal_rejection_max_retries
                ):
                    self.gripper_goal_rejection_retry_count += 1
                    self.gripper_goal_rejection_retry_total += 1
                    reason = (
                        "gripper trajectory goal rejected; retry="
                        f"{self.gripper_goal_rejection_retry_count}/"
                        f"{self.gripper_goal_rejection_max_retries}"
                    )
                    self.record_step(f"{step_name}_goal_rejected_retry", False, reason)
                    self.get_logger().warn(
                        "Gripper controller rejected a goal during activation; "
                        f"retrying in {self.gripper_goal_rejection_retry_delay_s:.1f}s."
                    )
                    self.schedule_gripper_trajectory_retry(
                        step_name,
                        target_position,
                        pose_key,
                        next_callback,
                    )
                    return
                self.record_step(step_name, False, "gripper trajectory goal rejected")
                self.finish_failed(f"{step_name}: gripper trajectory goal rejected")
                return
            self.gripper_goal_rejection_retry_count = 0
            goal_handle.get_result_async().add_done_callback(
                lambda done_future: self.on_gripper_trajectory_result(
                    done_future,
                    step_name,
                    target_position,
                    start_finger_positions,
                    pose_key,
                    next_callback,
                )
            )

        def schedule_gripper_trajectory_retry(
            self,
            step_name: str,
            target_position: float,
            pose_key: Optional[str],
            next_callback,
        ) -> None:
            if self.gripper_goal_rejection_retry_timer is not None:
                self.gripper_goal_rejection_retry_timer.cancel()

            def retry() -> None:
                if self.gripper_goal_rejection_retry_timer is not None:
                    self.gripper_goal_rejection_retry_timer.cancel()
                    self.gripper_goal_rejection_retry_timer = None
                self.run_gripper_trajectory_step(
                    step_name,
                    target_position,
                    pose_key,
                    next_callback,
                )

            self.gripper_goal_rejection_retry_timer = self.create_timer(
                self.gripper_goal_rejection_retry_delay_s,
                retry,
            )

        def on_gripper_trajectory_result(
            self,
            future,
            step_name: str,
            target_position: float,
            start_finger_positions: List[float],
            pose_key: Optional[str],
            next_callback,
        ) -> None:
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code)
            success = (
                result_wrapper.status == GoalStatus.STATUS_SUCCEEDED
                and error_code == FollowJointTrajectory.Result.SUCCESSFUL
            )
            if not success:
                if getattr(self, "enable_dynamic_replanning", False):
                    failure = f"gripper_status={result_wrapper.status}, follow_joint_trajectory_error={error_code}"
                    self.record_step(step_name, False, failure)
                    self.finish_failed(f"{step_name}: {failure}")
                    return
                current_by_name = {}
                if self.latest_joint_state is not None:
                    current_by_name = dict(
                        zip(self.latest_joint_state.name, self.latest_joint_state.position)
                    )
                finger_positions = [
                    float(current_by_name[name])
                    for name in ("panda_finger_joint1", "panda_finger_joint2")
                    if name in current_by_name
                ]
                if (
                    step_name == "gripper_closed"
                    and self.candidate is not None
                    and isinstance(self.candidate.get("grasp_pose"), dict)
                ):
                    grasp_pose = self.candidate["grasp_pose"]
                    orientation = grasp_pose.get("orientation")
                    if isinstance(orientation, dict):
                        self.pending_finger_center_correction = (
                            finger_asymmetry_correction(
                                finger_positions,
                                orientation,
                                self.grasp_finger_asymmetry_correction_gain,
                                self.grasp_finger_asymmetry_min_m,
                                self.grasp_finger_max_correction_m,
                            )
                        )
                endpoint_outcome = None
                contact_outcome = None
                if error_code == FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED:
                    endpoint_outcome = measured_gripper_endpoint_outcome(
                        target_position,
                        finger_positions,
                        self.gripper_endpoint_acceptance_tolerance_m,
                    )
                    contact_outcome = contact_limited_gripper_outcome(
                        step_name,
                        pose_key,
                        finger_positions,
                    )
                if endpoint_outcome is not None:
                    self.record_step(step_name, True, endpoint_outcome)
                    self.publish_demo_state(step_name, pose_key, "measured_endpoint")
                    next_callback()
                    return
                if contact_outcome is not None:
                    self.record_step(step_name, True, contact_outcome)
                    self.publish_demo_state(step_name, pose_key, "contact_limited")
                    next_callback()
                    return
                finger_debug = ""
                if finger_positions:
                    position_text = ", ".join(
                        f"{position:.4f}" for position in finger_positions
                    )
                    opening = sum(finger_positions)
                    finger_debug = (
                        f", fingers=[{position_text}], opening={opening:.4f}m"
                    )
                reason = (
                    f"gripper_status={result_wrapper.status}, "
                    f"follow_joint_trajectory_error={error_code}, "
                    f"message={result_wrapper.result.error_string}"
                    f"{finger_debug}"
                )
                self.record_step(step_name, False, reason)
                close_timed_out_without_motion = (
                    error_code
                    == FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                    and gripper_close_stalled(
                        step_name,
                        target_position,
                        start_finger_positions,
                        finger_positions,
                        self.gripper_close_min_movement_m,
                    )
                )
                if (
                    close_timed_out_without_motion
                    and self.gripper_close_in_place_retry_count
                    < self.gripper_close_in_place_max_retries
                ):
                    self.gripper_close_in_place_retry_count += 1
                    self.gripper_close_in_place_retry_total += 1
                    retry_reason = (
                        "close command produced no measurable finger motion; "
                        f"retry={self.gripper_close_in_place_retry_count}/"
                        f"{self.gripper_close_in_place_max_retries}"
                    )
                    self.record_step(
                        "gripper_closed_in_place_retry",
                        True,
                        retry_reason,
                    )
                    self.get_logger().warn(
                        "Gripper close timed out without finger motion; "
                        "retrying at the current grasp pose."
                    )
                    self.run_gripper_step(
                        step_name,
                        target_position,
                        pose_key,
                        next_callback,
                    )
                    return
                if (
                    step_name == "gripper_open"
                    and pose_key is None
                    and self.gripper_free_motion_retry_count
                    < self.gripper_free_motion_max_retries
                ):
                    self.gripper_free_motion_retry_count += 1
                    self.get_logger().warn(
                        "Retrying free-space gripper open "
                        f"({self.gripper_free_motion_retry_count}/"
                        f"{self.gripper_free_motion_max_retries})."
                    )
                    self.run_gripper_step(
                        step_name,
                        self.gripper_open_position,
                        pose_key,
                        next_callback,
                    )
                    return
                if (
                    step_name == "gripper_closed"
                    and self.enable_physical_grasp_verification
                    and self.grasp_probe_retry_count < self.grasp_probe_max_retries
                ):
                    self.grasp_probe_retry_count += 1
                    self.run_gripper_step(
                        "gripper_recovery_open",
                        self.gripper_open_position,
                        None,
                        self.after_grasp_recovery_open,
                    )
                    return
                self.finish_failed(f"{step_name}: {reason}")
                return
            current_by_name = {}
            if self.latest_joint_state is not None:
                current_by_name = dict(
                    zip(self.latest_joint_state.name, self.latest_joint_state.position)
                )
            finger_positions = [
                float(current_by_name[name])
                for name in ("panda_finger_joint1", "panda_finger_joint2")
                if name in current_by_name
            ]
            outcome = "follow_joint_trajectory_executed"
            if len(finger_positions) == 2:
                outcome += (
                    ", fingers=["
                    + ", ".join(f"{position:.4f}" for position in finger_positions)
                    + f"], opening={sum(finger_positions):.4f}m"
                )
            self.record_step(step_name, True, outcome)
            self.publish_demo_state(step_name, pose_key, "executed")
            next_callback()

        def on_gripper_goal_response(
            self,
            future,
            step_name: str,
            pose_key: Optional[str],
            next_callback,
        ) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.record_step(step_name, False, "gripper goal rejected")
                self.finish_failed(f"{step_name}: gripper goal rejected")
                return
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda done_future: self.on_gripper_result(
                    done_future,
                    step_name,
                    pose_key,
                    next_callback,
                )
            )

        def on_gripper_result(
            self,
            future,
            step_name: str,
            pose_key: Optional[str],
            next_callback,
        ) -> None:
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code.val)
            success = result_wrapper.status == GoalStatus.STATUS_SUCCEEDED and error_code == 1
            if not success:
                failure = f"gripper_status={result_wrapper.status}, moveit_error_code={error_code}"
                self.record_step(step_name, False, failure)
                self.finish_failed(f"{step_name}: {failure}")
                return
            self.record_step(step_name, True, "move_group_executed")
            self.publish_demo_state(step_name, pose_key, "executed")
            next_callback()

        def make_gripper_motion_plan_request(self, finger_position: float) -> MotionPlanRequest:
            request = MotionPlanRequest()
            request.group_name = self.gripper_group_name
            request.start_state.is_diff = True
            request.num_planning_attempts = self.gripper_planning_attempts
            request.allowed_planning_time = self.gripper_allowed_planning_time
            request.max_velocity_scaling_factor = 0.2
            request.max_acceleration_scaling_factor = 0.2

            constraints = Constraints()
            constraints.name = f"{self.gripper_group_name}_joint_goal"
            for joint_name in ("panda_finger_joint1", "panda_finger_joint2"):
                joint_constraint = JointConstraint()
                joint_constraint.joint_name = joint_name
                joint_constraint.position = finger_position
                joint_constraint.tolerance_above = 0.002
                joint_constraint.tolerance_below = 0.002
                joint_constraint.weight = 1.0
                constraints.joint_constraints.append(joint_constraint)
            request.goal_constraints = [constraints]
            return request

        def make_gripper_planning_options(self) -> PlanningOptions:
            options = PlanningOptions()
            options.plan_only = False
            options.look_around = False
            options.replan = False
            return options

        def finish_success(self) -> None:
            self.tactile_release_verified = False
            self.tactile_release_retry_count = 0
            self.release_reference_target_pose = self.latest_physical_target_pose
            if getattr(self, "gripper_command_policy", "legacy") == SHARED_HAND_POLICY:
                self.run_gripper_step(
                    "gripper_open", self.gripper_open_position, "place_pose",
                    self.after_release_gripper_open,
                )
                return
            self.run_gripper_step(
                "gripper_release",
                self.gripper_release_position,
                "place_pose",
                self.after_gripper_release_stage,
            )

        def after_gripper_release_stage(self) -> None:
            if self.gripper_release_settle_s <= 0.0:
                self.complete_release_open()
                return
            if self.gripper_release_settle_timer is not None:
                self.gripper_release_settle_timer.cancel()
            self.gripper_release_settle_timer = self.create_timer(
                self.gripper_release_settle_s,
                self.complete_release_open,
            )

        def complete_release_open(self) -> None:
            if self.gripper_release_settle_timer is not None:
                self.gripper_release_settle_timer.cancel()
                self.gripper_release_settle_timer = None
            if self.enable_tactile_grasp_supervision:
                self.last_target_contact_ns = {"left": None, "right": None}
                self.latest_tactile_target_collisions = {"left": [], "right": []}
            self.run_gripper_step(
                "gripper_open",
                self.gripper_open_position,
                "place_pose",
                self.after_release_gripper_open,
            )

        def after_release_gripper_open(self) -> None:
            self.with_payload_contacts('RELEASED_CLEARANCE', self.after_release_gripper_open_contact)

        def after_release_gripper_open_contact(self) -> None:
            self.publish_demo_state("object_released", "place_pose", "visualized")
            if self.release_settle_s > 0.0:
                if self.release_settle_timer is not None:
                    self.release_settle_timer.cancel()
                self.release_settle_timer = self.create_timer(
                    self.release_settle_s,
                    self.after_release_settle,
                )
                return
            self.after_release_settle()

        def after_release_settle(self) -> None:
            if self.release_settle_timer is not None:
                self.release_settle_timer.cancel()
                self.release_settle_timer = None
            if self.enable_tactile_grasp_supervision:
                released, contact_reason = self.tactile_release_status()
                self.record_step("tactile_release_check", released, contact_reason)
                if not released:
                    if (
                        self.tactile_release_retry_count
                        >= self.tactile_release_max_retries
                    ):
                        self.finish_failed(
                            "tactile_release_check failed after retries: "
                            f"{contact_reason}"
                        )
                        return
                    self.tactile_release_retry_count += 1
                    self.last_target_contact_ns = {"left": None, "right": None}
                    self.latest_tactile_target_collisions = {
                        "left": [],
                        "right": [],
                    }
                    self.run_gripper_step(
                        "gripper_open",
                        self.gripper_open_position,
                        "place_pose",
                        self.after_release_gripper_open,
                    )
                    return
                self.tactile_release_verified = True
            if not self.release_object_motion_is_safe():
                return
            if self.candidate is None:
                self.finish_failed("release retreat: candidate missing")
                return
            clearance_pose = self.current_release_clearance_pose()
            if clearance_pose is None:
                self.finish_failed("release retreat: current panda_hand transform unavailable")
                return
            self.candidate["release_clearance_pose"] = clearance_pose
            self.plan_cartesian_step(
                "cartesian_retreat",
                "release_clearance_pose",
                self.after_release_retreat,
            )

        def tactile_release_status(self) -> Tuple[bool, str]:
            now_ns = self.get_clock().now().nanoseconds
            maximum_age_ns = int(
                self.tactile_contact_max_age_s * 1_000_000_000
            )
            active_sides = []
            details = []
            for side in ("left", "right"):
                timestamp = self.last_target_contact_ns.get(side)
                recent = (
                    timestamp is not None
                    and 0 <= now_ns - timestamp <= maximum_age_ns
                )
                if recent:
                    active_sides.append(side)
                age_text = "never"
                if timestamp is not None:
                    age_text = f"{max(0, now_ns - timestamp) / 1e9:.3f}s"
                details.append(
                    f"{side}=recent_target_contact:{recent},age:{age_text}"
                )
            return not active_sides, "; ".join(details)

        def release_object_motion_is_safe(self) -> bool:
            reference = self.release_reference_target_pose
            settled = self.latest_physical_target_pose
            if not self.enable_physical_grasp_verification:
                return True
            if reference is None or settled is None:
                self.record_step(
                    "release_object_motion_check",
                    False,
                    "target pose unavailable",
                )
                self.finish_failed("release_object_motion_check: target pose unavailable")
                return False
            horizontal, vertical, total = release_object_motion(reference, settled)
            self.release_object_horizontal_motion_m = horizontal
            self.release_object_vertical_motion_m = vertical
            self.release_object_motion_m = total
            success = (
                horizontal <= self.release_object_max_horizontal_motion_m
                and vertical <= self.release_object_max_vertical_motion_m
            )
            reason = (
                f"horizontal={horizontal:.4f}m, vertical={vertical:.4f}m, "
                f"total={total:.4f}m, limits=["
                f"{self.release_object_max_horizontal_motion_m:.4f}, "
                f"{self.release_object_max_vertical_motion_m:.4f}]m"
            )
            self.record_step("release_object_motion_check", success, reason)
            if not success:
                self.finish_failed(f"release_object_motion_check failed: {reason}")
            return success

        def after_release_retreat(self) -> None:
            self.with_payload_contacts('FINISHED_WORLD', self.after_release_retreat_contact)

        def after_release_retreat_contact(self) -> None:
            if not self.return_home_after_success:
                self.publish_result("SUCCESS", "")
                return
            # The physical cube can settle away from the nominal place pose.
            # After a collision-checked vertical retreat, remove that stale
            # nominal PlanningScene copy before planning the return motion.
            self.publish_demo_state(
                "object_collision_cleared",
                "release_clearance_pose",
                "visualized",
            )
            if self.home_scene_ack_enabled or self.return_home_scene_settle_s <= 0.0:
                self.plan_return_home()
                return
            if self.return_home_scene_settle_timer is not None:
                self.return_home_scene_settle_timer.cancel()
            self.return_home_scene_settle_timer = self.create_timer(
                self.return_home_scene_settle_s,
                self.after_return_home_scene_settle,
            )

        def plan_bounded_release_retreat(self, pose_key: str, next_callback) -> None:
            if self.candidate is None or not isinstance(self.candidate.get(pose_key), dict):
                self.finish_failed("ompl_retreat_fallback: clearance pose missing")
                return
            goal = MoveGroup.Goal()
            goal.request = self.make_motion_plan_request(
                self.to_pose_stamped(self.candidate[pose_key]),
                self.current_start_state,
                constrain_orientation=True,
                planner_id=self.planner_ids[0],
            )
            # Always inspect this contact-zone trajectory before execution.
            goal.planning_options = self.make_planning_options()
            self.get_logger().info(
                "Planning bounded ompl_retreat_fallback to release clearance pose."
            )
            future = self.move_client.send_goal_async(goal)
            future.add_done_callback(
                lambda done_future: self.on_bounded_release_retreat_goal(
                    done_future, pose_key, next_callback
                )
            )

        def on_bounded_release_retreat_goal(self, future, pose_key: str, next_callback) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.record_step("ompl_retreat_fallback", False, "goal rejected")
                self.finish_failed("ompl_retreat_fallback: goal rejected")
                return
            goal_handle.get_result_async().add_done_callback(
                lambda done_future: self.on_bounded_release_retreat_result(
                    done_future, pose_key, next_callback
                )
            )

        def on_bounded_release_retreat_result(
            self,
            future,
            pose_key: str,
            next_callback,
        ) -> None:
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code.val)
            success = result_wrapper.status == GoalStatus.STATUS_SUCCEEDED and error_code == 1
            if not success:
                reason = (
                    f"planner_id={self.planner_ids[0]}, action_status={result_wrapper.status}, "
                    f"moveit_error_code={error_code}"
                )
                self.record_step("ompl_retreat_fallback", False, reason)
                self.finish_failed(f"ompl_retreat_fallback: {reason}")
                return
            trajectory = result_wrapper.result.planned_trajectory
            position_rows = [
                [float(value) for value in point.positions]
                for point in trajectory.joint_trajectory.points
            ]
            path_length = joint_path_length(position_rows)
            if path_length > self.release_retreat_max_joint_path_length:
                reason = (
                    f"joint_path_length={path_length:.3f}rad exceeds safe limit "
                    f"{self.release_retreat_max_joint_path_length:.3f}rad"
                )
                self.record_step("ompl_retreat_fallback", False, reason)
                self.finish_failed(f"ompl_retreat_fallback: {reason}")
                return
            self.ompl_metrics.append(
                {
                    "step": "ompl_retreat_fallback",
                    "planner_id": self.planner_ids[0],
                    "planning_time_s": float(
                        getattr(result_wrapper.result, "planning_time", 0.0)
                    ),
                    "joint_path_length_rad": path_length,
                    "trajectory_points": len(position_rows),
                }
            )
            self.current_start_state = self.end_state_from_trajectory(trajectory)
            if self.current_start_state is None:
                self.record_step(
                    "ompl_retreat_fallback", False, "planned trajectory has no joint endpoint"
                )
                self.finish_failed(
                    "ompl_retreat_fallback: planned trajectory has no joint endpoint"
                )
                return
            self.handle_successful_trajectory(
                "ompl_retreat_fallback",
                pose_key,
                trajectory,
                f"joint_path_length={path_length:.3f}rad within safe limit",
                next_callback,
                getattr(result_wrapper.result, "trajectory_start", None),
            )

        def after_return_home_scene_settle(self) -> None:
            if self.return_home_scene_settle_timer is not None:
                self.return_home_scene_settle_timer.cancel()
                self.return_home_scene_settle_timer = None
            self.plan_return_home()

        def current_release_clearance_pose(self) -> Optional[Dict[str, object]]:
            if self.candidate is None:
                return None
            pre_place_pose = self.candidate.get("pre_place_pose")
            if isinstance(pre_place_pose, dict):
                # Reverse the known collision-checked place descent. This avoids
                # solving a fresh IK branch beside the newly released object.
                place_pose = self.candidate.get("place_pose")
                extra_clearance = 0.0
                if isinstance(place_pose, dict):
                    extra_clearance = max(
                        0.0,
                        float(place_pose["position"]["z"])
                        + self.release_clearance_height
                        - float(pre_place_pose["position"]["z"]),
                    )
                return translated_pose_dict(
                    pre_place_pose,
                    (0.0, 0.0, extra_clearance),
                )
            place_pose = self.candidate.get("place_pose")
            if not isinstance(place_pose, dict):
                return None
            frame_id = str(place_pose["frame_id"])
            try:
                transform = self.tf_buffer.lookup_transform(
                    frame_id,
                    self.end_effector_link,
                    Time(),
                )
            except TransformException as exc:
                self.get_logger().error(f"Release clearance TF lookup failed: {exc}")
                return None
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            return {
                "frame_id": frame_id,
                "position": {
                    "x": float(translation.x),
                    "y": float(translation.y),
                    "z": float(translation.z) + max(0.05, self.release_clearance_height),
                },
                "orientation": {
                    "x": float(rotation.x),
                    "y": float(rotation.y),
                    "z": float(rotation.z),
                    "w": float(rotation.w),
                },
            }

        def plan_return_home(self) -> None:
            goal = MoveGroup.Goal()
            goal.request = self.make_home_motion_plan_request()
            goal.planning_options = self.make_planning_options()
            if self.home_scene_ack_enabled:
                from .payload_contact_session import bind_home_plan
                try:
                    session = self.payload_contact_session
                    if session is None or session.busy or session.phase != 'FINISHED_WORLD':
                        raise ValueError('Home scene ownership is not finished')
                    bind_home_plan(session.events[-1], time.monotonic())
                except (KeyError, ValueError, TypeError, IndexError) as error:
                    self.finish_failed('return_home scene readiness: '+str(error))
                    return
            self.get_logger().info("Planning collision-aware return_home after release clearance.")
            future = self.move_client.send_goal_async(goal)
            future.add_done_callback(self.on_return_home_goal_response)

        def on_return_home_goal_response(self, future) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.retry_or_fail_return_home("goal rejected")
                return
            goal_handle.get_result_async().add_done_callback(self.on_return_home_result)

        def on_return_home_result(self, future) -> None:
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code.val)
            success = result_wrapper.status == GoalStatus.STATUS_SUCCEEDED and error_code == 1
            if not success:
                reason = f"action_status={result_wrapper.status}, moveit_error_code={error_code}"
                self.retry_or_fail_return_home(reason)
                return
            trajectory = result_wrapper.result.planned_trajectory
            position_rows = [
                [float(value) for value in point.positions]
                for point in trajectory.joint_trajectory.points
            ]
            self.ompl_metrics.append(
                {
                    "step": "return_home",
                    "planner_id": self.planner_ids[0],
                    "planning_time_s": float(
                        getattr(result_wrapper.result, "planning_time", 0.0)
                    ),
                    "joint_path_length_rad": joint_path_length(position_rows),
                    "trajectory_points": len(position_rows),
                }
            )
            self.current_start_state = self.end_state_from_trajectory(trajectory)
            if self.current_start_state is None:
                self.record_step("return_home", False, "planned trajectory has no joint endpoint")
                self.finish_failed("return_home: planned trajectory has no joint endpoint")
                return
            self.handle_successful_trajectory(
                "return_home",
                None,
                trajectory,
                "",
                self.after_return_home,
                getattr(result_wrapper.result, "trajectory_start", None),
            )

        def retry_or_fail_return_home(self, reason: str) -> None:
            # The MoveGroup goal above is plan-only. If planning or final path
            # validation rejects it, the robot has not moved and replanning from
            # the same measured state is safe. Execution failures are handled by
            # handle_successful_trajectory and deliberately do not enter here.
            if self.return_home_retry_count < self.return_home_max_retries:
                self.return_home_retry_count += 1
                retry_reason = (
                    f"{reason}, retry={self.return_home_retry_count}/"
                    f"{self.return_home_max_retries}"
                )
                self.record_step("return_home_replan", False, retry_reason)
                self.get_logger().warn(
                    "return_home planning was rejected before execution; "
                    f"replanning from the unchanged state "
                    f"({self.return_home_retry_count}/"
                    f"{self.return_home_max_retries})."
                )
                if self.home_scene_ack_enabled:
                    self.with_payload_contacts('FINISHED_WORLD', self.plan_return_home)
                else:
                    self.plan_return_home()
                return
            self.record_step("return_home", False, reason)
            self.finish_failed(f"return_home: {reason}")

        def after_return_home(self) -> None:
            self.publish_result("SUCCESS", "")

        def finish_failed(self, reason: str) -> None:
            if self.servo_descent_active:
                self.stop_servo_descent_output()
                if self.servo_pause_client.service_is_ready():
                    request = SetBool.Request()
                    request.data = True
                    self.servo_pause_client.call_async(request)
                self.servo_descent_active = False
            self.publish_result("FAILED", reason)

        def make_motion_plan_request(
            self,
            target_pose: PoseStamped,
            start_state: Optional[RobotState],
            constrain_orientation: bool,
            planner_id: str,
            orientation_tolerance: Optional[float] = None,
        ) -> MotionPlanRequest:
            request = MotionPlanRequest()
            request.group_name = self.group_name
            if start_state is not None:
                request.start_state = start_state
            else:
                request.start_state.is_diff = True
            request.num_planning_attempts = self.planning_attempts
            request.allowed_planning_time = self.allowed_planning_time
            request.max_velocity_scaling_factor = (
                self.ompl_velocity_scaling_factor
            )
            request.max_acceleration_scaling_factor = (
                self.ompl_velocity_scaling_factor
            )
            request.pipeline_id = self.planning_pipeline_id
            request.planner_id = planner_id
            request.goal_constraints = [
                self.make_pose_constraint(
                    target_pose,
                    constrain_orientation,
                    orientation_tolerance,
                )
            ]
            return request

        def make_joint_motion_plan_request(
            self,
            joint_positions: List[float],
            start_state: Optional[RobotState],
            planner_id: str,
            tolerance_rad: float,
        ) -> MotionPlanRequest:
            request = MotionPlanRequest()
            request.group_name = self.group_name
            if start_state is not None:
                request.start_state = start_state
            else:
                request.start_state.is_diff = True
            request.num_planning_attempts = self.planning_attempts
            request.allowed_planning_time = self.allowed_planning_time
            request.max_velocity_scaling_factor = (
                self.ompl_velocity_scaling_factor
            )
            request.max_acceleration_scaling_factor = (
                self.ompl_velocity_scaling_factor
            )
            request.pipeline_id = self.planning_pipeline_id
            request.planner_id = planner_id
            constraints = Constraints()
            constraints.name = "paired_pre_place_joint_replay"
            for joint_name, position in zip(PANDA_ARM_JOINTS, joint_positions):
                joint_constraint = JointConstraint()
                joint_constraint.joint_name = joint_name
                joint_constraint.position = float(position)
                joint_constraint.tolerance_above = tolerance_rad
                joint_constraint.tolerance_below = tolerance_rad
                joint_constraint.weight = 1.0
                constraints.joint_constraints.append(joint_constraint)
            request.goal_constraints = [constraints]
            return request

        def make_home_motion_plan_request(self) -> MotionPlanRequest:
            request = MotionPlanRequest()
            request.group_name = self.group_name
            request.start_state.is_diff = True
            if not self.execute_trajectories or self.visualize_only_execution:
                if self.current_start_state is not None:
                    request.start_state = deepcopy(self.current_start_state)
            request.num_planning_attempts = self.planning_attempts
            request.allowed_planning_time = self.allowed_planning_time
            request.max_velocity_scaling_factor = (
                self.ompl_velocity_scaling_factor
            )
            request.max_acceleration_scaling_factor = (
                self.ompl_velocity_scaling_factor
            )
            request.pipeline_id = self.planning_pipeline_id
            request.planner_id = self.planner_ids[0]

            home_state = self.fixed_home_state()
            constraints = Constraints()
            constraints.name = "panda_home_joint_goal"
            for joint_name, position in zip(
                home_state.joint_state.name,
                home_state.joint_state.position,
            ):
                if joint_name not in PANDA_ARM_JOINTS:
                    continue
                joint_constraint = JointConstraint()
                joint_constraint.joint_name = joint_name
                joint_constraint.position = float(position)
                joint_constraint.tolerance_above = 0.01
                joint_constraint.tolerance_below = 0.01
                joint_constraint.weight = 1.0
                constraints.joint_constraints.append(joint_constraint)
            request.goal_constraints = [constraints]
            return request

        def make_pose_constraint(
            self,
            target_pose: PoseStamped,
            constrain_orientation: bool,
            orientation_tolerance: Optional[float] = None,
        ) -> Constraints:
            constraints = Constraints()
            constraints.name = f"{self.end_effector_link}_pose_goal"

            sphere = SolidPrimitive()
            sphere.type = SolidPrimitive.SPHERE
            sphere.dimensions = [self.position_tolerance]

            position_constraint = PositionConstraint()
            position_constraint.header = target_pose.header
            position_constraint.link_name = self.end_effector_link
            position_constraint.constraint_region.primitives.append(sphere)
            position_constraint.constraint_region.primitive_poses.append(target_pose.pose)
            position_constraint.weight = 1.0

            constraints.position_constraints.append(position_constraint)
            if constrain_orientation:
                tolerance = (
                    self.pre_grasp_orientation_tolerance
                    if orientation_tolerance is None
                    else max(0.001, float(orientation_tolerance))
                )
                orientation_constraint = OrientationConstraint()
                orientation_constraint.header = target_pose.header
                orientation_constraint.link_name = self.end_effector_link
                orientation_constraint.orientation = target_pose.pose.orientation
                orientation_constraint.absolute_x_axis_tolerance = tolerance
                orientation_constraint.absolute_y_axis_tolerance = tolerance
                orientation_constraint.absolute_z_axis_tolerance = tolerance
                orientation_constraint.weight = 1.0
                constraints.orientation_constraints.append(orientation_constraint)
            return constraints

        def make_planning_options(self) -> PlanningOptions:
            options = PlanningOptions()
            options.plan_only = True
            options.look_around = False
            options.replan = False
            return options

        def make_ompl_planning_options(self) -> PlanningOptions:
            options = self.make_planning_options()
            if self.ompl_was_executed_by_move_group():
                options.plan_only = False
            return options

        def ompl_was_executed_by_move_group(self) -> bool:
            return (
                self.execute_trajectories
                and not self.visualize_only_execution
                and self.ompl_execution_backend == "move_group"
                and getattr(self,'arm_timing_policy','none')=='none'
            )

        def to_pose_stamped(self, pose_data: Dict[str, object]) -> PoseStamped:
            message = PoseStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = str(pose_data["frame_id"])
            message.pose = self.to_pose(pose_data)
            return message

        def to_pose(self, pose_data: Dict[str, object]) -> Pose:
            pose = Pose()
            position = pose_data["position"]
            orientation = pose_data["orientation"]
            pose.position.x = float(position["x"])
            pose.position.y = float(position["y"])
            pose.position.z = float(position["z"])
            pose.orientation.x = float(orientation["x"])
            pose.orientation.y = float(orientation["y"])
            pose.orientation.z = float(orientation["z"])
            pose.orientation.w = float(orientation["w"])
            return pose

        def end_state_from_trajectory(self, trajectory) -> Optional[RobotState]:
            joint_trajectory = trajectory.joint_trajectory
            if not joint_trajectory.points:
                return None
            last_point = joint_trajectory.points[-1]
            state = RobotState()
            state.joint_state.header.stamp = self.get_clock().now().to_msg()
            state.joint_state.name = list(joint_trajectory.joint_names)
            state.joint_state.position = list(last_point.positions)
            if not self.execute_trajectories or self.visualize_only_execution:
                prior = self.current_start_state
                if prior is not None:
                    state.joint_state.name, state.joint_state.position = merge_joint_positions(
                        state.joint_state.name, state.joint_state.position,
                        prior.joint_state.name, prior.joint_state.position,
                    )
            # A trajectory endpoint does not describe attached collision bodies.
            state.is_diff = True
            return state

        def fixed_home_state(self) -> RobotState:
            state = RobotState()
            state.joint_state.header.stamp = self.get_clock().now().to_msg()
            state.joint_state.name = [
                "panda_joint1",
                "panda_joint2",
                "panda_joint3",
                "panda_joint4",
                "panda_joint5",
                "panda_joint6",
                "panda_joint7",
            ]
            state.joint_state.position = [
                0.0,
                -0.785,
                0.0,
                -2.356,
                0.0,
                1.571,
                0.785,
            ]
            if not self.execute_trajectories or self.visualize_only_execution:
                state.joint_state.name.extend(PANDA_FINGER_JOINTS)
                state.joint_state.position.extend([self.plan_only_initial_finger_position] * 2)
            # Home joints are a joint-only override, not an empty-payload scene.
            state.is_diff = True
            return state

        def publish_display_trajectory(self, start_state: RobotState, trajectory) -> None:
            message = DisplayTrajectory()
            message.trajectory_start = start_state
            message.trajectory.append(trajectory)
            self.display_publisher.publish(message)

        def on_dynamic_clock(self, message) -> None:
            execution = self.dynamic_execution
            if execution is not None and execution.current():
                execution.stop.on_clock(message.clock, time.monotonic())

        def on_dynamic_replan_request(self, message: String) -> None:
            execution = self.dynamic_execution
            if execution is None or self.active_execute_goal_handle is not execution.handle:
                return
            try:
                payload = json.loads(message.data)
            except json.JSONDecodeError:
                return
            if not execution.request(payload):
                return
            self.publish_demo_state(execution.step, None, "canceling_for_dynamic_obstacle")
            self.trajectory_execution_event_publisher.publish(String(data="stop"))
            self.get_logger().warn(f"Canceling {execution.step} for a sensed obstacle.")

        def retime_arm_command(self,step_name,pose_key,trajectory,reason,next_callback,display_start_state,replan_callback):
            from panda_manipulation_cpp.srv import RetimeArmTrajectory
            from .computation_budget import BudgetExceeded
            from .shared_arm_timing import POLICY,trajectory_digest,response_timing_report,response_timing_errors
            from .payload_contact_session import scene_snapshot
            from .execution_scene_readback import snapshot_errors
            session=self.payload_contact_session
            if len(self.arm_timing_events)>=64:
                self.finish_failed('shared arm timing request budget exceeded')
                return
            request=RetimeArmTrajectory.Request()
            request.arm_timing_policy=POLICY;request.phase=session.phase;request.trajectory=deepcopy(trajectory)
            request.command_clearance_policy=getattr(self,'command_clearance_policy','none')
            from .loaded_transfer_orientation import retime_request
            from .low_attitude_transfer import retime_constraints
            from .loaded_start_alignment import retime_request as alignment_request,validate_retimed
            from .carry_prefix_join import retime_request as join_request,validate_retimed as validate_join
            try:
                orientation=retime_request(self,step_name,request)
                attitude=retime_constraints(self,step_name,request)
                alignment=alignment_request(self,step_name,request)
                join=join_request(self,step_name,request)
            except (ValueError,KeyError,TypeError,AttributeError) as error:
                self.finish_failed('loaded orientation retiming admission: '+str(error));return
            expected=deepcopy(session.expected)
            event=dict(sequence=len(self.arm_timing_events)+1,step=step_name,phase=session.phase,
                input_trajectory_sha256=trajectory_digest(trajectory),source_expected=expected,
                errors=[],executed=False,controller_commanded=False)
            self.arm_timing_events.append(event)
            if orientation is not None:event['loaded_transfer_orientation']=orientation
            if attitude is not None:event['low_attitude_constraints']=attitude
            if alignment is not None:event['loaded_start_alignment_constraints']=alignment
            if join is not None:event['prefix_start_join_constraints']=join
            def failed(message):
                event['errors'].append(str(message))
                if self.active:self.finish_failed('shared arm timing: '+str(message))
            def ready(scheduled):
                digest=trajectory_digest(scheduled)
                event['retimed_trajectory_sha256']=digest
                self.arm_timing_approved[(step_name,session.phase,digest)]=event
                self.handle_successful_trajectory(step_name,pose_key,scheduled,reason,next_callback,
                    display_start_state,replan_callback,shared_timing_ready=True)
            def received(response):
                if not self.active:return
                try:
                    errors=response_timing_errors(request,response)
                    if orientation is not None or attitude is not None or alignment is not None or join is not None:
                        event['path_constraints_checked']=response.path_constraints_checked
                        if response.path_constraints_checked is not True:
                            errors.append('retimed loaded path constraints were not checked')
                    if request.command_clearance_policy!='none':
                        from .command_clearance import response_report,metric_errors
                        event['clearance']=response_report(response)
                        errors+=metric_errors(event['clearance'],response.validated_samples)
                    observed=scene_snapshot(response.source_scope)
                    errors+=snapshot_errors(expected,observed)
                    event.update(timing=response_timing_report(response),source_observed=observed,
                                 wall_time_s=response.wall_time_s,validated_samples=response.validated_samples,errors=errors)
                    if errors:
                        failed('; '.join(errors));return
                    if session.busy or session.phase!=request.phase:
                        failed('contact phase changed during retiming');return
                    if alignment is not None:validate_retimed(self,response.trajectory)
                    if join is not None:validate_join(self,response.trajectory)
                    scheduled=response.trajectory
                    if step_name=='cartesian_lift' and getattr(self,'fixed_lift_time_profile','off')!='off':
                        from .fixed_lift_time_study import record_schedule
                        record_schedule(self,request,scheduled,event,ready,failed)
                        return
                    if getattr(self,'online_outside_connection',False) and step_name.startswith(
                            ('cartesian_pre_place_transfer_stage_','cartesian_place_descent_stage_')):
                        from .outside_route import final_check
                        final_check(self,step_name,scheduled,event,ready,failed);return
                    if getattr(self,'enable_transfer_duration_guard',False) and session.phase=='ATTACHED_TRANSFER':
                        from .transfer_dispatch_guard import record_path,valid_refusal
                        refusals=record_path(event,scheduled)
                        if refusals:
                            event['errors'].extend(refusals)
                            if not valid_refusal(event,True):
                                self.finish_failed('transfer dispatch guard: invalid refusal evidence')
                                return
                            why='; '.join(refusals)
                            self.current_start_state=None
                            if getattr(self,'enable_calibrated_suffix',False):
                                self.finish_failed('calibrated transfer dispatch guard: '+why)
                                return
                            if self.try_pre_place_transfer_ompl_fallback(step_name,pose_key,planning_failure=why):
                                return
                            if self.active and step_name=='ompl_to_pre_place':
                                self.retry_or_fail_pre_place_candidate(why)
                            elif self.active:
                                self.finish_failed('transfer dispatch guard: '+why)
                            return
                    from .grip_compare_prefix import STEP as PREFIX
                    if (getattr(self,'enable_calibrated_suffix',False) and session.phase=='ATTACHED_TRANSFER'
                            and step_name in ('ompl_to_pre_place',PREFIX)):
                        self.private_loaded_execution.schedule_retimed(event,scheduled,request.path_constraints,ready,failed)
                        return
                    if (getattr(self,'enable_continuous_loaded_descent',False)
                            and step_name.startswith('cartesian_place_descent_stage_')):
                        from .velocity_limited_descent import await_dispatch_feedback
                        await_dispatch_feedback(self,event,scheduled,ready,failed)
                        return
                    from .velocity_limited_descent import (
                        HomeClearanceRefusal, RetreatClearanceRefusal, active as descent_active, retiming_evidence,
                    )
                    if descent_active(self):
                        try:
                            retiming_evidence(self, event, scheduled)
                        except HomeClearanceRefusal as error:
                            event['errors'].append(str(error))
                            self.current_start_state=None
                            self.retry_or_fail_return_home(str(error))
                            return
                        except RetreatClearanceRefusal as error:
                            if (self.use_ompl_for_place and self.allow_ompl_release_retreat_fallback
                                    and not self.retreat_ompl_fallback_used and self.tactile_release_verified):
                                event['errors'].append(str(error))
                                self.retreat_ompl_fallback_used=True
                                self.current_start_state=None
                                self.record_step('cartesian_retreat_ompl_fallback',False,str(error))
                                self.plan_bounded_release_retreat(pose_key,next_callback)
                            else:
                                failed(str(error))
                            return
                    if step_name=='ompl_to_pre_place' and getattr(self,'enable_flat_transfer_duration_screen',False):
                        from .carry_time_law import time_ns
                        from .loaded_transfer_duration import command_schedule,confirm
                        from .private_loaded_reverse import verify_anchor
                        operation=self.private_loaded_execution
                        self.computation_budget.check()
                        current=verify_anchor(self,operation.anchor)
                        if getattr(self,'enable_flat_transfer_spline_projection',False):
                            from .loaded_transfer_duration import selected_record
                            from .transfer_spline_projection import approved_command, await_guarded_anchor, verify_async
                            candidate,projection=approved_command(operation.spline_schedule,response.trajectory,
                                                                  selected_record(operation.audit))

                            def guarded(guard):
                                duration=time_ns(candidate.joint_trajectory.points[-1])
                                event.update(spline_projection=projection,spline_guard=guard,retimed_duration_ns=duration,
                                             retimed_trajectory_sha256=trajectory_digest(candidate),spline_anchor_wait={})

                                def anchor_ready():
                                    try:
                                        confirm(operation.audit,event,duration)
                                        ready(candidate)
                                    except (ValueError,KeyError,TypeError,AttributeError,OverflowError,BudgetExceeded) as error:
                                        failed(str(error))

                                await_guarded_anchor(self,operation.anchor,event['spline_anchor_wait'],anchor_ready,failed)

                            verify_async(self,candidate,request.path_constraints,current['source_expected'],guarded,failed)
                            return
                        scheduled,proof=command_schedule(response.trajectory,getattr(self,'enable_flat_transfer_time_stretch',False))
                        if proof:event['time_stretch']=proof
                        duration=time_ns(scheduled.joint_trajectory.points[-1])
                        event['retimed_duration_ns']=duration
                        digest=proof.get('command_sha256') or trajectory_digest(scheduled)
                        event['retimed_trajectory_sha256']=digest
                        confirm(operation.audit,event,duration)
                    ready(scheduled)
                except (ValueError,KeyError,TypeError,AttributeError,OverflowError,BudgetExceeded) as error:
                    failed(str(error))
            self.call_place_precheck_service(self.arm_retime_client,request,received,failed,
                timeout_s=7.0,remove_pending_on_failure=True)

        def handle_successful_trajectory(
            self,
            step_name: str,
            pose_key: Optional[str],
            trajectory,
            reason: str,
            next_callback,
            display_start_state: Optional[RobotState] = None,
            replan_callback=None,
            shared_timing_ready=False,
            transfer_watch_ready=None,
            prepared_approval=None,
        ) -> None:
            operation=getattr(self,'arm_action_operation',None)
            if operation is not None and (not operation.finished or operation.record['outcome']!='SUCCESS'):
                self.finish_failed('arm command blocked by pending/failed owned arm action')
                return
            if not self.execute_trajectories or self.visualize_only_execution:
                if display_start_state is not None:
                    self.publish_display_trajectory(display_start_state, trajectory)
                self.record_step(step_name, True, reason)
                self.publish_demo_state(step_name, pose_key, "visualized")
                next_callback()
                return

            if getattr(self,'arm_timing_policy','none')!='none':
                from .shared_arm_timing import trajectory_digest
                session=getattr(self,'payload_contact_session',None)
                if session is None or session.phase is None or session.busy:
                    self.finish_failed('shared arm timing: contact phase unavailable')
                    return
                if prepared_approval is not None:
                    prepared_trajectory,digest,prepared_event=prepared_approval
                    if (prepared_trajectory is not trajectory or transfer_watch_ready is None or not shared_timing_ready
                            or self.arm_timing_approved.get((step_name,session.phase,digest)) is not prepared_event):
                        self.finish_failed('shared arm timing: prepared dispatch identity differs');return
                else:digest=trajectory_digest(trajectory)
                if not shared_timing_ready:
                    self.retime_arm_command(step_name,pose_key,trajectory,reason,next_callback,
                                            display_start_state,replan_callback)
                    return
                approval=self.arm_timing_approved.get((step_name,session.phase,digest))
                if approval is None:
                    self.finish_failed('shared arm timing: command provenance missing')
                    return
                approval['execution_trajectory_sha256']=digest

            if self.controlled_snapshot and not self.controlled_execution_guarded:
                try:
                    if self.controlled_live_message is None or self.controlled_live_received is None:
                        raise ValueError('fresh live target guard message missing before execution')
                    self.controlled_live_guard=live_guard_record(self.controlled_live_message,
                        self.get_clock().now().nanoseconds*1e-9,time.monotonic()-self.controlled_live_received,
                        self.controlled_snapshot)
                    self.controlled_execution_guarded=True
                except (ValueError,TypeError,AttributeError) as error:
                    self.finish_failed('controlled target pre-execution guard: '+str(error))
                    return

            start_check = self.execution_start_check(trajectory)
            self.last_execution_start_check = str(start_check["reason"])
            if not start_check["success"]:
                failure = str(start_check["reason"])
                self.record_step(step_name, False, failure)
                self.finish_failed(f"{step_name}: {failure}")
                return
            if start_check["reason"]:
                self.get_logger().info(str(start_check["reason"]))

            transfer_watch=None
            if getattr(self,'loaded_transfer_watch_policy','none')!='none' and session.phase=='ATTACHED_TRANSFER':
                from .loaded_transfer_watch import admit_for_node,consume_admission
                from .loaded_start_alignment import EXECUTION_POLICY,STEP
                from .carry_prefix_join import STEP as JOIN
                from .calibrated_bridge_probe import STEP as BRIDGE,TAIL
                bridge=step_name in (BRIDGE,TAIL) and getattr(self,'calibrated_bridge_fixture',None) is not None
                screened=bridge or step_name=='ompl_to_pre_place' and (
                    getattr(self,'enable_flat_transfer_duration_screen',False) or getattr(self,'enable_calibrated_suffix',False))
                try:
                    if (step_name==STEP and self.loaded_start_alignment_policy==EXECUTION_POLICY
                            or step_name==JOIN and self.enable_carry_prefix_join
                            or screened and transfer_watch_ready is not None):
                        from .private_loaded_reverse import verify_anchor
                        verify_anchor(self,self.private_loaded_execution.anchor)
                    elif step_name!='ompl_to_pre_place' and not bridge:
                        raise ValueError('unrecognized owned transfer command')
                    if transfer_watch_ready is None:
                        if display_start_state is not None:
                            # Serialize the preview before taking the short-lived dispatch sample.
                            self.publish_display_trajectory(display_start_state,trajectory)
                            display_start_state=None
                        options={};prepared=None
                        if screened:
                            from .private_loaded_reverse import dispatch_anchor_pending
                            options['ready_state']=lambda:dispatch_anchor_pending(self,self.private_loaded_execution.anchor)
                            if getattr(self,'select_projection_reference',False):
                                options.update(require_new_receipts=True,ready_state=lambda after,receipts:
                                    dispatch_anchor_pending(self,self.private_loaded_execution.anchor,after=after,receipts=receipts))
                            prepared=(trajectory,digest,approval)
                        admit_for_node(self,lambda watch:self.handle_successful_trajectory(
                            step_name,pose_key,trajectory,reason,next_callback,display_start_state,replan_callback,
                            shared_timing_ready=True,transfer_watch_ready=watch,prepared_approval=prepared),self.finish_failed,**options)
                        return
                    consume_admission(self,transfer_watch_ready)
                    transfer_watch=transfer_watch_ready
                except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
                    self.finish_failed('loaded transfer watch preflight: '+str(error));return
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = trajectory
            if getattr(self,'enable_held_dispatch',False):
                from .held_dispatch import loaded_phase
                if loaded_phase(step_name) is not None:
                    if (getattr(self,'arm_action_deadline_policy','none')=='none' or transfer_watch is not None
                            or approval.get('outside_final_trajectory_sha256')!=digest):
                        self.finish_failed('held dispatch requires one prepared collision-checked goal')
                        return
                    if display_start_state is not None:
                        self.publish_display_trajectory(display_start_state,trajectory)
                    approval['held_dispatch_prepared_ns']=time.monotonic_ns()
                    from .late_held_diagnostic import capture

                    def send_sealed(command, permit):
                        if command is not trajectory:
                            self.finish_failed('held dispatch preparation changed its command')
                            return
                        def mark_held_commanded():
                            permit.consume(goal)
                            approval['outside_before_dispatch_feedback']=approval['late_held_dispatch']['send']['feedback']
                            approval['controller_commanded']=True
                        self.execute_arm_with_deadline(goal,step_name,pose_key,reason,next_callback,replan_callback,trajectory,
                            before_send=mark_held_commanded,
                            send_context=(self.held_dispatch_inputs.tail_lock
                                          if getattr(self,'independent_held_tail',False) else None))
                        if approval['controller_commanded']:
                            self.get_logger().info(f"Executing {step_name}.")
                            self.publish_demo_state(step_name,pose_key,'executing')

                    try:
                        capture(self,approval,trajectory.joint_trajectory.points[0].positions,self.finish_failed,
                                trajectory=trajectory,ready=send_sealed)
                    except (ValueError,KeyError,TypeError,RuntimeError,AttributeError) as error:
                        self.finish_failed('held dispatch initialization: '+str(error))
                    return
            self.get_logger().info(f"Executing {step_name}.")
            dynamic = getattr(self, 'enable_dynamic_replanning', False) and step_name.startswith('ompl_')
            if not dynamic:
                self.publish_demo_state(step_name, pose_key, "executing")
            if display_start_state is not None:
                self.publish_display_trajectory(display_start_state, trajectory)
            if getattr(self,'arm_action_deadline_policy','none')!='none':
                def mark_commanded():
                    if step_name=='cartesian_pre_grasp_alignment':
                        correction=getattr(self,'pregrasp_correction_dispatch',None)
                        if correction is not None:correction(trajectory,approval)
                    if getattr(self,'arm_timing_policy','none')!='none':approval['controller_commanded']=True
                self.execute_arm_with_deadline(goal,step_name,pose_key,reason,next_callback,replan_callback,trajectory,
                                               transfer_watch=transfer_watch,before_send=mark_commanded)
                return
            future = self.execute_client.send_goal_async(goal)
            if getattr(self,'arm_timing_policy','none')!='none':
                approval['controller_commanded']=True
            future.add_done_callback(
                lambda done_future: self.on_execute_goal_response(
                    done_future,
                    step_name,
                    pose_key,
                    reason,
                    next_callback,
                    replan_callback,
                    trajectory,
                )
            )

        def execute_arm_with_deadline(self,goal,step_name,pose_key,reason,next_callback,replan_callback,trajectory,
                                      transfer_watch=None,before_send=None,send_context=None):
            from .arm_action_deadlines import ArmActionExecution
            if len(self.arm_action_deadline_events)>=128:
                self.finish_failed('owned arm action evidence capacity exceeded');return
            def accepted(handle):
                self.active_execute_goal_handle=handle;self.active_execution_step=step_name
            def succeeded(future):
                self.on_execute_result(future,step_name,pose_key,reason,next_callback,replan_callback,trajectory)
            def failed(message):
                self.record_step(step_name,False,message)
                deferred=self.arm_action_deferred_result;self.arm_action_deferred_result=None
                if deferred is not None:self.publish_result(*deferred)
                else:self.finish_failed(f'{step_name}: {message}')
            motion_probe=None;probe_start=None
            if getattr(self,'arm_motion_cancel_probe',False):
                if self.arm_motion_cancel_probe_used or step_name!='ompl_to_pre_grasp':
                    self.finish_failed('arm motion cancellation probe must be the first arm command');return
                from .arm_stop_feedback import measured_arm_motion
                try:
                    probe_start=shared_hand_feedback(self.latest_joint_state,self.get_clock().now().nanoseconds*1e-9,
                        time.monotonic()-self.latest_joint_state_received_monotonic_s)
                except (ValueError,TypeError,AttributeError) as error:
                    self.finish_failed('arm probe stationary start: '+str(error));return
                self.arm_motion_cancel_probe_used=True
                def motion_probe():
                    return measured_arm_motion(self.latest_joint_state,self.get_clock().now().nanoseconds*1e-9,
                        time.monotonic()-self.latest_joint_state_received_monotonic_s,probe_start['positions'])
            operation=ArmActionExecution(self,self.execute_client,goal,self.execute_trajectory_action_name,step_name,
                accepted,succeeded,failed,Clock(clock_type=ClockType.STEADY_TIME),motion_probe=motion_probe,
                transfer_watch=transfer_watch,before_send=before_send,send_context=send_context)
            self.arm_action_operation=operation
            operation.record['sequence']=len(self.arm_action_deadline_events)+1
            if probe_start is not None:operation.record['probe_start']=probe_start
            self.arm_action_deadline_events.append(operation.record)
            operation.start()

        def on_execute_goal_response(
            self,
            future,
            step_name: str,
            pose_key: Optional[str],
            reason: str,
            next_callback,
            replan_callback,
            trajectory,
        ) -> None:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.record_step(step_name, False, "execution goal rejected")
                self.finish_failed(f"{step_name}: execution goal rejected")
                return
            self.active_execute_goal_handle = goal_handle
            self.active_execution_step = step_name
            result_future = goal_handle.get_result_async()
            execution = None
            if self.enable_dynamic_replanning and step_name.startswith("ompl_"):
                from .dynamic_recovery import DynamicExecution
                execution = DynamicExecution(self, goal_handle, result_future, step_name, trajectory,
                                             replan_callback, self.dynamic_clock)
                self.dynamic_execution = execution
                self.publish_demo_state(step_name, pose_key, "executing")

            def completed(done_future):
                if execution is not None:
                    # The cancel observer owns this exact result future once a hazard is accepted.
                    if not execution.current() or execution.event is not None:
                        return
                try:
                    self.on_execute_result(done_future, step_name, pose_key, reason, next_callback,
                                           replan_callback, trajectory)
                finally:
                    if execution is not None:
                        execution.retire()

            result_future.add_done_callback(completed)

        def on_execute_result(
            self,
            future,
            step_name: str,
            pose_key: Optional[str],
            reason: str,
            next_callback,
            replan_callback,
            trajectory,
        ) -> None:
            if not self.active:
                return
            result_wrapper = future.result()
            error_code = int(result_wrapper.result.error_code.val)
            success = result_wrapper.status == GoalStatus.STATUS_SUCCEEDED and error_code == 1
            self.active_execute_goal_handle = None
            if getattr(self,'arm_timing_policy','none')!='none':
                from .shared_arm_timing import trajectory_digest
                digest=trajectory_digest(trajectory)
                event=next((item for item in reversed(self.arm_timing_events) if item['step']==step_name and
                            item.get('retimed_trajectory_sha256')==digest and item.get('controller_commanded')),None)
                if event is None:
                    self.finish_failed('shared arm timing: executed result has no timing provenance')
                    return
                event.update(action_status=int(result_wrapper.status),error_code=error_code,executed=success)
            self.active_execution_step = None
            if (getattr(self, 'payload_recovery_policy', 'none') != 'none'
                    and step_name in ('cartesian_grasp_probe', 'cartesian_grasp_recovery_retreat',
                                      'cartesian_grasp_recovery_reapproach')):
                metrics = next((deepcopy(entry) for entry in reversed(self.cartesian_trajectory_metrics)
                                if entry['step'] == step_name), None)
                self.payload_recovery_motion_results.append(dict(step=step_name, step_index=len(self.steps),
                    action_status=int(result_wrapper.status), error_code=error_code,
                    completed_monotonic_s=time.monotonic(), trajectory_metrics=metrics,
                    contact_phase=self.payload_contact_session.phase))
            if not success:
                failure = f"execution_status={result_wrapper.status}, moveit_error_code={error_code}"
                if getattr(self, "enable_dynamic_replanning", False):
                    # Explicit dynamic cancellations are consumed by the owned observer.
                    # An unrelated abort must not become endpoint success or trigger retries.
                    self.record_step(step_name, False, failure)
                    self.finish_failed(f"{step_name}: {failure}")
                    return
                if (getattr(self, 'payload_recovery_policy', 'none') != 'none'
                        and step_name in ('cartesian_grasp_probe', 'cartesian_grasp_recovery_retreat',
                                          'cartesian_grasp_recovery_reapproach')):
                    self.record_step(step_name, False, failure)
                    self.finish_failed(f'{step_name}: strict shared recovery controller result: {failure}')
                    return
                if self.should_replan_cartesian_execution(
                    step_name,
                    error_code,
                    replan_callback,
                ):
                    attempt = self.cartesian_execution_replan_counts.get(
                        step_name,
                        0,
                    ) + 1
                    self.cartesian_execution_replan_counts[step_name] = attempt
                    self.current_start_state = None
                    retry_reason = (
                        f"{failure}, measured-state residual replan="
                        f"{attempt}/{self.cartesian_execution_replan_max_retries}"
                    )
                    self.record_step(
                        f"{step_name}_execution_replan",
                        False,
                        retry_reason,
                    )
                    self.get_logger().warn(
                        f"{step_name} missed the controller endpoint tolerance; "
                        "replanning the collision-checked residual motion from "
                        "measured joints."
                    )
                    self.schedule_cartesian_execution_replan(replan_callback)
                    return
                endpoint_outcome = self.arm_endpoint_outcome_after_failure(
                    step_name,
                    error_code,
                    trajectory,
                )
                if endpoint_outcome is not None:
                    self.record_step(step_name, True, endpoint_outcome)
                    self.publish_demo_state(
                        step_name,
                        pose_key,
                        "measured_endpoint",
                    )
                    next_callback()
                    return
                if self.should_replan_payload_transfer_execution(
                    step_name,
                    pose_key,
                    replan_callback,
                ):
                    self.payload_transfer_execution_replan_count += 1
                    self.current_start_state = None
                    retry_reason = (
                        f"{failure}, measured-state replan="
                        f"{self.payload_transfer_execution_replan_count}/"
                        f"{self.payload_transfer_execution_replan_max_retries}"
                    )
                    self.record_step(
                        f"{step_name}_execution_replan",
                        False,
                        retry_reason,
                    )
                    self.get_logger().warn(
                        f"{step_name} stopped before the pre-place waypoint; "
                        "the payload is still secure, so the remaining transfer "
                        "will be replanned from measured joints."
                    )
                    self.schedule_payload_transfer_execution_replan(
                        replan_callback
                    )
                    return
                if not self.active:
                    return
                payload_endpoint_outcome = (
                    self.payload_endpoint_outcome_after_failure(
                        step_name,
                        pose_key,
                        error_code,
                        trajectory,
                    )
                )
                if not self.active:
                    return
                if payload_endpoint_outcome is not None:
                    self.record_step(
                        step_name,
                        True,
                        payload_endpoint_outcome,
                    )
                    self.publish_demo_state(
                        step_name,
                        pose_key,
                        "measured_payload_endpoint",
                    )
                    next_callback()
                    return
                if self.try_pre_place_transfer_ompl_fallback(
                    step_name,
                    pose_key,
                ):
                    return
                if not self.active:
                    return
                if self.last_execution_start_check:
                    failure = f"{failure}, {self.last_execution_start_check}"
                self.record_step(step_name, False, failure)
                self.finish_failed(f"{step_name}: {failure}")
                return
            suffix = "executed"
            if reason:
                suffix = f"{reason}, executed"
            self.record_step(step_name, True, suffix)
            self.publish_demo_state(step_name, pose_key, "executed")
            next_callback()

        def arm_endpoint_outcome_after_failure(
            self,
            step_name: str,
            error_code: int,
            trajectory,
        ) -> Optional[str]:
            if (
                step_name
                not in {
                    "cartesian_approach",
                    "cartesian_grasp_recovery_reapproach",
                }
                or error_code != -4
            ):
                return None
            joint_trajectory = trajectory.joint_trajectory
            if not joint_trajectory.points or self.latest_joint_state is None:
                return None
            names = list(joint_trajectory.joint_names)
            target_positions = [
                float(value)
                for value in joint_trajectory.points[-1].positions
            ]
            current_by_name = dict(
                zip(
                    self.latest_joint_state.name,
                    self.latest_joint_state.position,
                )
            )
            if any(name not in current_by_name for name in names):
                return None
            return measured_arm_endpoint_outcome(
                names,
                target_positions,
                [float(current_by_name[name]) for name in names],
                self.arm_execution_endpoint_acceptance_tolerance_rad,
                self.grasp_candidate_prevalidation_min_joint_limit_margin,
            )

        def should_replan_cartesian_execution(
            self,
            step_name: str,
            error_code: int,
            replan_callback,
        ) -> bool:
            return (
                step_name
                in {
                    "cartesian_pre_grasp_alignment",
                    "cartesian_approach",
                    "cartesian_grasp_recovery_reapproach",
                }
                and error_code == -4
                and replan_callback is not None
                and self.cartesian_execution_replan_counts.get(step_name, 0)
                < self.cartesian_execution_replan_max_retries
            )

        def schedule_cartesian_execution_replan(self, replan_callback) -> None:
            if self.cartesian_execution_replan_settle_s <= 0.0:
                replan_callback()
                return
            if self.cartesian_execution_replan_timer is not None:
                self.cartesian_execution_replan_timer.cancel()

            def invoke() -> None:
                if self.cartesian_execution_replan_timer is not None:
                    self.cartesian_execution_replan_timer.cancel()
                    self.cartesian_execution_replan_timer = None
                if self.active:
                    replan_callback()

            self.cartesian_execution_replan_timer = self.create_timer(
                self.cartesian_execution_replan_settle_s,
                invoke,
            )

        def should_replan_payload_transfer_execution(
            self,
            step_name: str,
            pose_key: Optional[str],
            replan_callback,
        ) -> bool:
            if (
                (
                    step_name not in {
                        "ompl_to_pre_place",
                        "cartesian_to_pre_place",
                    }
                    and not step_name.startswith(
                        "cartesian_pre_place_transfer_stage_"
                    )
                    and not step_name.startswith(
                        "cartesian_place_descent_stage_"
                    )
                )
                or replan_callback is None
                or self.payload_transfer_execution_replan_count
                >= self.payload_transfer_execution_replan_max_retries
            ):
                return False
            if self.enable_tactile_grasp_supervision:
                tactile_success, tactile_reason = self.tactile_contact_status()
                self.record_step(
                    "payload_transfer_replan_tactile_check",
                    tactile_success,
                    tactile_reason,
                )
                if not tactile_success:
                    return False
            hand_pose_key = pose_key or "pre_place_pose"
            tolerance_m = self.payload_transfer_tolerance_m
            if step_name.startswith("cartesian_place_descent_stage_"):
                tolerance_m = self.place_descent_stage_payload_tolerance_m
            return self.verify_payload_after_transfer(
                hand_pose_key,
                tolerance_m=tolerance_m,
                step_name="payload_transfer_replan_rigid_check",
                object_in_hand_pose_override=(
                    self.place_descent_object_in_hand_pose
                    if step_name.startswith("cartesian_place_descent_stage_")
                    else None
                ),
            )

        def payload_endpoint_outcome_after_failure(
            self,
            step_name: str,
            pose_key: Optional[str],
            error_code: int,
            trajectory,
        ) -> Optional[str]:
            if (
                not step_name.startswith("cartesian_place_descent_stage_")
                or pose_key is None
                or error_code != -4
                or self.latest_joint_state is None
                or not self.enable_tactile_grasp_supervision
                or not self.enable_physical_grasp_verification
            ):
                return None
            joint_trajectory = trajectory.joint_trajectory
            if not joint_trajectory.points:
                return None
            names = list(joint_trajectory.joint_names)
            current_by_name = dict(
                zip(
                    self.latest_joint_state.name,
                    self.latest_joint_state.position,
                )
            )
            if any(name not in current_by_name for name in names):
                return None
            current_margin = normalized_joint_limit_margin(
                names,
                [float(current_by_name[name]) for name in names],
            )
            hand_pose = (
                self.candidate.get(pose_key)
                if self.candidate is not None
                else None
            )
            if not isinstance(hand_pose, dict):
                return None
            frame_id = str(hand_pose["frame_id"])
            try:
                transform = self.tf_buffer.lookup_transform(
                    frame_id,
                    self.end_effector_link,
                    Time(),
                )
            except TransformException as exc:
                self.get_logger().warn(
                    f"Payload endpoint hand transform unavailable: {exc}"
                )
                return None
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            target_position = hand_pose["position"]
            target_orientation = hand_pose["orientation"]
            position_error = translation_distance(
                (
                    float(translation.x) - float(target_position["x"]),
                    float(translation.y) - float(target_position["y"]),
                    float(translation.z) - float(target_position["z"]),
                )
            )
            orientation_error = quaternion_angular_distance(
                (
                    float(rotation.x),
                    float(rotation.y),
                    float(rotation.z),
                    float(rotation.w),
                ),
                (
                    float(target_orientation["x"]),
                    float(target_orientation["y"]),
                    float(target_orientation["z"]),
                    float(target_orientation["w"]),
                ),
            )
            task_space_success = (
                position_error <= self.place_descent_stage_payload_tolerance_m
                and orientation_error
                <= self.place_descent_endpoint_orientation_tolerance_rad
                and current_margin
                >= self.grasp_candidate_prevalidation_min_joint_limit_margin
            )
            task_space_reason = (
                f"position_error={position_error:.4f}m, position_tolerance="
                f"{self.place_descent_stage_payload_tolerance_m:.4f}m, "
                f"orientation_error={orientation_error:.4f}rad, "
                "orientation_tolerance="
                f"{self.place_descent_endpoint_orientation_tolerance_rad:.4f}rad, "
                f"joint_limit_margin={current_margin:.4f}"
            )
            self.record_step(
                "payload_endpoint_task_space_check",
                task_space_success,
                task_space_reason,
            )
            if not task_space_success:
                return None
            if self.enable_tactile_grasp_supervision:
                tactile_success, tactile_reason = self.tactile_contact_status()
                self.record_step(
                    "payload_endpoint_tactile_check",
                    tactile_success,
                    tactile_reason,
                )
                if not tactile_success:
                    return None
            if not self.verify_payload_after_transfer(
                pose_key,
                tolerance_m=self.place_descent_stage_payload_tolerance_m,
                step_name="payload_endpoint_rigid_check",
                object_in_hand_pose_override=(
                    self.place_descent_object_in_hand_pose
                ),
            ):
                return None
            return (
                "measured_task_space_endpoint_after_control_failed, "
                + task_space_reason
                + ", tactile_and_rigid_payload_checks_passed"
            )

        def try_pre_place_transfer_ompl_fallback(
            self,
            step_name: str,
            pose_key: Optional[str],
            *, planning_failure: Optional[str] = None,
        ) -> bool:
            if (
                not step_name.startswith(
                    "cartesian_pre_place_transfer_stage_"
                )
                or self.pre_place_transfer_ompl_fallback_used
                or pose_key is None
            ):
                return False
            if self.enable_tactile_grasp_supervision:
                tactile_success, tactile_reason = self.tactile_contact_status()
                self.record_step(
                    "pre_place_transfer_fallback_tactile_check",
                    tactile_success,
                    tactile_reason,
                )
                if not tactile_success:
                    return False
            if not self.verify_payload_after_transfer(
                pose_key,
                tolerance_m=self.payload_transfer_tolerance_m,
                step_name="pre_place_transfer_fallback_rigid_check",
            ):
                return False
            self.pre_place_transfer_ompl_fallback_used = True
            self.pre_place_candidate_attempt_count = 0
            self.payload_transfer_execution_replan_count = 0
            self.current_start_state = None
            self.record_step(
                "pre_place_transfer_ompl_fallback",
                False,
                (
                    (f"{step_name} Cartesian candidate rejected: {planning_failure}; " if planning_failure is not None
                     else f"{step_name} exhausted supervised Cartesian execution replans; ")
                    + "switching once to measured-state OMPL"
                ),
            )
            self.schedule_payload_transfer_execution_replan(
                self.plan_pre_place_candidate
            )
            return True

        def schedule_payload_transfer_execution_replan(
            self,
            replan_callback,
        ) -> None:
            if self.payload_transfer_execution_replan_settle_s <= 0.0:
                replan_callback()
                return
            if self.payload_transfer_execution_replan_timer is not None:
                self.payload_transfer_execution_replan_timer.cancel()

            def invoke() -> None:
                if self.payload_transfer_execution_replan_timer is not None:
                    self.payload_transfer_execution_replan_timer.cancel()
                    self.payload_transfer_execution_replan_timer = None
                if self.active:
                    replan_callback()

            self.payload_transfer_execution_replan_timer = self.create_timer(
                self.payload_transfer_execution_replan_settle_s,
                invoke,
            )


        def publish_demo_state(self, step_name: str, pose_key: Optional[str], mode: str) -> None:
            payload = dict(step=step_name, pose_key=pose_key, mode=mode)
            execution = getattr(self, "dynamic_execution", None)
            if execution is not None and execution.step == step_name:
                payload["execution"] = execution.binding
            self.demo_state_publisher.publish(String(data=json.dumps(payload)))

        def publish_active_candidate(self) -> None:
            if self.candidate is None:
                return
            message = String()
            message.data = json.dumps(self.candidate)
            self.active_candidate_publisher.publish(message)

        def record_step(self, step_name: str, success: bool, reason: str) -> None:
            self.steps.append({"step": step_name, "success": success, "reason": reason})

        def publish_result(self, final_state: str, reason: str) -> None:
            from .payload_settling import contract as payload_settling_contract
            from .grasp_selection_bias import FIRST_COMPLETE, FIXED_YAWS
            self.active = False
            execution = getattr(self, "dynamic_execution", None)
            if execution is not None:
                execution.retire()
            operation=getattr(self,'arm_action_operation',None)
            if operation is not None and not operation.finished:
                if self.arm_action_deferred_result is None:
                    self.arm_action_deferred_result=('FAILED',reason or 'task ended with an unresolved owned arm action')
                operation.abandon('task stopped: '+str(reason))
                return
            recovery = getattr(self, 'payload_recovery_observation', None)
            if recovery is not None:
                recovery.stop()
            pending_hand = getattr(self, 'shared_hand_cancel_pending', None)
            if pending_hand is not None:
                pending_hand()
                self.shared_hand_cancel_pending = None
            if getattr(self, 'shared_hand_cancel_inflight', 0):
                if getattr(self, 'shared_hand_deferred_result', None) is None:
                    self.shared_hand_deferred_result = (final_state, reason)
                return
            effort_runtime=getattr(self,'hand_effort_runtime',None)
            if final_state in ('SUCCESS','FAILED') and effort_runtime is not None and not effort_runtime.finished:
                effort_runtime.finalize(final_state,reason,self.publish_result)
                return
            budget=getattr(self,'computation_budget',None)
            plan_transport=getattr(self,'first_budgeted_plan_transport',None)
            if budget is not None and final_state in ('SUCCESS','FAILED'):
                from .computation_budget import BudgetExceeded
                try:budget.finish(final_state=='SUCCESS')
                except BudgetExceeded as error:
                    final_state='FAILED';reason=str(error);budget.finish(False)
                if self.computation_budget_timer is not None:
                    self.computation_budget_timer.cancel();self.destroy_timer(self.computation_budget_timer)
                    self.computation_budget_timer=None
                if self.computation_budget_fault_timer is not None:
                    self.computation_budget_fault_timer.cancel();self.destroy_timer(self.computation_budget_fault_timer)
                    self.computation_budget_fault_timer=None
            schedule = getattr(self, 'reverse_approach_schedule', None)
            scene_trace = getattr(self, "planning_scene_readiness_trace", None)
            output = String()
            output.data = json.dumps(
                {
                    "final_state": final_state,
                    "planning_pipeline_id": self.planning_pipeline_id,
                    "planner_id": self.planner_id,
                    "planner_ids": self.planner_ids,
                    "grasp_candidate_policy": getattr(self, "grasp_candidate_policy", "legacy"),
                    'task_geometry_policy': getattr(self, 'task_geometry_policy', 'legacy'),
                    'controlled_target_snapshot': getattr(self,'controlled_snapshot',None),
                    'controlled_live_guard': getattr(self,'controlled_live_guard',None),
                    'controlled_execution_guarded': getattr(self,'controlled_execution_guarded',False),
                    'start_scene_admission_policy': getattr(self,'start_scene_admission_policy','none'),
                    'grasp_selection_policy':getattr(self,'grasp_selection_policy','none'),
                    'grasp_selection_audit':getattr(self,'grasp_selection_audit',None),
                    'first_complete_suffix_stop':getattr(self,'first_complete_suffix_stop',None),
                    'arm_timing_policy':getattr(self,'arm_timing_policy','none'),
                    'loaded_transfer_watch_policy':getattr(self,'loaded_transfer_watch_policy','none'),
                    'loaded_start_alignment_policy':getattr(self,'loaded_start_alignment_policy','none'),
                    'loaded_hold_probe_policy':getattr(self,'loaded_hold_probe_policy','none'),
                    'carry_prefix_fixture_sha256':getattr(self,'carry_prefix_fixture_sha256',''),
                    'carry_prefix_lift_branch_policy':getattr(self,'carry_prefix_lift_branch_policy','none'),
                    'enable_carry_prefix_join':getattr(self,'enable_carry_prefix_join',False),
                    'carry_prefix_execution_role':getattr(self,'carry_prefix_execution_role','none'),
                    'loaded_transfer_pose_clock':getattr(self,'loaded_transfer_pose_clock','receipt'),
                    'finger_contact_profile':getattr(self,'finger_contact_profile','stock'),
                    **({'stop_pad_urdf_sha256':self.stop_pad_urdf_sha256} if getattr(self,'stop_pad_urdf_sha256','') else {}),
                    'enable_flat_transfer_duration_screen':getattr(self,'enable_flat_transfer_duration_screen',False),
                    'enable_flat_transfer_time_stretch':getattr(self,'enable_flat_transfer_time_stretch',False),
                    'enable_flat_transfer_spline_projection':getattr(self,'enable_flat_transfer_spline_projection',False),
                    'enable_projection_replan':getattr(self,'enable_projection_replan',False),
                    'enable_acceleration_repair':getattr(self,'enable_acceleration_repair',False),
                    'enable_first_pass_reference':getattr(self,'enable_first_pass_reference',False),
                    'select_projection_reference':getattr(self,'select_projection_reference',False),
                    'loaded_transfer_post_start_receipts_required':getattr(self,'select_projection_reference',False),
                    'transfer_geometric_hint_sha256':getattr(self,'transfer_geometric_hint_sha256',''),
                    'enable_geometric_hint_lift_screen':getattr(self,'enable_geometric_hint_lift_screen',False),
                    'fixed_grasp_planning_candidate_id':getattr(self,'fixed_grasp_planning_candidate_id',None),
                    'enable_velocity_limited_descent':getattr(self,'enable_velocity_limited_descent',False),
                    'enable_continuous_loaded_descent':getattr(self,'enable_continuous_loaded_descent',False),
                    'enable_tilted_grasp_standoff':getattr(self,'enable_tilted_grasp_standoff',False),
                    'center_pad_case':getattr(self,'center_pad_case','none'),
                    'stopped_prefix_sha256':getattr(self,'stopped_prefix_sha256',None),
                    'stopped_prefix_seeded':getattr(self,'stopped_prefix_seeded',False),
                    'stopped_prefix_tight_connection':getattr(self,'stopped_prefix_tight_connection',False),
                    'center_pad_rank_basis':'paired_unshifted_scores_v1' if getattr(self,'center_pad_case','none')!='none' else 'candidate_geometry',
                    'enable_neutral_pre_place':getattr(self,'enable_neutral_pre_place',False),
                    'enable_lazy_pregrasp':getattr(self,'enable_lazy_pregrasp',False),
                    'enable_calibrated_suffix':getattr(self,'enable_calibrated_suffix',False),
                    'enable_low_attitude_transfer':getattr(self,'enable_low_attitude_transfer',False),
                    'enable_reachable_pre_place':getattr(self,'enable_reachable_pre_place',False),
                    'enable_release_first_pre_place':getattr(self,'enable_release_first_pre_place',False),
                    'calibrated_suffix_audit':getattr(self,'calibrated_suffix_audit',None),
                    'enable_transfer_duration_guard':getattr(self,'enable_transfer_duration_guard',False),
                    'continuous_descent_horizon':3 if getattr(self,'enable_continuous_loaded_descent',False) else 1,
                    'velocity_limited_descent_calls':getattr(self,'velocity_limited_descent_calls',[]),
                    'duration_retry_yield_enabled':getattr(self,'enable_flat_transfer_duration_screen',False),
                    'loaded_transfer_pose_world_binding':getattr(self,'loaded_transfer_pose_world_binding',None),
                    'loaded_transfer_pose_transport':(self.loaded_transfer_pose_receipts.transport_readback()
                        if getattr(self,'loaded_transfer_pose_clock','receipt')=='acquisition' else None),
                    'loaded_transfer_watch_admission_policy':(
                        'bounded_receipt_alignment_v1' if getattr(self,'loaded_transfer_watch_policy','none')!='none' else 'none'),
                    'loaded_transfer_preflight_events':getattr(self,'loaded_transfer_preflight_events',[]),
                    'arm_timing_events':getattr(self,'arm_timing_events',[]),
                    'stationary_alignment_events':getattr(self,'stationary_alignment_events',[]),
                    'computation_budget_policy':getattr(self,'computation_budget_policy','none'),
                    'numeric_limits_policy':getattr(self,'numeric_limits_policy','none'),
                    'payload_settling_policy':getattr(self,'payload_settling_policy','none'),
                    'payload_settling_events':getattr(self,'payload_settling_events',[]),
                    'payload_settling_contract':payload_settling_contract(self.payload_settling_policy)
                        if getattr(self,'payload_settling_policy','none')!='none' else None,
                    'arm_action_deadline_policy':getattr(self,'arm_action_deadline_policy','none'),
                    'command_clearance_policy':getattr(self,'command_clearance_policy','none'),
                    'arm_motion_cancel_probe':getattr(self,'arm_motion_cancel_probe',False),
                    'arm_motion_cancel_probe_contract':ARM_MOTION_PROBE_SPEC
                        if getattr(self,'arm_motion_cancel_probe',False) else None,
                    'arm_action_deadline_contract':ARM_DEADLINE_SPEC
                        if getattr(self,'arm_action_deadline_policy','none')!='none' else None,
                    'arm_action_deadline_events':getattr(self,'arm_action_deadline_events',[]),
                    'numeric_limits_contract':NUMERIC_LIMITS_SPEC
                        if getattr(self,'numeric_limits_policy','none')!='none' else None,
                    'numeric_planning_calls':getattr(self,'numeric_planning_calls',[]),
                    **({'first_budgeted_plan_transport':plan_transport.snapshot(
                        int(budget.events[-1]['monotonic_s']*1e9) if budget is not None and budget.terminal else None)}
                        if plan_transport is not None else {}),
                    'pregrasp_probe_policy':getattr(self,'pregrasp_probe_policy','none'),
                    'effective_recovery_attempt_limit':getattr(self,'effective_recovery_attempt_limit',None),
                    'planning_attempts':self.planning_attempts,
                    'allowed_planning_time':self.allowed_planning_time,
                    'move_action_name':self.move_action_name,
                    'computation_budget_fault_profile':getattr(self,'computation_budget_fault_profile','none'),
                    'computation_budget':budget.snapshot() if budget is not None else None,
                    'start_scene_admission': getattr(self,'start_scene_admission',None),
                    'endpoint_fk_agreement': getattr(self,'endpoint_fk_agreement',None),
                    'outside_branch_proposals':getattr(self,'outside_branch_proposals',False),
                    'outside_branch_receipt':getattr(self,'outside_branch_receipt',None),
                    'model_palm_clearance':getattr(self,'model_palm_clearance',False),
                    'online_outside_connection':getattr(self,'online_outside_connection',False),
                    'outside_shape_timing':getattr(self,'outside_shape_timing',False),
                    'outside_release_midpoints':getattr(self,'outside_release_midpoints',False),
                    'stock_pitch_compensation':getattr(self,'stock_pitch_compensation',False),
                    'settled_transfer_handoff':getattr(self,'settled_transfer_handoff',False),
                    'require_scene_handoff':getattr(self,'require_scene_handoff',False),
                    'bound_transfer_derivatives':getattr(self,'bound_transfer_derivatives',False),
                    **(dict(outside_transfer_reservation=self.outside_transfer_reservation)
                       if getattr(self,'outside_transfer_reservation',None) else {}),
                    'use_scene_origin':getattr(self,'use_scene_origin',False),
                    'enable_held_dispatch':getattr(self,'enable_held_dispatch',False),
                    'compact_held_read':getattr(self,'compact_held_read',False),
                    'batched_held_tail':getattr(self,'batched_held_tail',False),
                    **(dict(held_tail_receiver_policy=self.held_tail_receiver_policy)
                       if getattr(self,'held_tail_receiver_policy',None) is not None else {}),
                    'slow_checked_carry':getattr(self,'slow_checked_carry',False),
                    'fixed_lift_time_profile':getattr(self,'fixed_lift_time_profile','off'),
                    **(dict(fixed_pad_diagnostic=True,fixed_pad_scene=self.fixed_pad_scene)
                        if getattr(self,'fixed_pad_diagnostic',False) else {}),
                    'held_gc_boundary':getattr(self,'held_gc_boundary',False),
                    'fresh_handoff_entry':getattr(self,'fresh_handoff_entry',False),
                    'scene_authority_graph':getattr(self,'scene_authority_graph',None),
                    **(dict(initial_scene_graph_reobservation=self.initial_scene_graph_reobservation)
                        if getattr(self,'initial_scene_graph_reobservation',None) is not None else {}),
                    'outside_handoffs':getattr(self,'outside_handoffs',[]),
                    'outside_live_events':getattr(self,'outside_live_events',[]),
                    'outside_upright_checks':getattr(self,'outside_upright_checks',[]),
                    'controlled_input_is_fresh_detection': False if getattr(self,'controlled_snapshot',None) else None,
                    'shared_nominal_geometry_contract': (NOMINAL_GEOMETRY_SPEC
                        if getattr(self, 'task_geometry_policy', 'legacy') == NOMINAL_GEOMETRY_POLICY else None),
                    "shared_grasp_contract": getattr(self, "shared_grasp_contract", None),
                    "selected_grasp_candidate_id": (
                        self.candidate.get("candidate_id") if self.candidate and (
                            getattr(self,'grasp_selection_policy','none') not in (*FIXED_YAWS,FIRST_COMPLETE)
                            or (self.grasp_selection_audit or {}).get('selected_candidate_id')
                        ) else None
                    ),
                    "planning_group": self.group_name,
                    "end_effector_link": self.end_effector_link,
                    "position_tolerance": self.position_tolerance,
                    "use_fixed_home_start": self.use_fixed_home_start,
                    "validate_plan_only_gripper": self.validate_plan_only_gripper,
                    "plan_only_initial_finger_position": self.plan_only_initial_finger_position,
                    "virtual_gripper_checks": self.virtual_gripper_checks,
                    "virtual_final_joint_state": (
                        {
                            "joint_names": list(self.current_start_state.joint_state.name),
                            "positions": list(self.current_start_state.joint_state.position),
                        }
                        if (not self.execute_trajectories or self.visualize_only_execution)
                        and self.current_start_state is not None else None
                    ),
                    "pre_grasp_orientation_tolerance": self.pre_grasp_orientation_tolerance,
                    "grasp_pitch_offset_deg": float(self.get_parameter("grasp_pitch_offset_deg").value),
                    "enable_place_endpoint_precheck": bool(self.get_parameter("enable_place_endpoint_precheck").value),
                    "enable_loaded_path_precheck": bool(self.get_parameter("enable_loaded_path_precheck").value),
                    "rejected_execution_descent_diagnostics": getattr(
                        self, "rejected_execution_descent_diagnostics", []),
                    "recovery_orientation_tolerance": (
                        self.recovery_orientation_tolerance
                    ),
                    "recovery_orientation_tolerance_step": (
                        self.recovery_orientation_tolerance_step
                    ),
                    "equivalent_grasp_yaw_offsets_deg": (
                        self.equivalent_grasp_yaw_offsets_deg
                    ),
                    "rotate_equivalent_grasp_approach": (
                        self.rotate_equivalent_grasp_approach
                    ),
                    "enable_grasp_candidate_prevalidation": (
                        self.enable_grasp_candidate_prevalidation
                    ),
                    "prevalidation_only": (
                        self.stop_after_grasp_candidate_prevalidation
                    ),
                    "physical_execution_verified": False,
                    "grasp_candidate_prevalidation_min_fraction": (
                        self.grasp_candidate_prevalidation_min_fraction
                    ),
                    "grasp_candidate_prevalidation_min_joint_limit_margin": (
                        self.grasp_candidate_prevalidation_min_joint_limit_margin
                    ),
                    "grasp_candidate_min_obstacle_clearance_m": (
                        self.grasp_candidate_min_obstacle_clearance_m
                    ),
                    "grasp_candidate_clearance_excluded_world_objects": list(
                        self.grasp_candidate_clearance_excluded_world_objects
                    ),
                    "grasp_candidate_prevalidation_scene_settle_s": (
                        self.grasp_candidate_prevalidation_scene_settle_s
                    ),
                    "defer_grasp_candidate_prevalidation_until_dynamic_replan": (
                        self.defer_grasp_candidate_prevalidation_until_dynamic_replan
                    ),
                    "grasp_candidate_prevalidation_results": (
                        [
                            grasp_candidate_report(result)
                            for result in self.grasp_candidate_prevalidation_results
                        ]
                    ),
                    **(dict(qualified_python_success_path=dict(
                           policy=self.qualified_python_success_path, schedule=schedule.report() if schedule else None),
                           candidate_clearance_source_receipts=self.candidate_clearance_source_receipts)
                       if getattr(self, 'qualified_python_success_path', None) is not None
                       else dict(reverse_approach_scheduling_diagnostic=schedule.report() if schedule else None)
                       if getattr(self, 'reverse_approach_schedule_enabled', False)
                       else {}),
                    "grasp_candidate_prevalidation_round": (
                        self.grasp_candidate_prevalidation_round
                    ),
                    "grasp_candidate_prevalidation_max_rounds": (
                        self.grasp_candidate_prevalidation_max_rounds
                    ),
                    "grasp_candidate_prevalidation_samples_per_yaw": (
                        self.grasp_candidate_prevalidation_samples_per_yaw
                    ),
                    "grasp_candidate_prevalidation_history": (
                        [
                            grasp_candidate_report(result)
                            for result in self.grasp_candidate_prevalidation_history
                        ]
                    ),
                    "equivalent_grasp_attempt_count": (
                        self.equivalent_grasp_attempt_count
                    ),
                    "active_grasp_yaw_offset_deg": (
                        self.active_grasp_yaw_offset_deg
                    ),
                    "selected_grasp_candidate_metrics": (
                        self.selected_grasp_candidate_metrics or {}
                    ),
                    "cartesian_min_fraction": self.cartesian_min_fraction,
                    'cartesian_max_step': self.cartesian_max_step,
                    "cartesian_retry_max_step": self.cartesian_retry_max_step,
                    "cartesian_timing_retry_max_steps": (
                        self.cartesian_timing_retry_max_steps
                    ),
                    "cartesian_timing_retry_counts": (
                        self.cartesian_timing_retry_counts
                    ),
                    "cartesian_trajectory_metrics": (
                        self.cartesian_trajectory_metrics
                    ),
                    "cpp_trajectory_metrics_history": (
                        self.cpp_trajectory_metrics_history
                    ),
                    "cpp_trajectory_metrics_summary": (
                        summarize_cpp_trajectory_metrics(
                            self.cpp_trajectory_metrics_history
                        )
                    ),
                    "cartesian_start_state_replan_max_retries": (
                        self.cartesian_start_state_replan_max_retries
                    ),
                    "cartesian_start_state_replan_counts": (
                        self.cartesian_start_state_replan_counts
                    ),
                    "cartesian_execution_replan_max_retries": (
                        self.cartesian_execution_replan_max_retries
                    ),
                    "cartesian_execution_replan_counts": (
                        self.cartesian_execution_replan_counts
                    ),
                    "arm_execution_endpoint_acceptance_tolerance_rad": (
                        self.arm_execution_endpoint_acceptance_tolerance_rad
                    ),
                    "cartesian_avoid_collisions": self.cartesian_avoid_collisions,
                    "diagnose_direct_path_to_pre_grasp": (
                        self.diagnose_direct_path_to_pre_grasp
                    ),
                    "require_direct_path_blocked": self.require_direct_path_blocked,
                    "direct_path_blocked_fraction_threshold": (
                        self.direct_path_blocked_fraction_threshold
                    ),
                    "direct_path_fraction": self.direct_path_fraction,
                    "direct_path_unchecked_fraction": (
                        self.direct_path_unchecked_fraction
                    ),
                    "direct_path_blocked": self.direct_path_blocked,
                    "use_ompl_for_place": self.use_ompl_for_place,
                    "direct_place_diagnostic": getattr(self, 'direct_place_diagnostic', False),
                    "use_cartesian_pre_place_transfer": (
                        self.use_cartesian_pre_place_transfer
                    ),
                    "pre_place_transfer_stage_count": (
                        self.pre_place_transfer_stage_count
                    ),
                    "pre_place_transfer_ompl_fallback_used": (
                        self.pre_place_transfer_ompl_fallback_used
                    ),
                    "ompl_velocity_scaling_factor": (
                        self.ompl_velocity_scaling_factor
                    ),
                    "ompl_invalid_plan_retries": self.ompl_invalid_plan_retries,
                    "ompl_invalid_plan_retry_counts": (
                        self.ompl_invalid_plan_retry_counts
                    ),
                    "recovery_ompl_retries": self.recovery_ompl_retries,
                    "recovery_planner_id": self.recovery_planner_id,
                    "recovery_ompl_retry_counts": (
                        self.recovery_ompl_retry_counts
                    ),
                    "ompl_metrics": self.ompl_metrics,
                    "ompl_planning_time_s": sum(
                        float(metric["planning_time_s"])
                        for metric in self.ompl_metrics
                    ),
                    "ompl_joint_path_length_rad": sum(
                        float(metric["joint_path_length_rad"])
                        for metric in self.ompl_metrics
                    ),
                    "cartesian_velocity_scaling_factor": (
                        self.cartesian_velocity_scaling_factor
                    ),
                    "cartesian_acceleration_scaling_factor": (
                        self.cartesian_acceleration_scaling_factor
                    ),
                    "contact_approach_velocity_scaling_factor": (
                        self.contact_approach_velocity_scaling_factor
                    ),
                    "contact_approach_acceleration_scaling_factor": (
                        self.contact_approach_acceleration_scaling_factor
                    ),
                    "enable_cartesian_approach_recovery": self.enable_cartesian_approach_recovery,
                    "approach_recovery_ratio": self.approach_recovery_ratio,
                    "approach_recovery_ratios": self.approach_recovery_ratios,
                    "approach_recovery_attempt_count": (
                        self.approach_recovery_attempt_count
                    ),
                    "enable_pre_grasp_alignment_recovery": (
                        self.enable_pre_grasp_alignment_recovery
                    ),
                    "pre_grasp_alignment_staging_height": (
                        self.pre_grasp_alignment_staging_height
                    ),
                    "pre_grasp_alignment_recovery_min_fraction": (
                        self.pre_grasp_alignment_recovery_min_fraction
                    ),
                    "pre_grasp_alignment_prefix_min_fraction": (
                        self.pre_grasp_alignment_prefix_min_fraction
                    ),
                    "pre_grasp_alignment_prefix_attempt_count": (
                        self.pre_grasp_alignment_prefix_attempt_count
                    ),
                    "contact_prefix_min_fraction": (
                        self.contact_prefix_min_fraction
                    ),
                    "contact_prefix_max_attempts": (
                        self.contact_prefix_max_attempts
                    ),
                    "contact_prefix_attempt_counts": (
                        self.contact_prefix_attempt_counts
                    ),
                    "execute_trajectories": self.execute_trajectories,
                    "visualize_only_execution": self.visualize_only_execution,
                    "ompl_execution_backend": self.ompl_execution_backend,
                    "enable_dynamic_replanning": self.enable_dynamic_replanning,
                    "maximum_dynamic_replans": self.maximum_dynamic_replans,
                    "dynamic_replan_count": self.dynamic_replan_count,
                    "dynamic_replan_events": self.dynamic_replan_events,
                    **({"dynamic_controller_readiness": self.dynamic_controller_readiness}
                       if getattr(self, 'dynamic_controller_readiness', None) is not None else {}),
                    "execute_gripper": self.execute_gripper,
                    "gripper_group_name": self.gripper_group_name,
                    "gripper_execution_backend": self.gripper_execution_backend,
                    "gripper_action_name": self.gripper_action_name,
                    'execute_trajectory_action_name':self.execute_trajectory_action_name,
                    "gripper_open_position": self.gripper_open_position,
                    "gripper_command_policy": getattr(self, "gripper_command_policy", "legacy"),
                    "gripper_command_history": getattr(self, "gripper_command_history", []),
                    "gripper_execution_policy": getattr(self, "gripper_execution_policy", "legacy"),
                    "payload_contact_policy": getattr(self, 'payload_contact_policy', 'legacy'),
                    "owned_attachment_calibration_policy": getattr(self,'owned_attachment_calibration_policy','none'),
                    'calibration_sampling_policy':getattr(self,'calibration_sampling_policy','none'),
                    "owned_attachment_calibration_count": sum(
                        'calibration' in event for event in self.payload_contact_session.events
                    ) if self.payload_contact_session is not None else 0,
                    "preclose_approach_policy": (
                        'planned_open_preclose_v1' if getattr(self, 'gripper_command_policy', 'legacy') == SHARED_HAND_POLICY
                        and getattr(self, 'payload_contact_policy', 'legacy') != 'legacy' else 'none'),
                    "private_prediction_events": getattr(self, 'private_prediction_events', []),
                    'open_reverse_branch_policy':getattr(self,'open_reverse_branch_policy','none'),
                    'open_reverse_branch_search_count':getattr(self,'open_reverse_branch_search_count',0),
                    'open_reverse_branch_audits':getattr(self,'open_reverse_branch_audits',[]),
                    'loaded_reverse_branch_policy':getattr(self,'loaded_reverse_branch_policy','none'),
                    'use_nominal_placement_ik_seed':getattr(self,'use_nominal_placement_ik_seed',False),
                    'use_pre_place_first_ik_seed':getattr(self,'use_pre_place_first_ik_seed',False),
                    'constrain_loaded_transfer_orientation':getattr(self,'constrain_loaded_transfer_orientation',False),
                    'loaded_transfer_tilt_profile':getattr(self,'loaded_transfer_tilt_profile','nominal'),
                    'loaded_reverse_probe_audits':getattr(self,'loaded_reverse_probe_audits',[]),
                    'loaded_reverse_execution_audits':getattr(self,'loaded_reverse_execution_audits',[]),
                    'post_lift_refresh_policy':getattr(self,'post_lift_refresh_policy','none'),
                    'post_lift_refresh_spec':getattr(self,'post_lift_refresh_spec',None),
                    'post_lift_refresh_events':getattr(self,'post_lift_refresh_events',[]),
                    'upright_grasp_policy':getattr(self,'upright_grasp_policy','none'),
                    'upright_ik_prior':getattr(self,'upright_ik_prior',None),
                    'grip_compare_ik_prior':getattr(self,'grip_compare_ik_prior',None),
                    'grip_compare_seed_only':getattr(self,'grip_compare_seed_only',False),
                    'grip_compare_candidate_admission':getattr(self,'grip_compare_candidate_admission',None),
                    'enable_scene_ranked_pregrasp':getattr(self,'enable_scene_ranked_pregrasp',False),
                    'scene_pregrasp_ranking':getattr(self,'scene_pregrasp_ranking',None),
                    'grip_compare_prefix':getattr(self,'grip_compare_prefix',None),
                    'upright_grasp_spec':getattr(self,'upright_grasp_spec',None),
                    'upright_grasp_inventory':getattr(self,'upright_grasp_inventory',None),
                    'upright_grasp_screen_events':getattr(self,'upright_grasp_screen_events',[]),
                    'upright_grasp_execution_checks':getattr(self,'upright_grasp_execution_checks',[]),
                    'endpoint_survey_policy':getattr(self,'endpoint_survey_policy','none'),
                    'endpoint_survey_spec':getattr(self,'endpoint_survey_spec',None),
                    'endpoint_survey_inventory':getattr(self,'endpoint_survey_inventory',None),
                    'endpoint_survey_screen':getattr(self,'endpoint_survey_screen',[]),
                    'endpoint_survey_initial_joint_state':getattr(self,'endpoint_survey_initial_joint_state',None),
                    'endpoint_survey_dimensions':getattr(self,'endpoint_survey_dimensions',None),
                    'endpoint_survey_reports':getattr(self,'endpoint_survey_reports',[]),
                    'endpoint_survey_completed':getattr(self,'endpoint_survey_completed',False),
                    'endpoint_survey_action_block_events':getattr(self,'endpoint_survey_action_block_events',[]),
                    'wrist_seed_policy':getattr(self,'wrist_seed_policy','none'),
                    'wrist_seed_spec':getattr(self,'wrist_seed_spec',None),
                    'wrist_seed_model':getattr(self,'wrist_seed_model',None),
                    'wrist_seed_geometry':getattr(self,'wrist_seed_geometry',None),
                    'wrist_seed_events':getattr(self,'wrist_seed_events',[]),
                    "placement_fallback_checks": getattr(self, 'placement_fallback_checks', []),
                    "loaded_placement_margin_policy":getattr(self,'loaded_placement_margin_policy','none'),
                    "loaded_placement_margin_spec":getattr(self,'loaded_placement_margin_spec',None),
                    "pre_place_goal_requests": getattr(self, 'pre_place_goal_requests', []),
                    "direct_place_goal_requests": getattr(self, 'direct_place_goal_requests', []),
                    "private_prediction_source_policy": (
                        'authoritative_scene_snapshot_v1' if getattr(self, 'payload_contact_policy', 'legacy') != 'legacy'
                        else 'none'),
                    "payload_contact_events": (self.payload_contact_session.events
                                               if getattr(self, 'payload_contact_session', None) else []),
                    "payload_recovery_measurements": (self.payload_recovery_measurements.snapshot()
                        if getattr(self, 'payload_recovery_measurements', None) else None),
                    "payload_recovery_policy": getattr(self, 'payload_recovery_policy', 'none'),
                    "payload_recovery_contract": PAYLOAD_RECOVERY_SPEC if getattr(
                        self, 'payload_recovery_policy', 'none') != 'none' else None,
                    "payload_recovery_attempts": getattr(self, 'payload_recovery_attempts', []),
                    "recovery_preclose_approach_policy": (
                        'planned_open_recovery_v1' if self.payload_recovery_policy != 'none'
                        and self.gripper_command_policy == SHARED_HAND_POLICY
                        and self.payload_contact_policy != 'legacy' else 'none'),
                    "recovery_preclose_approach_checks": getattr(self, 'recovery_preclose_approach_checks', []),
                    "payload_recovery_motion_results": getattr(self, 'payload_recovery_motion_results', []),
                    "payload_probe_observations": getattr(self, 'payload_probe_observations', []),
                    "shared_hand_execution_contract": (HAND_EFFORT_EXECUTION_SPEC if getattr(self,'gripper_execution_policy','legacy')==HAND_EFFORT_EXECUTION
                        else HAND_EXECUTION_SPEC if getattr(self,'gripper_execution_policy','legacy')==SHARED_HAND_EXECUTION else None),
                    "hand_effort_runtime": self.hand_effort_runtime.report() if getattr(self,'hand_effort_runtime',None) is not None else None,
                    **(dict(hand_executor_timing=self.hand_executor_trace.report())
                        if getattr(self,'hand_executor_trace',None) is not None else {}),
                    **(dict(held_executor_timing=self.held_executor_trace.report())
                        if getattr(self,'held_executor_trace',None) is not None else {}),
                    "gripper_execution_results": getattr(self, "gripper_execution_results", []),
                    "shared_hand_cancellations": getattr(self, "shared_hand_cancellations", []),
                    "shared_hand_stop_unconfirmed": getattr(self, "shared_hand_stop_unconfirmed", False),
                    "shared_hand_cancel_probe": getattr(self, "shared_hand_cancel_probe", False),
                    "shared_hand_cancel_probe_contract": HAND_CANCEL_PROBE_SPEC if getattr(self, "shared_hand_cancel_probe", False) else None,
                    "shared_hand_cancel_probe_observation": getattr(self, "shared_hand_cancel_probe_observation", None),
                    "gripper_release_position": self.gripper_release_position,
                    "gripper_release_settle_s": self.gripper_release_settle_s,
                    "gripper_closed_position": self.gripper_closed_position,
                    "enable_tactile_grasp_supervision": (
                        self.enable_tactile_grasp_supervision
                    ),
                    "tactile_contact_max_age_s": self.tactile_contact_max_age_s,
                    "tactile_grasp_verified": self.tactile_grasp_verified,
                    "tactile_release_verified": self.tactile_release_verified,
                    "tactile_release_retry_count": (
                        self.tactile_release_retry_count
                    ),
                    "release_object_horizontal_motion_m": (
                        self.release_object_horizontal_motion_m
                    ),
                    "release_object_vertical_motion_m": (
                        self.release_object_vertical_motion_m
                    ),
                    "release_object_motion_m": self.release_object_motion_m,
                    "tactile_target_contacts": {
                        side: bool(names)
                        for side, names in self.latest_tactile_target_collisions.items()
                    },
                    "gripper_free_motion_max_retries": (
                        self.gripper_free_motion_max_retries
                    ),
                    "gripper_goal_rejection_retry_total": (
                        self.gripper_goal_rejection_retry_total
                    ),
                    "gripper_close_in_place_max_retries": (
                        self.gripper_close_in_place_max_retries
                    ),
                    "gripper_close_min_movement_m": (
                        self.gripper_close_min_movement_m
                    ),
                    "gripper_endpoint_acceptance_tolerance_m": (
                        self.gripper_endpoint_acceptance_tolerance_m
                    ),
                    "gripper_close_in_place_retry_total": (
                        self.gripper_close_in_place_retry_total
                    ),
                    "enable_physical_grasp_verification": (
                        self.enable_physical_grasp_verification
                    ),
                    "grasp_probe_lift_m": self.grasp_probe_lift_m,
                    "grasp_probe_min_object_lift_m": self.grasp_probe_min_object_lift_m,
                    "grasp_probe_max_retries": self.grasp_probe_max_retries,
                    "preclose_recenter_max_retries": (
                        self.preclose_recenter_max_retries
                    ),
                    "preclose_recenter_retry_count": (
                        self.preclose_recenter_retry_count
                    ),
                    "release_settle_s": self.release_settle_s,
                    "release_clearance_height": self.release_clearance_height,
                    "pre_place_height_offset": self.pre_place_height_offset,
                    "pre_place_candidate_attempts": self.pre_place_candidate_attempts,
                    "pre_place_joint_replay_positions": (
                        self.pre_place_joint_replay_positions
                    ),
                    "pre_place_joint_replay_tolerance_rad": (
                        self.pre_place_joint_replay_tolerance_rad
                    ),
                    "pre_place_joint_target_positions": (
                        self.pre_place_joint_target_positions
                    ),
                    "pre_place_joint_replay_max_plan_delta_rad": (
                        self.pre_place_joint_replay_max_plan_delta_rad
                    ),
                    "direct_place_candidate_attempts": self.direct_place_candidate_attempts,
                    "place_transfer_max_joint_path_length": (
                        self.place_transfer_max_joint_path_length
                    ),
                    "payload_transfer_tolerance_m": self.payload_transfer_tolerance_m,
                    "place_object_clearance_m": self.place_object_clearance_m,
                    "place_feedback_tolerance_m": self.place_feedback_tolerance_m,
                    "place_feedback_max_correction_m": (
                        self.place_feedback_max_correction_m
                    ),
                    "place_feedback_retry_count": self.place_feedback_retry_count,
                    "place_feedback_error_m": self.place_feedback_error_m,
                    "place_feedback_previous_error_m": (
                        self.place_feedback_previous_error_m
                    ),
                    "place_feedback_improvement_m": (
                        self.place_feedback_improvement_m
                    ),
                    "place_feedback_recovery_height_m": (
                        self.place_feedback_recovery_height_m
                    ),
                    "place_descent_horizontal_motion_m": (
                        self.place_descent_horizontal_motion_m
                    ),
                    "place_descent_vertical_motion_m": (
                        self.place_descent_vertical_motion_m
                    ),
                    "place_descent_motion_m": self.place_descent_motion_m,
                    "place_descent_stage_count": self.place_descent_stage_count,
                    "place_descent_backend": self.place_descent_backend,
                    "servo_descent_speed_mps": self.servo_descent_speed_mps,
                    "servo_command_period_s": self.servo_command_period_s,
                    "servo_stage_position_tolerance_m": (
                        self.servo_stage_position_tolerance_m
                    ),
                    "servo_status_history": self.servo_status_history,
                    "servo_watchdog_period_s": self.servo_watchdog_period_s,
                    "servo_watchdog_check_count": self.servo_watchdog_check_count,
                    "servo_fault_injection_type": (
                        self.servo_fault_injection_type
                    ),
                    "servo_fault_injection_stage": (
                        self.servo_fault_injection_stage
                    ),
                    "servo_fault_injection_delay_s": (
                        self.servo_fault_injection_delay_s
                    ),
                    "servo_fault_injection_triggered": (
                        self.servo_fault_injection_triggered
                    ),
                    "servo_fault_injection_observed_stage": (
                        self.servo_fault_injection_observed_stage
                    ),
                    "servo_watchdog_stop_latency_s": (
                        self.servo_watchdog_stop_latency_s
                    ),
                    "servo_watchdog_abort_stop_command_ns": (
                        self.servo_watchdog_abort_stop_command_ns
                    ),
                    "servo_watchdog_abort_stop_monotonic_ns": (
                        self.servo_watchdog_abort_stop_monotonic_ns
                    ),
                    "servo_watchdog_abort_stage": (
                        self.servo_watchdog_abort_stage
                    ),
                    "servo_watchdog_abort_reason": (
                        self.servo_watchdog_abort_reason
                    ),
                    "servo_collision_limited_acceptance_m": (
                        self.servo_collision_limited_acceptance_m
                    ),
                    "enable_servo_cartesian_fallback": (
                        self.enable_servo_cartesian_fallback
                    ),
                    "servo_cartesian_fallback_used": (
                        self.servo_cartesian_fallback_used
                    ),
                    "servo_cartesian_fallback_count": (
                        self.servo_cartesian_fallback_count
                    ),
                    "place_descent_max_trajectory_duration_s": (
                        self.place_descent_max_trajectory_duration_s
                    ),
                    "place_descent_max_joint_path_length_rad": (
                        self.place_descent_max_joint_path_length_rad
                    ),
                    "place_descent_stage_max_horizontal_motion_m": (
                        self.place_descent_stage_max_horizontal_motion_m
                    ),
                    "place_descent_stage_payload_tolerance_m": (
                        self.place_descent_stage_payload_tolerance_m
                    ),
                    "place_descent_endpoint_orientation_tolerance_rad": (
                        self.place_descent_endpoint_orientation_tolerance_rad
                    ),
                    "place_descent_start_tolerance_m": (
                        self.place_descent_start_tolerance_m
                    ),
                    "place_descent_start_poll_s": self.place_descent_start_poll_s,
                    "place_descent_start_timeout_s": (
                        self.place_descent_start_timeout_s
                    ),
                    "place_descent_start_max_alignment_retries": (
                        self.place_descent_start_max_alignment_retries
                    ),
                    "place_descent_start_alignment_retry_count": (
                        self.place_descent_start_alignment_retry_count
                    ),
                    "place_descent_stage_diagnostics": (
                        self.place_descent_stage_diagnostics
                    ),
                    "payload_grasp_calibration_delta_m": (
                        self.payload_grasp_calibration_delta_m
                    ),
                    "place_descent_payload_reanchor_delta_m": (
                        self.place_descent_payload_reanchor_delta_m
                    ),
                    "payload_place_compensation_m": (
                        self.payload_place_compensation_m
                    ),
                    "payload_transfer_velocity_scaling_factor": (
                        self.payload_transfer_velocity_scaling_factor
                    ),
                    "place_descent_velocity_scaling_factor": (
                        self.place_descent_velocity_scaling_factor
                    ),
                    "place_descent_recovery_velocity_scaling_factor": (
                        self.place_descent_recovery_velocity_scaling_factor
                    ),
                    "payload_transfer_execution_replan_max_retries": (
                        self.payload_transfer_execution_replan_max_retries
                    ),
                    "payload_transfer_execution_replan_count": (
                        self.payload_transfer_execution_replan_count
                    ),
                    "allow_ompl_release_retreat_fallback": (
                        self.allow_ompl_release_retreat_fallback
                    ),
                    "release_retreat_max_joint_path_length": (
                        self.release_retreat_max_joint_path_length
                    ),
                    "return_home_after_success": self.return_home_after_success,
                    **(dict(home_scene_ack_policy=self.home_scene_ack_policy)
                        if self.home_scene_ack_enabled else {}),
                    "return_home_scene_settle_s": self.return_home_scene_settle_s,
                    "return_home_max_retries": self.return_home_max_retries,
                    "return_home_retry_count": self.return_home_retry_count,
                    "approach_scene_settle_s": self.approach_scene_settle_s,
                    "object_attach_scene_settle_s": (
                        self.object_attach_scene_settle_s
                    ),
                    "require_planning_scene_ready": (
                        self.require_planning_scene_ready
                    ),
                    **(dict(startup_scene_monitor=self.startup_monitor.proof)
                       if getattr(self, 'startup_monitor', None) and final_state in ('SUCCESS', 'FAILED') else {}),
                    **(dict(planning_scene_readiness_trace=scene_trace.snapshot())
                       if scene_trace is not None and final_state in ('SUCCESS', 'FAILED') else {}),
                    "required_planning_scene_object_ids": (
                        self.required_planning_scene_object_ids
                    ),
                    "grasp_preclose_max_target_drift_m": (
                        self.grasp_preclose_max_target_drift_m
                    ),
                    "grasp_recovery_max_translation_m": (
                        self.grasp_recovery_max_translation_m
                    ),
                    "grasp_finger_asymmetry_correction_gain": (
                        self.grasp_finger_asymmetry_correction_gain
                    ),
                    "grasp_finger_asymmetry_min_m": (
                        self.grasp_finger_asymmetry_min_m
                    ),
                    "grasp_finger_max_correction_m": (
                        self.grasp_finger_max_correction_m
                    ),
                    "reset_to_home_before_execute": self.reset_to_home_before_execute,
                    "execution_start_tolerance": self.execution_start_tolerance,
                    "fail_on_start_state_mismatch": self.fail_on_start_state_mismatch,
                    "joint_state_wait_timeout_s": self.joint_state_wait_timeout_s,
                    "steps": self.steps,
                    "failure_reason": reason or None,
                }
            )
            self.result_publisher.publish(output)
            self.get_logger().info(output.data)
            gate = getattr(self, 'terminal_quiescence', None)
            if gate is not None:
                from .terminal_quiescence import READY
                digest = gate.observe(final_state, output.data, idle=self.terminal_quiescence_idle())
                if digest is not None:
                    self.get_logger().info(READY + digest)

        def terminal_quiescence_idle(self):
            operation = self.arm_action_operation
            return (self.has_started and not self.active and self.plan_once and
                    self.active_execute_goal_handle is None and (operation is None or operation.finished) and
                    getattr(self, 'shared_hand_cancel_pending', None) is None and
                    not getattr(self, 'shared_hand_cancel_inflight', 0) and
                    self.computation_budget is not None and self.computation_budget.terminal and
                    any(step['step'] == 'return_home' and step['success'] is True for step in self.steps))

        def execution_start_check(self, trajectory) -> Dict[str, object]:
            joint_trajectory = trajectory.joint_trajectory
            if not joint_trajectory.points:
                return {"success": False, "reason": "execution_start_check: trajectory has no points"}
            if self.latest_joint_state is None:
                reason = "execution_start_check: /joint_states unavailable"
                return {"success": not self.fail_on_start_state_mismatch, "reason": reason}

            current_by_name = {
                name: position
                for name, position in zip(
                    self.latest_joint_state.name,
                    self.latest_joint_state.position,
                )
            }
            first_point = joint_trajectory.points[0]
            missing = [name for name in joint_trajectory.joint_names if name not in current_by_name]
            if missing:
                reason = f"execution_start_check: missing joints in /joint_states: {missing}"
                return {"success": not self.fail_on_start_state_mismatch, "reason": reason}

            deltas = []
            for name, target_position in zip(joint_trajectory.joint_names, first_point.positions):
                current_position = float(current_by_name[name])
                delta = abs(float(target_position) - current_position)
                deltas.append((name, delta, float(target_position), current_position))
            if not deltas:
                return {"success": False, "reason": "execution_start_check: no joint deltas computed"}

            max_name, max_delta, target_position, current_position = max(deltas, key=lambda item: item[1])
            reason = (
                "execution_start_check: "
                f"max_delta={max_delta:.4f} rad at {max_name}, "
                f"trajectory_start={target_position:.4f}, current={current_position:.4f}, "
                f"tolerance={self.execution_start_tolerance:.4f}"
            )
            if max_delta > self.execution_start_tolerance:
                return {"success": not self.fail_on_start_state_mismatch, "reason": reason}
            return {"success": True, "reason": reason}

        def current_home_delta_summary(self) -> str:
            if self.latest_joint_state is None:
                return "current_vs_home: /joint_states unavailable"

            current_by_name = {
                name: position
                for name, position in zip(
                    self.latest_joint_state.name,
                    self.latest_joint_state.position,
                )
            }
            home_state = self.fixed_home_state()
            deltas = []
            missing = []
            for name, home_position in zip(home_state.joint_state.name, home_state.joint_state.position):
                if name not in current_by_name:
                    missing.append(name)
                    continue
                current_position = float(current_by_name[name])
                delta = abs(float(home_position) - current_position)
                deltas.append((name, delta, float(home_position), current_position))
            if missing:
                return f"current_vs_home: missing joints in /joint_states: {missing}"
            if not deltas:
                return "current_vs_home: no joint deltas computed"

            max_name, max_delta, home_position, current_position = max(deltas, key=lambda item: item[1])
            return (
                "current_vs_home: "
                f"max_delta={max_delta:.4f} rad at {max_name}, "
                f"home={home_position:.4f}, current={current_position:.4f}"
            )

    rclpy.init(args=args)
    node = PickPlanPipeline()
    executor = None
    receiver = None
    try:
        from contextlib import nullcontext
        hand_trace=node.get_parameter('hand_executor_witness').value
        held_trace=node.get_parameter('held_executor_witness').value
        trace=None
        from .terminal_quiescence import ACCEPTED, ENV, POLICY, REQUEST_ENV, TerminalQuiescence, request_path
        quiescence_policy = os.environ.get(ENV)
        gate = None
        from .reverse_approach_schedule import ENV as SCHEDULE_ENV, POLICY as SCHEDULE_POLICY, SCENE as SCHEDULE_SCENE
        from . import qualified_python_success as success_path
        schedule_policy = os.environ.get(SCHEDULE_ENV)
        registered_success = success_path.require_policy(os.environ.get(success_path.ENV))
        if registered_success is not None:
            if schedule_policy is not None or quiescence_policy is not None or node.arm_motion_cancel_probe:
                raise ValueError('qualified Python success path cannot mix diagnostics or moving stop')
            success_path.require_input(node.fixed_pad_scene, node.controlled_snapshot)
            node.qualified_python_success_path = registered_success
        if schedule_policy is not None or registered_success is not None:
            from .grasp_selection_bias import OUTSIDE_SCORE
            if ((registered_success is None and (schedule_policy != SCHEDULE_POLICY
                                                 or quiescence_policy is not None
                                                 or node.fixed_pad_scene != SCHEDULE_SCENE))
                    or hand_trace or held_trace
                    or not (node.fixed_pad_diagnostic
                            and node.plan_once and node.controlled_snapshot and node.enable_held_dispatch
                            and node.execute_trajectories and not node.visualize_only_execution
                            and not node.enable_dynamic_replanning and not node.enable_lazy_pregrasp
                            and node.open_reverse_branch_policy == 'none' and node.computation_budget is not None
                            and node.grasp_selection_policy == OUTSIDE_SCORE and node.outside_branch_proposals
                            and node.get_parameter('enable_place_endpoint_precheck').value is True
                            and node.get_parameter('enable_loaded_path_precheck').value is True
                            and node.arm_action_deadline_policy != 'none' and node.return_home_after_success)):
                raise ValueError('reverse approach scheduling requires its guarded full-pick scope')
            node.reverse_approach_schedule_enabled = True
        if quiescence_policy is not None or registered_success is not None:
            if ((registered_success is None and quiescence_policy != POLICY) or hand_trace or held_trace or not (
                    node.plan_once and node.controlled_snapshot and node.enable_held_dispatch and
                    node.execute_trajectories and not node.visualize_only_execution and
                    node.arm_action_deadline_policy != 'none' and node.return_home_after_success)):
                raise ValueError('terminal quiescence requires a guarded single controlled task')
            local_request = request_path(os.environ.get(REQUEST_ENV, ''))
            if local_request.exists():
                raise ValueError('terminal quiescence request already exists at task startup')
            gate = node.terminal_quiescence = TerminalQuiescence()
        if hand_trace or held_trace:
            if not (node.home_scene_ack_enabled and node.hand_effort_runtime is not None):
                raise ValueError('executor witness requires guarded flat-pad hand and Home ownership')
            if held_trace and (hand_trace or node.fixed_pad_scene!='obstacle.negative_y_barrier.01'
                    or not node.enable_held_dispatch):
                raise ValueError('held executor witness requires the single guarded negative-Y diagnostic')
            from .hand_effort_runtime import HandExecutorTrace, hand_witness_executor
            trace=HandExecutorTrace(held_window_only=held_trace)
            if held_trace:node.held_executor_trace=trace
            else:node.hand_executor_trace=trace
            executor = hand_witness_executor(node,trace)
        if getattr(node,'independent_held_tail',False):
            from .held_tail_receiver import HeldTailReceiver, POLICY as TAIL_RECEIVER_POLICY
            receiver=HeldTailReceiver(node,node.held_dispatch_inputs)
            node.held_tail_receiver_policy=TAIL_RECEIVER_POLICY
        with trace.collect_gc() if trace is not None else nullcontext():
            if gate is None:
                rclpy.spin(node,executor=executor)
            else:
                from rclpy.executors import SingleThreadedExecutor
                executor = SingleThreadedExecutor(context=node.context)
                executor.add_node(node)
                while rclpy.ok(context=node.context) and not gate.requested:
                    executor.spin_once(timeout_sec=.1)
                    if gate.digest is not None:
                        digest = gate.read_request(local_request, idle=node.terminal_quiescence_idle())
                        if digest is not None:
                            node.get_logger().info(ACCEPTED + digest)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            try:
                if receiver is not None:
                    receiver.close()
            finally:
                runtime=getattr(node,'hand_effort_runtime',None)
                if runtime is not None:
                    runtime.restore_close_gc('executor_shutdown')
                if executor is not None:
                    executor.shutdown()
                node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
