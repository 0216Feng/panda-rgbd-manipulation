#!/usr/bin/env python3
"""Run and verify the planning-only MoveIt Task Constructor smoke."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Sequence


REPO_ROOT = Path(__file__).resolve().parents[1]
SOURCE_FILES = (
    Path('scripts/run_mtc_plan_smoke.py'),
    Path('src/panda_manipulation/launch/mtc_plan_smoke.launch.py'),
    Path('src/panda_manipulation/package.xml'),
    Path('src/panda_manipulation_cpp/CMakeLists.txt'),
    Path('src/panda_manipulation_cpp/package.xml'),
    Path('src/panda_manipulation_cpp/src/mtc_plan_smoke.cpp'),
    Path('src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp'),
    Path('src/panda_manipulation_cpp/include/panda_manipulation_cpp/measured_start_state.hpp'),
    Path('src/panda_manipulation_cpp/include/panda_manipulation_cpp/mtc_execution_contract.hpp'),
    Path('src/panda_manipulation_cpp/include/panda_manipulation_cpp/shared_grasp_candidates.hpp'),
    Path('src/panda_manipulation/panda_manipulation/shared_grasp_candidates.py'),
    Path('src/panda_manipulation/panda_manipulation/shared_hand_policy.py'),
    Path('src/panda_manipulation/panda_manipulation/shared_hand_execution.py'),
    Path('src/panda_manipulation/panda_manipulation/geometry.py'),
    Path('src/panda_manipulation/panda_manipulation/grasp.py'),
    Path('src/panda_manipulation/panda_manipulation/scene_manager.py'),
    Path('src/panda_manipulation/panda_manipulation/planning_world.py'),
    Path('src/panda_manipulation/panda_manipulation/physics_benchmark.py'),
    Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro'),
    Path('src/panda_manipulation/urdf/panda_balanced.urdf.xacro'),
    Path('src/panda_manipulation/worlds/panda_table.sdf'),
)
RUNTIME_PACKAGES = (
    'moveit_core',
    'moveit_resources_panda_moveit_config',
    'moveit_task_constructor_core',
    'moveit_resources_panda_description',
    'geometric_shapes',
)
MANIPULATION_MOTIONS = [
    'open gripper', 'move to pick', 'approach object', 'close gripper',
    'lift object', 'move to place', 'lower object', 'release gripper',
    'retreat', 'return home',
]


def build_command(
    planner_id: str,
    task_profile: str,
    scene_profile: str,
    use_rviz: bool,
    hold_after_result_s: float,
    world_path: Path | None = None,
    challenge_scenario: str | None = None,
    place_position: Sequence[float] | None = None,
    start_state_source: str = 'fixed_joint_positions',
    use_sim_time: bool = False,
    grasp_candidate_policy: str = 'legacy',
) -> list[str]:
    """Build the deterministic ROS launch command."""
    rviz_value = 'true' if use_rviz else 'false'
    command = [
        'ros2',
        'launch',
        'panda_manipulation',
        'mtc_plan_smoke.launch.py',
        f'planner_id:={planner_id}',
        f'task_profile:={task_profile}',
        f'scene_profile:={scene_profile}',
        f'use_rviz:={rviz_value}',
        f'hold_after_result_s:={hold_after_result_s}',
    ]
    if world_path is not None:
        command.append(f'world:={world_path.resolve()}')
        command.append(
            'model_evidence_file:='
            f'{world_path.resolve().parent / "model_inputs.json"}'
        )
    if grasp_candidate_policy != 'legacy':
        command.append(f'grasp_candidate_policy:={grasp_candidate_policy}')
    if start_state_source != 'fixed_joint_positions':
        command.append(f'start_state_source:={start_state_source}')
        command.append(f'use_sim_time:={str(use_sim_time).lower()}')
    if place_position is not None:
        command.extend(
            f'place_{axis}:={value}'
            for axis, value in zip(('x', 'y', 'z'), place_position)
        )
    elif challenge_scenario is not None:
        command.extend(['place_x:=0.50', 'place_y:=-0.30'])
    return command


def extract_result(output: str) -> dict[str, Any]:
    """Extract the final MTC JSON object from launch output."""
    marker = '"planning_framework":"moveit_task_constructor"'
    for line in reversed(output.splitlines()):
        if marker not in line:
            continue
        start = line.find('{')
        end = line.rfind('}')
        if start < 0 or end <= start:
            continue
        try:
            payload = json.loads(line[start:end + 1])
        except json.JSONDecodeError:
            continue
        if isinstance(payload, dict):
            return payload
    raise ValueError('MTC result JSON was not found in launch output')


def result_errors(
    payload: dict[str, Any],
    task_profile: str = 'single_goal',
    scene_profile: str = 'none',
    scene_geometry: dict[str, Any] | None = None,
    start_state_source: str = 'fixed_joint_positions',
) -> list[str]:
    """Return all violations of the planning-only smoke contract."""
    if task_profile == 'manipulation':
        return manipulation_result_errors(
            payload, scene_profile, scene_geometry, start_state_source,
        )
    errors = []
    expected = {
        'final_state': 'SUCCESS',
        'planning_framework': 'moveit_task_constructor',
        'task_profile': task_profile,
        'scene_profile': scene_profile,
        'start_state_source': 'fixed_joint_positions',
        'execution_performed': False,
        'physical_execution_verified': False,
        'trajectory_validation_passed': True,
    }
    for key, value in expected.items():
        if payload.get(key) != value:
            errors.append(f'{key}={payload.get(key)!r}, expected {value!r}')
    if int(payload.get('solution_count', 0)) < 1:
        errors.append('solution_count must be at least 1')
    expected_stage_count = 3 if task_profile == 'multistage' else 1
    expected_stage_names = (
        ['move to pre-grasp', 'transfer above place', 'return home']
        if task_profile == 'multistage' else ['move to joint goal']
    )
    if payload.get('stage_names') != expected_stage_names:
        errors.append('stage_names must match the complete ordered task')
    if int(payload.get('motion_stage_count', 0)) != expected_stage_count:
        errors.append(
            'motion_stage_count='
            f'{payload.get("motion_stage_count")!r}, '
            f'expected {expected_stage_count}'
        )
    expected_objects = 2 if scene_profile == 'barrier' else 0
    if int(payload.get('scene_object_count', -1)) != expected_objects:
        errors.append(
            'scene_object_count='
            f'{payload.get("scene_object_count")!r}, '
            f'expected {expected_objects}'
        )
    if (
        scene_profile == 'barrier' and
        int(payload.get('blocked_direct_transition_count', 0)) < 1
    ):
        errors.append('barrier must block at least one direct transition')
    if payload.get('validated_motion_stage_count') != expected_stage_count:
        errors.append('trajectory validation must cover every motion stage')
    waypoint_count = int(payload.get('validated_waypoint_count', 0))
    sample_count = int(payload.get('validated_sample_count', 0))
    if (
        waypoint_count < 2 * expected_stage_count or
        sample_count < waypoint_count
    ):
        errors.append(
            'trajectory validation must sample complete trajectories'
        )
    numeric_limits = {
        'validation_max_joint_step_rad': (0.0, 0.01, False),
        'maximum_stage_gap_rad': (0.0, 0.001, True),
    }
    if scene_profile == 'barrier':
        numeric_limits['barrier_endpoint_clearance_m'] = (
            0.01, math.inf, True
        )
        numeric_limits['minimum_clearance_m'] = (0.0, math.inf, False)
        direct_collisions = payload.get('direct_transition_collisions', [])
        if (
            not isinstance(direct_collisions, list) or
            len(direct_collisions) != expected_stage_count or
            any(type(value) is not bool for value in direct_collisions) or
            direct_collisions.count(True) != payload.get(
                'blocked_direct_transition_count'
            ) or
            direct_collisions[1] is not True
        ):
            errors.append('barrier must block the audited direct transfer')
    for key, (minimum, maximum, minimum_inclusive) in numeric_limits.items():
        value = payload.get(key)
        if (
            type(value) not in (int, float) or not math.isfinite(value) or
            value > maximum or
            (value < minimum if minimum_inclusive else value <= minimum)
        ):
            errors.append(f'{key} is outside its validation limits')
    return errors


def manipulation_result_errors(
    payload: dict[str, Any], scene_profile: str,
    scene_geometry: dict[str, Any] | None = None,
    start_state_source: str = 'fixed_joint_positions',
) -> list[str]:
    """Require the complete Cartesian/gripper/payload planning contract."""
    errors = []
    world_profile = scene_profile == 'gazebo_world'
    if scene_profile not in ('baseline', 'gazebo_world'):
        errors.append('manipulation requires a supported collision scene')
    object_count = 3
    if world_profile:
        from panda_manipulation.planning_world import scene_geometry_matches

        if scene_geometry is None:
            errors.append('imported SDF geometry evidence is missing')
        else:
            object_count = (
                len(scene_geometry['boxes']) + len(scene_geometry['planes'])
            )
            if not scene_geometry_matches(
                payload.get('scene_geometry'), scene_geometry,
            ):
                errors.append('consumed geometry differs from frozen SDF')
        if payload.get('robot_model_frame') != 'world':
            errors.append('SDF task requires the world-mounted robot model')
        if payload.get('geometry_validation_passed') is not True or (
            scene_geometry is not None and
            (
                type(payload.get('plane_probe_count')) is not int or
                payload['plane_probe_count'] !=
                4 * len(scene_geometry['planes'])
            )
        ):
            errors.append('loaded shape/pose/plane audit is incomplete')
        if type(payload.get('direct_transfer_blocked')) is not bool or (
            type(payload.get('direct_transfer_sample_count')) is not int or
            payload['direct_transfer_sample_count'] < 2
        ):
            errors.append('loaded direct-transfer diagnostic is missing')
        pairs = payload.get('direct_transfer_collision_pairs')
        if (
            not isinstance(pairs, list) or
            any(not isinstance(pair, str) or not pair for pair in pairs) or
            bool(pairs) is not payload.get('direct_transfer_blocked')
        ):
            errors.append('direct-transfer collision pairs are inconsistent')
    expected = {
        'final_state': 'SUCCESS',
        'planning_framework': 'moveit_task_constructor',
        'task_profile': 'manipulation',
        'scene_profile': scene_profile,
        'start_state_source': start_state_source,
        'execution_performed': False,
        'physical_execution_verified': False,
        'trajectory_validation_passed': True,
        'scene_object_count': object_count,
        'motion_stage_count': 10,
        'validated_motion_stage_count': 10,
        'cartesian_motion_stage_count': 4,
        'gripper_motion_stage_count': 3,
        'attached_payload_motion_stage_count': 4,
        'stage_names': MANIPULATION_MOTIONS,
        'payload_scene_events': ['attach payload', 'detach payload'],
    }
    for key, value in expected.items():
        if (
            type(payload.get(key)) is not type(value) or
            payload.get(key) != value
        ):
            errors.append(f'{key}={payload.get(key)!r}, expected {value!r}')
    for key, minimum in (
        ('solution_count', 1), ('validated_waypoint_count', 20),
        ('validated_sample_count', 20),
    ):
        if type(payload.get(key)) is not int or payload[key] < minimum:
            errors.append(f'{key} must be an integer of at least {minimum}')
    if (
        type(payload.get('validated_sample_count')) is int and
        type(payload.get('validated_waypoint_count')) is int and
        payload['validated_sample_count'] < payload['validated_waypoint_count']
    ):
        errors.append('sample count cannot be smaller than waypoint count')
    limits = {
        'validation_max_joint_step_rad': (0.000001, 0.01),
        'validation_max_finger_step_m': (0.000001, 0.001),
        'gripper_open_position_m': (0.024001, 0.04),
        'planned_payload_lift_m': (0.079, 0.101),
        'planned_placement_error_m': (0.0, 0.005),
        'planned_home_error_rad': (0.0, 0.001),
        'elapsed_s': (0.0, math.inf),
    }
    if world_profile:
        limits['planned_final_payload_tilt_rad'] = (0.0, 0.001)
    for key, (minimum, maximum) in limits.items():
        value = payload.get(key)
        if (
            type(value) not in (int, float) or not math.isfinite(value) or
            not minimum <= value <= maximum
        ):
            errors.append(f'{key} is outside its validation limits')
    return errors


def initial_joint_state_errors(
    payload: dict, start_state_source: str = 'fixed_joint_positions',
) -> list[str]:
    """Verify the chosen start-state provenance independently of success labels."""
    names = [f'panda_joint{index}' for index in range(1, 8)] + [
        'panda_finger_joint1', 'panda_finger_joint2',
    ]
    expected = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.024, 0.024]
    actual = payload.get('initial_joint_positions')
    if payload.get('initial_joint_names') != names or not isinstance(actual, list) or len(actual) != 9:
        return ['runtime fixed-state joint readback is incomplete']
    if start_state_source == 'joint_states':
        return measured_joint_state_errors(payload)
    if any(type(value) not in (int, float) or not math.isfinite(value) or abs(value - reference) > 1e-8
           for value, reference in zip(actual, expected)):
        return ['runtime fixed-state joint readback differs from the task start']
    return []


def measured_joint_state_errors(payload: dict) -> list[str]:
    """Require fresh stationary feedback; this does not certify execution."""
    errors = []
    if payload.get('start_state_source') != 'joint_states' or payload.get('measured_start_verified') is not True:
        errors.append('measured start was not verified')
    positions = payload.get('initial_joint_positions')
    raw_positions = payload.get('measured_joint_positions')
    velocities = payload.get('initial_joint_velocities')
    for name, values in [('positions', positions), ('raw positions', raw_positions), ('velocities', velocities)]:
        if not isinstance(values, list) or len(values) != 9 or any(
            type(value) not in (int, float) or not math.isfinite(value) for value in values
        ):
            errors.append(f'measured {name} must contain nine finite values')
    if not errors:
        if any(abs(value - raw) > (1e-6 if index < 7 else 0.001)
               for index, (value, raw) in enumerate(zip(positions, raw_positions))):
            errors.append('measured start normalization exceeds bounded correction')
        if abs(positions[7] - positions[8]) > 0.001:
            errors.append('measured fingers must be symmetric')
        if any(abs(value) > (0.02 if index < 7 else 0.002) for index, value in enumerate(velocities)):
            errors.append('measured joints must be stationary')
    correction = payload.get('maximum_bounds_adjustment')
    if payload.get('maximum_bounds_adjustment_limit') != 1e-6 or (
        type(correction) not in (int, float) or not math.isfinite(correction) or not 0 <= correction <= 1e-6
    ):
        errors.append('measured bounds adjustment must remain within the fixed numeric limit')
    budget = payload.get('joint_state_max_age_s')
    if type(budget) not in (int, float) or not math.isfinite(budget) or not 0 < budget <= 1.0:
        errors.append('measured-state maximum age is invalid')
    else:
        for key in ('initial_header_age_s', 'initial_receipt_age_s'):
            age = payload.get(key)
            if type(age) not in (int, float) or not math.isfinite(age) or not 0 <= age <= budget:
                errors.append(f'{key} must be fresh and nonnegative')
    return errors


def sanitize_output(output: str) -> str:
    """Remove machine-specific repository and home paths from retained logs."""
    replacements = (
        (str(REPO_ROOT), '<repo>'),
        (str(Path.home()), '<home>'),
    )
    for original, replacement in sorted(replacements, key=lambda item: len(item[0]), reverse=True):
        output = output.replace(original, replacement)
    return output


def model_input_errors(payload: dict, model_inputs: dict) -> list[str]:
    """Require a complete effective model sidecar matching the native label."""
    fields = {
        'schema_version', 'collision_urdf_sha256', 'collision_mesh_files',
        'planning_configuration_sha256', 'sha256',
    }
    if not isinstance(model_inputs, dict) or set(model_inputs) != fields:
        return ['effective model input fields are incomplete']
    meshes = model_inputs['collision_mesh_files']
    if (
        type(model_inputs['schema_version']) is not int or
        model_inputs['schema_version'] != 1 or not isinstance(meshes, dict) or
        not meshes or any(
            not isinstance(path, str) or not path.startswith(
                'package://moveit_resources_panda_description/'
            ) for path in meshes
        )
    ):
        return ['effective collision mesh inputs are incomplete']
    digests = list(meshes.values()) + [
        model_inputs[key] for key in (
            'collision_urdf_sha256', 'planning_configuration_sha256', 'sha256',
        )
    ]
    if any(
        not isinstance(value, str) or len(value) != 64 or
        any(character not in '0123456789abcdef' for character in value)
        for value in digests
    ):
        return ['effective model input digest is malformed']
    data = {
        key: value for key, value in model_inputs.items() if key != 'sha256'
    }
    digest = hashlib.sha256(json.dumps(
        data, sort_keys=True, allow_nan=False,
    ).encode('utf-8')).hexdigest()
    if (
        digest != model_inputs['sha256'] or
        payload.get('collision_model_input_sha256') != digest
    ):
        return ['effective model input fingerprint mismatch']
    return []


def source_manifest() -> dict[str, Any]:
    """Fingerprint the executable source inputs without machine paths."""
    entries = {}
    combined = hashlib.sha256()
    for relative in SOURCE_FILES:
        path = REPO_ROOT / relative
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        entries[relative.as_posix()] = digest
    for relative, digest in sorted(entries.items()):
        combined.update(relative.encode('utf-8'))
        combined.update(b'\0')
        combined.update(digest.encode('ascii'))
        combined.update(b'\n')
    return {
        'schema_version': 1,
        'sha256': combined.hexdigest(),
        'files': entries,
    }


def runtime_package_versions(packages: Sequence[str] = RUNTIME_PACKAGES) -> dict[str, str]:
    """Read versions of the installed ROS packages used by the smoke."""
    versions = {}
    for package in packages:
        result = subprocess.run(
            ['ros2', 'pkg', 'prefix', '--share', package],
            check=True,
            capture_output=True,
            text=True,
        )
        package_xml = Path(result.stdout.strip()) / 'package.xml'
        version = ET.parse(package_xml).getroot().findtext('version')
        if not version:
            raise ValueError(f'version is missing from {package_xml}')
        versions[package] = version
    return versions


def prepare_output(
    output_dir: Path | None,
    planner_id: str,
    task_profile: str,
    scene_profile: str,
    use_rviz: bool,
    hold_after_result_s: float,
    world_path: Path | None = None,
    challenge_scenario: str | None = None,
    place_position: Sequence[float] | None = None,
    start_state_source: str = 'fixed_joint_positions',
    use_sim_time: bool = False,
) -> tuple[dict[str, Any], Path | None]:
    """Create a new source-bound evidence directory when requested."""
    manifest = source_manifest()
    if output_dir is None:
        return manifest, None
    output_dir.mkdir(parents=True, exist_ok=True)
    occupied = [
        path for path in output_dir.iterdir() if path.name != '.gitkeep'
    ]
    if occupied:
        raise ValueError(f'output directory is not empty: {output_dir}')
    (output_dir / 'source_manifest.json').write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + '\n',
        encoding='utf-8',
    )
    config = {
        'schema_version': 1,
        'source_sha256': manifest['sha256'],
        'runtime_package_versions': runtime_package_versions(),
        'planner_id': planner_id,
        'task_profile': task_profile,
        'scene_profile': scene_profile,
        'start_state_source': start_state_source,
        'use_sim_time': use_sim_time,
        'use_rviz': use_rviz,
        'hold_after_result_s': hold_after_result_s,
    }
    if scene_profile == 'gazebo_world':
        from panda_manipulation.physics_benchmark import (
            CHALLENGE_SCENARIOS,
            write_trial_world,
        )
        from panda_manipulation.planning_world import collision_world_scene

        source_world = (
            world_path or REPO_ROOT /
            'src/panda_manipulation/worlds/panda_table.sdf'
        )
        frozen_world = output_dir / 'world.sdf'
        shutil.copyfile(source_world, frozen_world)
        config['input_world_sha256'] = hashlib.sha256(
            frozen_world.read_bytes()
        ).hexdigest()
        if challenge_scenario is not None:
            scenario = next(
                case for case in CHALLENGE_SCENARIOS
                if case.name == challenge_scenario
            )
            write_trial_world(
                frozen_world, frozen_world,
                scenario.target_x, scenario.target_y,
                scenario.obstacle_pose_xyz, scenario.obstacle_size_xyz,
            )
        config['world_sha256'] = hashlib.sha256(
            frozen_world.read_bytes()
        ).hexdigest()
        config['challenge_scenario'] = challenge_scenario
        config['place_position'] = (
            list(place_position) if place_position else (
                [0.50, -0.30, 0.041] if challenge_scenario
                else [0.45, -0.16, 0.041]
            )
        )
        config['grasp_pitch_families_deg'] = [0.0, -20.0, 20.0, -35.0, 35.0]
        config['grasp_yaw_sample_count'] = 8
        config['grasp_tcp_offset_m'] = 0.115
        config['task_timeout_s'] = 40.0
        config['scene_geometry'] = collision_world_scene(
            frozen_world,
            REPO_ROOT / 'src/panda_manipulation/urdf/panda_gz.urdf.xacro',
        )
    (output_dir / 'experiment_config.json').write_text(
        json.dumps(config, indent=2, sort_keys=True) + '\n',
        encoding='utf-8',
    )
    return manifest, output_dir


def run_command(command: Sequence[str], timeout_s: float) -> tuple[int, str]:
    """Run the launch in its own process group with bounded cleanup."""
    process = subprocess.Popen(
        list(command),
        cwd=REPO_ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        output, _ = process.communicate(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=5.0)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            output, _ = process.communicate()
        return 124, output
    return process.returncode, output


def main(argv: Sequence[str] | None = None) -> int:
    """Parse arguments, run the smoke, and enforce its result contract."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--planner-id', default='RRTConnectkConfigDefault')
    parser.add_argument(
        '--task-profile',
        choices=('single_goal', 'multistage', 'manipulation'),
        default='single_goal',
    )
    parser.add_argument(
        '--scene-profile',
        choices=('none', 'barrier', 'baseline', 'gazebo_world'),
        default='none',
    )
    parser.add_argument('--timeout-s', type=float, default=30.0)
    parser.add_argument('--rviz', action='store_true')
    parser.add_argument('--hold-after-result-s', type=float)
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--world-path', type=Path)
    parser.add_argument('--start-state-source', choices=('fixed_joint_positions', 'joint_states'), default='fixed_joint_positions')
    parser.add_argument('--use-sim-time', action='store_true')
    parser.add_argument('--grasp-candidate-policy', default='legacy', choices=('legacy', 'shared_palm_v1'))
    parser.add_argument('--place-position', nargs=3, type=float)
    parser.add_argument(
        '--challenge-scenario',
        choices=(
            'center_tall_barrier', 'positive_y_barrier', 'negative_y_barrier',
        ),
    )
    args = parser.parse_args(argv)
    if args.grasp_candidate_policy != 'legacy' and (args.task_profile != 'manipulation' or args.scene_profile != 'gazebo_world'):
        parser.error('shared candidates require gazebo_world manipulation')
    if args.start_state_source == 'joint_states' and (args.task_profile != 'manipulation' or args.rviz):
        parser.error('joint_states requires headless manipulation with an existing robot feedback publisher')

    hold_after_result_s = args.hold_after_result_s
    if hold_after_result_s is None:
        hold_after_result_s = 20.0 if args.rviz else 0.1
    if (
        not math.isfinite(args.timeout_s) or args.timeout_s <= 0.0 or
        not math.isfinite(hold_after_result_s) or hold_after_result_s < 0.0
    ):
        parser.error(
            'timeout must be positive and hold time must be nonnegative'
        )
    if args.scene_profile == 'barrier' and args.task_profile != 'multistage':
        parser.error('barrier scene requires --task-profile multistage')
    if (args.scene_profile in ('baseline', 'gazebo_world')) != (
        args.task_profile == 'manipulation'
    ):
        parser.error('manipulation requires baseline or gazebo_world scene')
    if args.scene_profile == 'gazebo_world' and args.output_dir is None:
        parser.error('gazebo_world requires --output-dir to freeze SDF inputs')
    if args.scene_profile != 'gazebo_world' and (
        args.world_path or args.challenge_scenario or args.place_position
    ):
        parser.error('world/challenge options require gazebo_world scene')
    if args.place_position is not None and not all(
        math.isfinite(value) for value in args.place_position
    ):
        parser.error('place position requires three finite coordinates')

    try:
        _, output_dir = prepare_output(
            args.output_dir,
            args.planner_id,
            args.task_profile,
            args.scene_profile,
            args.rviz,
            hold_after_result_s,
            args.world_path,
            args.challenge_scenario,
            args.place_position,
            args.start_state_source,
            args.use_sim_time,
        )
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        print(f'Configuration error: {error}', file=sys.stderr)
        return 2

    scene_geometry = None
    frozen_world = None
    if args.scene_profile == 'gazebo_world':
        frozen_world = output_dir / 'world.sdf'
        config = json.loads(
            (output_dir / 'experiment_config.json').read_text()
        )
        scene_geometry = config['scene_geometry']
        if args.grasp_candidate_policy != 'legacy':
            from panda_manipulation.shared_grasp_candidates import native_parameters
            config.update(grasp_candidate_policy=args.grasp_candidate_policy,
                          shared_grasp_parameters=native_parameters(),
                          grasp_pitch_families_deg=[0.0, -20.0, 20.0])
            (output_dir / 'experiment_config.json').write_text(json.dumps(config, indent=2, sort_keys=True) + '\n')
    command = build_command(
        args.planner_id,
        args.task_profile,
        args.scene_profile,
        args.rviz,
        hold_after_result_s,
        frozen_world,
        args.challenge_scenario,
        args.place_position,
        args.start_state_source,
        args.use_sim_time,
        args.grasp_candidate_policy,
    )
    return_code, output = run_command(command, args.timeout_s)
    output = sanitize_output(output)
    print(output, end='' if output.endswith('\n') else '\n')
    if output_dir is not None:
        (output_dir / 'run.log').write_text(output, encoding='utf-8')

    if return_code == 124:
        print(
            f'MTC smoke timed out after {args.timeout_s:.1f}s',
            file=sys.stderr,
        )
        return 1
    try:
        payload = extract_result(output)
    except ValueError as error:
        print(str(error), file=sys.stderr)
        return 1
    if output_dir is not None:
        (output_dir / 'result.json').write_text(
            json.dumps(payload, indent=2, sort_keys=True) + '\n',
            encoding='utf-8',
        )

    errors = result_errors(
        payload,
        args.task_profile,
        args.scene_profile,
        scene_geometry,
        args.start_state_source,
    )
    if args.task_profile == 'manipulation':
        errors.extend(initial_joint_state_errors(payload, args.start_state_source))
    if args.grasp_candidate_policy != 'legacy':
        from panda_manipulation.shared_grasp_candidates import native_readback_errors
        errors.extend(native_readback_errors(payload))
    if args.scene_profile == 'gazebo_world':
        try:
            model_inputs = json.loads(
                (output_dir / 'model_inputs.json').read_text()
            )
            errors.extend(model_input_errors(payload, model_inputs))
        except (OSError, ValueError, KeyError, TypeError):
            errors.append('effective model inputs are missing or malformed')
    if return_code != 0:
        errors.append(f'ros2 launch returned {return_code}')
    if errors:
        print('MTC smoke failed: ' + '; '.join(errors), file=sys.stderr)
        return 1
    print(
        'MTC smoke verified: '
        f'{payload["solution_count"]} solution(s), '
        f'{payload["motion_stage_count"]} motion stage(s), '
        f'{float(payload["elapsed_s"]):.3f}s, planning only.'
    )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
