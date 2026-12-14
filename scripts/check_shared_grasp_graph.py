#!/usr/bin/env python3
"""Check installed ROS candidate publication, not planning or physics acceptance."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time

from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3
from panda_manipulation.shared_grasp_candidates import POLICY, shared_payload, validate_shared_payload
from run_gazebo_physics_benchmark import benchmark_source_manifest, isolated_trial_environment
from run_mtc_gazebo_smoke import stop_owned_group


ROOT = Path(__file__).resolve().parents[1]


def generator_command(prefix):
    executable = Path(prefix) / 'lib/panda_manipulation/grasp_pose_generator'
    if not executable.is_file():
        raise ValueError('installed grasp generator executable missing')
    return [str(executable), '--ros-args', '-p', f'grasp_candidate_policy:={POLICY}',
            '-p', 'place_x:=0.45', '-p', 'place_y:=-0.08']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    if out.exists() or not out.is_relative_to(ROOT / 'artifacts/runs'):
        parser.error('choose a new ignored artifacts/runs directory')
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    if subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True).strip():
        parser.error('commit source before the installed graph capture')
    out.mkdir(parents=True)
    environment = isolated_trial_environment(24)
    import os
    os.environ.update({key: environment[key] for key in ('ROS_DOMAIN_ID', 'GZ_PARTITION')})
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import PoseStamped, PoseArray
    from std_msgs.msg import String
    manifest = benchmark_source_manifest()
    manifest['files']['scripts/check_shared_grasp_graph.py'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    manifest['files']['scripts/run_mtc_gazebo_smoke.py'] = hashlib.sha256(
        (ROOT / 'scripts/run_mtc_gazebo_smoke.py').read_bytes()).hexdigest()
    combined = hashlib.sha256()
    for name, digest in sorted(manifest['files'].items()):
        combined.update(name.encode() + b'\0' + digest.encode() + b'\n')
    manifest.update(sha256=combined.hexdigest(), source_commit=commit)
    (out / 'source_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    expected = shared_payload(
        PoseSpec('panda_link0', Vector3(.52, 0., .04), Quaternion(1., 0., 0., 0.)),
        PoseSpec('panda_link0', Vector3(.45, -.08, .041), Quaternion(0., 0., 0., 1.)))
    rclpy.init()
    node = rclpy.create_node('shared_grasp_graph_probe')
    publisher = node.create_publisher(PoseStamped, '/detected_object_pose', 10)
    observed, arrays, errors = [], [], []

    def candidates(message):
        try:
            payload = json.loads(message.data)
            validate_shared_payload(payload)
            if payload != expected:
                raise ValueError('installed generated payload differs')
            observed.append(payload)
        except (ValueError, TypeError) as error:
            errors.append(str(error))

    def poses(message):
        arrays.append({'frame_id': message.header.frame_id, 'poses': [
            {'position': [p.position.x, p.position.y, p.position.z],
             'orientation': [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]}
            for p in message.poses]})

    node.create_subscription(String, '/grasp_candidates', candidates, 10)
    node.create_subscription(PoseArray, '/grasp_candidate_poses', poses, 10)
    # Direct installed entry points own SIGINT; ros2 run can leave its child live.
    command = generator_command(get_package_prefix('panda_manipulation'))
    cleanup = {}
    with (out / 'node.log').open('w') as stream:
        process = subprocess.Popen(command, env=environment, stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline and process.poll() is None and not (len(observed) >= 2 and len(arrays) >= 2):
                message = PoseStamped()
                message.header.frame_id = 'panda_link0'
                message.header.stamp = node.get_clock().now().to_msg()
                message.pose.position.x, message.pose.position.z = .52, .04
                message.pose.orientation.x = 1.
                publisher.publish(message)
                rclpy.spin_once(node, timeout_sec=.2)
        finally:
            try:
                cleanup = stop_owned_group(process, 5)
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
    if len(observed) < 2 or len(arrays) < 2 or process.returncode != 0:
        errors.append('installed publications or clean node exit missing')
    if not cleanup.get('graceful_launch_exit') or cleanup.get('residual_owned_group'):
        errors.append('installed node did not exit gracefully without residual processes')
    wanted = [{'position': [c['grasp_pose']['position'][axis] for axis in ('x', 'y', 'z')],
               'orientation': [c['grasp_pose']['orientation'][axis] for axis in ('x', 'y', 'z', 'w')]}
              for c in expected['candidates']]
    if any(array['frame_id'] != 'panda_link0' or array['poses'] != wanted for array in arrays):
        errors.append('installed visual pose array differs from the contract')
    result = dict(final_state='FAILED' if errors else 'SUCCESS', errors=errors, policy=POLICY,
                  candidate_count=24, observed_messages=len(observed), observed_pose_arrays=len(arrays),
                  expected_payload=expected, observed_payload=observed[-1] if observed else None,
                  cleanup=cleanup,
                  planning_verified=False, physical_execution_verified=False)
    (out / 'result.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(json.dumps({key: value for key, value in result.items() if not key.endswith('payload')}))
    return 1 if errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
