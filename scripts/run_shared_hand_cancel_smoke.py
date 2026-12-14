#!/usr/bin/env python3
"""Owned hand cancellation development probe; a passing probe is a FAILED task."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

import run_gazebo_physics_benchmark as physics
from panda_manipulation.hand_stop_feedback import probe_errors, stop_errors, PROBE_SPEC
from panda_manipulation.shared_hand_execution import POLICY


ROOT = physics.REPO_ROOT


def verify_capture(pipeline, stop, row):
    errors = probe_errors(pipeline)
    errors.extend(stop_errors(stop))
    if isinstance(stop, dict) and isinstance(pipeline, dict):
        records = pipeline.get('shared_hand_cancellations', [])
        commands = pipeline.get('gripper_command_history', [])
        try:
            if (stop.get('probe_errors') != probe_errors(pipeline)
                    or stop.get('pipeline_state') != pipeline['final_state']
                    or stop.get('failure_reason') != pipeline['failure_reason']
                    or stop.get('cancellation_goal_uuid') != records[0]['goal_uuid']
                    or stop.get('command_start_fingers') != commands[0]['points'][0]['positions']
                    or stop.get('errors') != stop_errors(stop)
                    or stop.get('final_state') != ('FAILED' if stop_errors(stop) else 'SUCCESS')):
                errors.append('independent stop report differs from owned pipeline evidence')
        except (TypeError, IndexError, KeyError):
            errors.append('independent stop binding missing')
    if row.get('final_state') != 'FAILED' or row.get('pipeline_state') != 'FAILED':
        errors.append('cancellation task failure was reclassified as physical success')
    if row.get('reason') != 'pick pipeline failed: gripper_open: development hand cancellation probe':
        errors.append('unexpected physical trial failure')
    if not row.get('lifecycle', {}).get('strict_shutdown_verified'):
        errors.append('complete launch shutdown health was not verified')
    return errors


def extract_stop(text):
    reports = []
    for line in text.splitlines():
        if '[hand_stop_feedback_observer]' in line and 'Hand stop feedback: ' in line:
            try:
                reports.append(json.loads(line.split('Hand stop feedback: ', 1)[1]))
            except ValueError:
                continue
    return reports[0] if len(reports) == 1 else {}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    if out.exists() or not out.is_relative_to(ROOT / 'artifacts/runs'):
        parser.error('choose a new ignored artifacts/runs output')
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    if subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True).strip():
        parser.error('commit source before the hand cancellation development capture')
    out.mkdir(parents=True)
    manifest = physics.benchmark_source_manifest()
    for name in ('run_shared_hand_cancel_smoke.py', 'python_execution_lifecycle.py',
                 'run_mtc_gazebo_smoke.py', 'run_mtc_plan_smoke.py', 'check_ros_graph_smoke.py'):
        manifest['files']['scripts/' + name] = hashlib.sha256((ROOT / 'scripts' / name).read_bytes()).hexdigest()
    combined = hashlib.sha256()
    for name, digest in sorted(manifest['files'].items()):
        combined.update(name.encode() + b'\0' + digest.encode() + b'\n')
    manifest.update(sha256=combined.hexdigest(), source_commit=commit)
    def write(name, data):
        (out / name).write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
    write('source_manifest.json', manifest)
    shutil.copyfile(physics.DEFAULT_WORLD_PATH, out / 'world.sdf')
    config = dict(scope='single development cancellation probe, not formal fault acceptance',
                  source_commit=commit, source_sha256=manifest['sha256'], timeout_s=180,
                  planner='RRTConnectkConfigDefault', grasp_candidate_policy='shared_palm_v1',
                  gripper_command_policy='shared_hand_goals_v1', gripper_execution_policy=POLICY,
                  world_sha256=hashlib.sha256((out / 'world.sdf').read_bytes()).hexdigest(),
                  probe_trigger=PROBE_SPEC, ack_wait_s=5., terminal_wait_s=5.,
                  stop_window_s=1., maximum_stop_window_s=2., hold_after_result_s=2.,
                  require_clean_shutdown=True, gazebo_server_backend='native',
                  expected_pipeline_state='FAILED', task_failure_promoted=False)
    write('experiment_config.json', config)
    row = physics.run_trial(1, 180, out, world_path=out / 'world.sdf',
                            planner_id='RRTConnectkConfigDefault', perception_mode='rgbd',
                            loaded_path_precheck=True, grasp_candidate_policy='shared_palm_v1',
                            gripper_command_policy='shared_hand_goals_v1', gripper_execution_policy=POLICY,
                            require_clean_shutdown=True, probe_hand_cancellation=True,
                            hold_after_result_s=2.)
    text = (out / 'trial_001.log').read_text()
    statuses = [status for line in text.splitlines()
                if (status := physics.parse_pipeline_status(line)) is not None]
    pipeline = next((s for s in reversed(statuses) if s.get('final_state') in ('SUCCESS', 'FAILED')), {})
    stop = extract_stop(text)
    errors = verify_capture(pipeline, stop, row)
    result = dict(final_state='FAILED' if errors else 'SUCCESS', errors=errors,
                  scope=config['scope'], physical_row=row, pipeline_result=pipeline,
                  independent_stop_feedback=stop, task_failure_promoted=False,
                  formal_fault_acceptance_completed=False)
    write('result.json', result)
    print(json.dumps(dict(final_state=result['final_state'], errors=errors,
                         pipeline_state=pipeline.get('final_state'),
                         physical_trial_state=row['final_state'],
                         independent_stop_state=stop.get('final_state'),
                         strict_shutdown_verified=row.get('lifecycle', {}).get('strict_shutdown_verified'))))
    return 1 if errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
