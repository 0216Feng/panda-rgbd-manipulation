#!/usr/bin/env python3
"""Predeclared complete-task source fault matrix; failures are never task success."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import run_gazebo_physics_benchmark as physics
from run_conditioning_single_copy import read_build_profile
from run_mtc_gazebo_smoke import bind_native_build_binary

ROOT = physics.REPO_ROOT
CASES = ('positive', 'source_absent_v1', 'source_timeout_v1', 'source_diff_v1', 'source_acm_v1')
TARGETS = ('mtc_manipulation_smoke', 'recovery_admission_audit', 'native_source_fault_fixture')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    if out.exists() or not out.is_relative_to(ROOT/'artifacts/runs'):
        parser.error('choose a new ignored study directory')
    git = ['git', '-c', f'safe.directory={ROOT}']
    if subprocess.check_output(git+['status', '--porcelain'], cwd=ROOT, text=True).strip():
        parser.error('commit the source before starting this matrix')
    commit = subprocess.check_output(git+['rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    build = bind_native_build_binary(read_build_profile(target_names=TARGETS))
    config = dict(source_commit=commit, cases=list(CASES), repetitions=1, timeout_s=240,
                  study_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  scope='five complete-task development captures, not repeated stable safety acceptance',
                  physical_failure_promoted=False, build_before=build)
    out.mkdir(parents=True)
    (out/'study_config.json').write_text(json.dumps(config, indent=2, allow_nan=False)+'\n')
    rows = []
    for case in CASES:
        command = [sys.executable, str(ROOT/'scripts/run_mtc_gazebo_smoke.py'), '--output-dir', str(out/case),
                   '--native-services', '--require-clean-shutdown', '--observe-home-feedback',
                   '--grasp-candidate-policy', 'shared_palm_v1', '--gripper-command-policy', 'shared_hand_goals_v1',
                   '--gripper-execution-policy', 'shared_hand_execution_v1', '--verify-execution-scene',
                   '--payload-contact-policy', 'shared_payload_contacts_v1',
                   '--native-lift-probe-policy', 'native_measured_lift_probe_v1',
                   '--native-recovery-policy', 'native_failed_lift_recovery_v1',
                   '--native-probe-force-profile', 'probe_down_8n_v1', '--timeout-s', '240']
        if case != 'positive':
            command += ['--native-source-fault-profile', case]
        print(f'Starting {case} in a fresh world...', flush=True)
        with (out/(case+'_runner.log')).open('w') as log:
            completed = subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        path = out/case/'result.json'
        result = json.loads(path.read_text()) if path.is_file() else {}
        if result:
            child = json.loads((out/case/'experiment_config.json').read_text())
            if child['source_commit'] != commit:
                raise ValueError('child source drifted')
            subset = dict(build, targets={k: build['targets'][k] for k in child['build_profile_before']['targets']})
            if child['build_profile_before'] != subset or result['build_profile_after'] != subset:
                raise ValueError('child did not use the frozen executable profiles')
        rows.append(dict(case=case, runner_returncode=completed.returncode,
                         capture_state=result.get('final_state', 'MISSING'),
                         task_state=result.get('native_result', {}).get('final_state'),
                         physical_state=result.get('physical_execution_state'), errors=result.get('errors', [])))
        (out/'study_result.json').write_text(json.dumps(dict(config=config, rows=rows,
            complete=len(rows)==len(CASES), stable_acceptance_completed=False), indent=2, allow_nan=False)+'\n')
        print(json.dumps(rows[-1], allow_nan=False), flush=True)
        if not result:
            print('Missing terminal evidence; stop without restarting or replacing the capture.', flush=True)
            return 2
    after = bind_native_build_binary(read_build_profile(target_names=TARGETS))
    if after != build:
        raise ValueError('study build profile drifted')
    return 0 if all(row['capture_state']=='SUCCESS' for row in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
