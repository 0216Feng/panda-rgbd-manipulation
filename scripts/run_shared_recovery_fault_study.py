#!/usr/bin/env python3
"""Predeclared source-bound fault coverage study; never a reliability ranking."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import run_gazebo_physics_benchmark as physics

ROOT = physics.REPO_ROOT
CASES = (('normal', None), ('down_8n', 'probe_down_8n_v1'), ('down_16n', 'probe_down_16n_v1'))


def summary_row(label, profile, result, returncode):
    physical = result.get('physical_row', {})
    pipeline = result.get('pipeline_result', {})
    fault = result.get('physical_disturbance_report', {})
    return dict(case=label, profile=profile, runner_returncode=returncode,
                capture_state=result.get('final_state', 'MISSING'), pipeline_state=pipeline.get('final_state'),
                physical_state=physical.get('final_state'), elapsed_s=physical.get('elapsed_s'),
                lift_delta_m=physical.get('lift_delta_m'), place_error_m=physical.get('place_error_m'),
                injection_verified=fault.get('injection_verified'),
                failed_lift_observed=fault.get('measured_failed_lift_observed'),
                recovery_completed=fault.get('recovery_completed'),
                recovery_attempts=len(pipeline.get('payload_recovery_attempts', [])),
                strict_shutdown_verified=result.get('strict_shutdown_verified'), errors=result.get('errors', []))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    if out.exists() or not out.is_relative_to(ROOT/'artifacts/runs'):
        parser.error('choose a new ignored study output directory')
    if subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True).strip():
        parser.error('commit source before the fault study')
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    out.mkdir(parents=True)
    config = dict(schema_version=1, source_commit=commit, study_cases=list(CASES), repetitions=1,
                  study_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  world_sha256=hashlib.sha256(physics.DEFAULT_WORLD_PATH.read_bytes()).hexdigest(),
                  scope='fixed fault coverage probes; no reliability or framework ranking',
                  recovery_thresholds_modified=False)
    (out/'study_config.json').write_text(json.dumps(config, indent=2)+'\n')
    rows = []
    for label, profile in CASES:
        capture = out/label
        command = [sys.executable, str(ROOT/'scripts/run_shared_hand_python_smoke.py'),
                   '--output-dir', str(capture), '--gripper-execution-policy', 'shared_hand_execution_v1',
                   '--payload-contact-policy', 'shared_payload_contacts_v1',
                   '--payload-recovery-policy', 'shared_failed_lift_recovery_v1',
                   '--observe-home-feedback', '--require-clean-shutdown']
        if profile is not None:
            command += ['--recovery-probe-disturbance', '--recovery-disturbance-profile', profile]
        print(f'Starting {label}: {profile or "no disturbance"}', flush=True)
        with (out/(label+'_runner.log')).open('w') as output:
            completed = subprocess.run(command, cwd=ROOT, stdout=output, stderr=subprocess.STDOUT)
        path = capture/'result.json'
        result = json.loads(path.read_text()) if path.exists() else {}
        if result:
            captured = json.loads((capture/'experiment_config.json').read_text())
            if captured['source_commit'] != commit or captured['world_sha256'] != config['world_sha256']:
                raise ValueError('study child source or world drifted')
        row = summary_row(label, profile, result, completed.returncode)
        rows.append(row)
        (out/'study_result.json').write_text(json.dumps(dict(config=config, rows=rows,
            complete=len(rows) == len(CASES), stable_acceptance_completed=False), indent=2, allow_nan=False)+'\n')
        print(json.dumps(row, allow_nan=False), flush=True)
        if not result:
            print('Child did not produce terminal evidence; stop without restarting or skipping it.', flush=True)
            return 2
    return 0 if all(row['capture_state'] == 'SUCCESS' for row in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
