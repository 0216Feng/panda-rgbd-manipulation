#!/usr/bin/env python3
"""One preregistered source/task telemetry probe; no replacement-until-pass."""
import argparse
from contextlib import contextmanager
from pathlib import Path
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'scripts'), str(ROOT/'src/panda_manipulation')]
import run_random_regression as old
from panda_manipulation import calibration_contact_probe as protocol, resumable_experiment as flow
from panda_manipulation import calibration_contact_observer as observer, regression_scene as scene, execution_profiles as profiles
from panda_manipulation.experiment_process import visibility_proof, ownership_scope, owned_processes, run_collector, PauseSignals


@contextmanager
def lease(root):
    import fcntl
    with (root/'writer.lock').open('a+') as stream:
        fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        try: yield
        finally: fcntl.flock(stream.fileno(), fcntl.LOCK_UN)


def declaration(runtime, run_id):
    if runtime.get('dirty') != '': raise ValueError('clean committed source required')
    return protocol.envelope(dict(policy='passive_calibration_contact_probe_v1', runtime=runtime,
        acquisition_plan=protocol.plan(runtime['source_commit'], run_id), recorder_spec=observer.SPEC,
        planned_sources=1, planned_tasks=1, retries=0, qualification_passed=False,
        stable_acceptance_completed=False), 'plan_id')


def task_command(root, frozen):
    unit = frozen['body']['acquisition_plan']['body']['sources'][0]
    command = profiles.command(scene.command('native', unit['scene_id'], root/'task', root/'source/snapshot.json', sys.executable),
                               'native', profiles.FULL_RESET)
    return command + ['--placement-goal-xy', '0.5', '-0.3', '--native-calibration-refresh-policy', 'native_unapplied_suffix_refresh_v1',
        '--calibration-refresh-stress-profile', frozen['body']['acquisition_plan']['body']['stress_profile'], '--observe-calibration-contact']


def execute(root, frozen, signals):
    runtime = frozen['body']['runtime']; commit = runtime['source_commit']; tag = frozen['plan_id']
    if protocol.canonical(old.runtime_identity()) != protocol.canonical(runtime):
        raise ValueError('source/runtime changed; capture refused')
    if owned_processes(tag): raise ValueError('probe descendants still live; no duplicate dispatch')
    acquisition = frozen['body']['acquisition_plan']; unit = acquisition['body']['sources'][0]
    source_command = [sys.executable, 'scripts/capture_controlled_rgbd_snapshot.py', '--output-dir', str(root/'source'),
        '--regression-scene', unit['scene_id'], '--sensor-implementation', 'serialized', '--sensor-binding', 'absolute_sdf',
        '--acquisition-plan-file', str(root/'acquisition_plan.json')]
    for group, command in (('source', source_command), ('task', task_command(root, frozen))):
        if protocol.canonical(old.runtime_identity()) != protocol.canonical(runtime):
            raise ValueError('source/runtime changed before '+group+' dispatch')
        output = root/group
        metadata = root/(group+'_supervision.json')
        if metadata.exists():
            supervision = flow.read(metadata)
        elif output.exists():
            raise ValueError('capture without durable supervision needs an audit, not an automatic rerun')
        else:
            supervision = run_collector(command, ROOT, output, root/(group+'_runner.log'), tag,
                lambda: dict(mode=signals.mode, reason=signals.reason) if signals.mode else None)
            flow.atomic(metadata, supervision)
        if group == 'source':
            verdict = old.grade_source_capture(output, unit, commit, runtime, acquisition_plan=acquisition,
                return_code=supervision['return_code'], acquisition_protocol=protocol)
        else:
            if protocol.canonical(old.runtime_identity()) != protocol.canonical(runtime):
                raise ValueError('source/runtime changed during capture')
            source_grade = flow.read(root/'source_verdict.json')
            verdict = old.reader.grade_capture(output, 'native', commit, old.load_snapshot(root/'source/snapshot.json'),
                return_code=supervision['return_code'], expected_runtime=runtime,
                scene_context=source_grade['input_binding']['context'], execution_profile=profiles.FULL_RESET,
                placement_goal_xy=[.5, -.3], allow_native_refresh=True,
                calibration_stress_profile=acquisition['body']['stress_profile'], allow_calibration_contact=True)
        if supervision['cancelled'] or supervision['cleanup']['forced'] or supervision['cleanup']['remaining']:
            verdict = dict(verdict, passed=False, integrity_verified=False,
                           errors=verdict['errors']+['probe supervision interrupted or forced cleanup'])
        saved = root/(group+'_verdict.json')
        if saved.exists():
            if protocol.canonical(flow.read(saved)) != protocol.canonical(verdict):
                raise ValueError('retained verdict replay changed')
        else: flow.atomic(saved, verdict)
        if not verdict['passed']:
            final = dict(state='HALTED', failed_group=group, verdict=verdict, planned_sources=1, planned_tasks=1,
                recorded_sources=1, recorded_tasks=int(group=='task'), qualification_passed=False, stable_acceptance_completed=False)
            if not (root/'result.json').exists(): flow.atomic(root/'result.json', final)
            print('Probe halted:', group, verdict['errors']); return 1
        if signals.mode and group == 'source':
            print('Paused at source/task boundary; explicit --resume --execute required.'); return 0
    final = dict(state='COMPLETED', planned_sources=1, planned_tasks=1, recorded_sources=1, recorded_tasks=1,
        source_passed=True, task_passed=True, telemetry=flow.read(root/'task/calibration_contact_summary.json'),
        physical_refresh_verified=False, qualification_passed=False, stable_acceptance_completed=False)
    if not (root/'result.json').exists(): flow.atomic(root/'result.json', final)
    elif protocol.canonical(flow.read(root/'result.json')) != protocol.canonical(final):
        raise ValueError('terminal probe result differs')
    print(protocol.canonical(final)); return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--resume', action='store_true')
    args = parser.parse_args(argv); root = args.output_dir.resolve()
    if not root.is_relative_to(ROOT/'artifacts/runs'): parser.error('new ignored run directory required')
    if args.resume:
        frozen = flow.read(root/'plan.json')
        run_id = frozen['body']['acquisition_plan']['body']['run_id']
        if protocol.canonical(frozen) != protocol.canonical(declaration(frozen['body']['runtime'], run_id)):
            raise ValueError('probe declaration changed')
        if flow.read(root/'acquisition_plan.json') != frozen['body']['acquisition_plan']:
            raise ValueError('probe acquisition declaration changed')
    else:
        if root.exists(): parser.error('existing probe requires --resume; never overwrite')
        frozen = declaration(old.runtime_identity(), uuid.uuid4().hex)
        flow.atomic(root/'plan.json', frozen)
        flow.atomic(root/'acquisition_plan.json', frozen['body']['acquisition_plan'])
    if not args.execute:
        print('Declared exactly one fresh source and one Native task; no qualification claim.'); return 0
    proof_path = root/'process_visibility.json'
    proof = visibility_proof(flow.read(proof_path) if proof_path.exists() else None)
    if not proof_path.exists(): flow.atomic(proof_path, proof)
    with lease(root), ownership_scope(proof), PauseSignals() as signals:
        return execute(root, frozen, signals)


if __name__ == '__main__':
    try: raise SystemExit(main())
    except (OSError, ValueError, KeyError, TypeError) as error:
        print('REFUSED:', error, file=sys.stderr); raise SystemExit(2)
