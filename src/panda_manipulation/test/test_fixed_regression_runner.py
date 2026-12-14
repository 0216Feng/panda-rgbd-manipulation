"""Offline scheduling and forensic replay tests, never physical cohort evidence."""
from copy import deepcopy
import csv
import gzip
import io
import json
from pathlib import Path
import sys
import pytest
from archived_inputs import original as private_fixture
from panda_manipulation import fixed_regression as fixed
from panda_manipulation.owned_execution_identity import ROLES, execution_files, validate_identity

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import run_fixed_regression as runner


def snapshot():
    # The scheduler consumes these two frozen identities only. No captured pose is distributed.
    import os
    if os.environ.get('PANDA_REPLAY_BASELINES'):
        return json.loads(private_fixture('full_probe_recovery_20261014/input_source/snapshot.json').read_text())
    if not runner.DEFAULT_SNAPSHOT.exists():
        return dict(snapshot_id=fixed.SPEC['fixed_snapshot_id'],body=dict(world_sha256=fixed.SPEC['fixed_world_sha256']))
    return json.loads(runner.DEFAULT_SNAPSHOT.read_text())


def frozen():
    return fixed.plan('a' * 40, snapshot(), fixed.SPEC['fixed_world_sha256'])


def verdict(passed=True, integrity=True, controller=False):
    return dict(passed=passed, controller_failure=controller, integrity_verified=integrity,
                task_terminal_verified=True, errors=[], elapsed_s=100.,
                metrics=dict(lift_delta_m=.1, place_error_m=.01, final_tilt_deg=1.))


def drive(*, outcome=None, identities=None):
    plan = frozen(); journal = fixed.initial_journal(plan); calls = []; retained = []
    values = iter(identities) if identities is not None else None
    report, halt = fixed.execute(plan, journal, identity=lambda: next(values) if values is not None else 'same',
        frozen_identity='same', invoke=lambda case: calls.append(deepcopy(case)) or 0,
        grade=outcome or (lambda case, code: verdict()), persist=lambda rows, reason: retained.append((deepcopy(rows), reason)))
    return journal, report, halt, calls, retained


def test_dispatches_exact_counterbalanced_twenty_cases_and_never_claims_full_release():
    journal, report, halt, calls, retained = drive()
    assert calls == fixed.matrix('fixed') and len(calls) == 20 and halt is None
    assert all(row['gate'] == 'PASS' for row in report['backends'].values())
    assert report['stable_acceptance_completed'] is False
    assert sum(sum(row['status'] == 'RUNNING' for row in state) for state, _ in retained) == 20
    assert len({case['case_id'] for case in calls}) == 20


def test_retains_clean_failed_trial_without_replacement_and_preserves_planned_denominator():
    journal, report, halt, calls, _ = drive(outcome=lambda case, code: verdict(passed=case['case_id'] != fixed.matrix('fixed')[0]['case_id']))
    assert len(calls) == 20 and report['backends']['native']['successes'] == 9 and halt is None
    assert report['metrics_all_finite_attempts']['native']['elapsed_s']['valid_n'] == 10


@pytest.mark.parametrize('fault', ['integrity', 'controller', 'malformed'])
def test_integrity_halts_but_controller_failure_cannot_be_hidden_by_green_task(fault):
    outcome = (lambda case, code: None) if fault == 'malformed' else (
        lambda case, code: verdict(integrity=fault != 'integrity', controller=fault == 'controller'))
    journal, report, halt, calls, _ = drive(outcome=outcome)
    if fault == 'controller':
        assert len(calls) == 20 and halt is None
        assert all(row['gate'] == 'FAIL' for row in report['backends'].values())
        assert not any(row['verdict']['passed'] for row in journal)
    else:
        assert len(calls) == 1 and halt and report['unrun'] == 19
        assert all(row['gate'] == 'INCOMPLETE' for row in report['backends'].values())


@pytest.mark.parametrize('identities,dispatched', [(['changed'], 0), (['same', 'changed'], 1), (['same', 'same', 'changed'], 1)])
def test_source_or_runtime_change_stops_at_original_case_without_rescheduling(identities, dispatched):
    journal, report, halt, calls, _ = drive(identities=identities)
    assert len(calls) == dispatched and halt and report['unrun'] == 20 - dispatched
    assert all(row['gate'] == 'INCOMPLETE' for row in report['backends'].values())


def test_no_resume_unknown_case_or_plan_mutation_and_reports_include_unrun():
    plan = frozen(); journal = fixed.initial_journal(plan)
    csv_text, markdown = fixed.reports(journal)
    assert len(list(csv.DictReader(io.StringIO(csv_text)))) == 20
    assert 'INCOMPLETE' in markdown and 'N/A' in markdown and fixed.summary(journal)['recorded'] == 0
    journal[0]['status'] = 'RUNNING'
    with pytest.raises(ValueError):
        fixed.execute(plan, journal, identity=lambda: None, frozen_identity=None, invoke=lambda case: 0,
                      grade=lambda case, code: verdict(), persist=lambda *args: None)
    plan['body']['cases'].reverse()
    with pytest.raises(ValueError):fixed.initial_journal(plan)
    with pytest.raises(ValueError):fixed.command(dict(case_id='unregistered'), '/tmp/out', '/tmp/snapshot', 'python3')


@pytest.mark.parametrize('backend', ['native', 'python'])
def test_real_command_factory_uses_complete_shared_profile_and_no_debugger_or_trial_override(backend):
    case = next(case for case in fixed.matrix('fixed') if case['backend'] == backend)
    command = fixed.command(case, '/tmp/case', '/tmp/snapshot', '/usr/bin/python3')
    assert command[1] == ('scripts/run_mtc_gazebo_smoke.py' if backend == 'native' else 'scripts/run_shared_hand_python_smoke.py')
    assert command[command.index('--timeout-s') + 1] == '240'
    assert '--observe-home-feedback' in command and '--owned-execute-trajectory' in command
    assert not any('debug' in argument or 'attach-gazebo' in argument for argument in command)


@pytest.mark.parametrize('metric,value', [('lift_delta_m', .049), ('place_error_m', .051), ('final_tilt_deg', 15.01),
                                         ('lift_delta_m', float('nan')), ('place_error_m', True), ('elapsed_s', 240.001)])
def test_physical_thresholds_remain_frozen_and_nonfinite_or_boolean_data_cannot_pass(metric, value):
    physical = dict(final_state='SUCCESS', pipeline_state='SUCCESS', lift_delta_m=.1, place_error_m=.01, final_tilt_deg=0.)
    elapsed = value if metric == 'elapsed_s' else 100.
    if metric != 'elapsed_s':physical[metric] = value
    assert fixed.physical_errors(physical, elapsed)


def physical_fixture(native):
    value=dict(final_state='SUCCESS',pipeline_state='SUCCESS',max_z=.86,
        lift_delta_m=.1,place_error_m=0.,final_tilt_deg=0.)
    if native:value.update(initial_pose=[.52,0.,.76],final_pose=[.45,-.08,.76])
    else:value.update(initial_x=.52,initial_y=0.,initial_z=.76,final_x=.45,final_y=-.08,final_z=.76)
    return value


@pytest.mark.parametrize('native',(False,True))
def test_physical_arithmetic_accepts_only_available_consistent_values(native):
    assert fixed.physical_arithmetic_errors(physical_fixture(native),native)==[]


@pytest.mark.parametrize('native',(False,True))
@pytest.mark.parametrize('field',('max_z','lift_delta_m','place_error_m'))
@pytest.mark.parametrize('bad',(None,float('nan'),float('inf'),-float('inf'),True,'0.1'))
def test_physical_arithmetic_rejects_nullable_or_nonfinite_metrics_without_filling(native,field,bad):
    value=physical_fixture(native);value.update(final_state='FAILED',pipeline_state='FAILED')
    value[field]=bad;before=deepcopy(value)
    errors=fixed.physical_arithmetic_errors(value,native)
    assert errors==['physical replay: raw maximum height or terminal metrics unavailable/nonfinite']
    assert value.keys()==before.keys() and value[field] is bad
    assert fixed.physical_errors(value,100.)


@pytest.mark.parametrize('native',(False,True))
@pytest.mark.parametrize('field',('max_z','lift_delta_m','place_error_m'))
def test_missing_raw_physical_scalar_still_fails_arithmetic_replay(native,field):
    value=physical_fixture(native);del value[field]
    assert fixed.physical_arithmetic_errors(value,native)


def unpack(source, target):
    target.mkdir()
    for path in source.rglob('*'):
        if not path.is_file():continue
        relative = path.relative_to(source)
        destination = target / (str(relative)[:-3] if path.suffix == '.gz' else relative)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(gzip.decompress(path.read_bytes()) if path.suffix == '.gz' else path.read_bytes())
    return target


def put(path, value):path.write_text(json.dumps(value, allow_nan=False))


@pytest.fixture(params=['native', 'python'])
def synthetic_capture(request, tmp_path):
    """Mutated unit fixture only; never published as a new physical observation."""
    backend = request.param
    source = (private_fixture('command_clearance_20261015/captures/native_normal') if backend == 'native' else
              private_fixture('gazebo_exit_diagnostics_20261016/post_stop_attach/captures/python_attach_01'))
    base = unpack(source, tmp_path / 'fixture')
    config = runner.read(base / 'experiment_config.json'); result = runner.read(base / 'result.json')
    config['debugger_observer_interference'] = False
    config['attach_gazebo_on_shutdown'] = False
    result['debugger_observer_interference'] = False
    identity = dict(schema_version=1, files={role: dict(path='fixture/' + role, sha256='a' * 64) for role in ROLES})
    config['owned_execution_files_before'] = identity
    result.update(owned_execution_files_after=identity, owned_execution_files_unchanged=True)
    log = base / ('launch.log' if backend == 'native' else 'trial_001.log')
    log.write_text('\n'.join(line for line in log.read_text().splitlines() if 'PANDA_GAZEBO_ATTACHABLE ' not in line) + '\n')
    put(base / 'experiment_config.json', config); put(base / 'result.json', result)
    return base, backend, config['source_commit']


def grade_fixture(fixture, **kwargs):
    base, backend, commit = fixture
    return runner.grade_capture(base, backend, commit, snapshot(), source_check=lambda *args: None, **kwargs)


@pytest.mark.parametrize('flag',['ompl_pre_place_diagnostic','direct_place_diagnostic'])
def test_explicit_route_diagnostic_cannot_qualify_a_normal_cohort_even_when_task_passed(synthetic_capture,flag):
    assert grade_fixture(synthetic_capture)['passed']
    base,_,_=synthetic_capture
    config=runner.read(base/'experiment_config.json');config[flag]=True
    put(base/'experiment_config.json',config)
    verdict=grade_fixture(synthetic_capture)
    assert not verdict['passed'] and not verdict['integrity_verified']
    assert any('instrumented/fault capture' in error for error in verdict['errors'])


@pytest.mark.parametrize('marker', ['profile', 'sdk_map'])
def test_controller_clock_diagnostic_is_excluded_from_formal_capture(synthetic_capture, marker):
    assert grade_fixture(synthetic_capture)['passed']
    base, _, _ = synthetic_capture
    if marker == 'profile':
        path = base / 'experiment_config.json'
        data = runner.read(path)
        data['controller_clock_diagnostic'] = {'qualification': False}
    else:
        path = base / 'result.json'
        data = runner.read(path)
        data['selected_sensor_runtime'] = {'observed_sdk': {'diagnostic_maps': {}}}
    put(path, data)
    verdict = grade_fixture(synthetic_capture)
    assert not verdict['passed'] and not verdict['integrity_verified']
    assert 'controller clock overlay diagnostic cannot qualify a formal cohort' in verdict['errors']


def test_experimental_margin_cannot_qualify_a_normal_cohort(synthetic_capture):
    assert grade_fixture(synthetic_capture)['passed']
    base,_,_=synthetic_capture
    config=runner.read(base/'experiment_config.json');config['loaded_placement_margin_policy']='hand_payload_goal_margin_5mm_v1'
    put(base/'experiment_config.json',config)
    verdict=grade_fixture(synthetic_capture)
    assert not verdict['passed'] and any('experimental placement margin' in e for e in verdict['errors'])


def test_experimental_settling_cannot_qualify_the_frozen_cohort(synthetic_capture):
    assert grade_fixture(synthetic_capture)['passed']
    base,_,_=synthetic_capture
    config=runner.read(base/'experiment_config.json');config['payload_settling_policy']='shared_payload_settling_reset_v2'
    put(base/'experiment_config.json',config)
    verdict=grade_fixture(synthetic_capture)
    assert not verdict['passed'] and any('experimental settling reset' in e for e in verdict['errors'])


def test_settling_fault_cannot_be_reported_as_a_nominal_frozen_capture(synthetic_capture):
    base,_,_=synthetic_capture
    config=runner.read(base/'experiment_config.json');config['settling_disturbance_profile']='settling_x025n_050ms_v1'
    put(base/'experiment_config.json',config)
    verdict=grade_fixture(synthetic_capture)
    assert not verdict['passed'] and any('settling physical disturbance' in e for e in verdict['errors'])


def test_new_native_raw_and_sanitized_log_proofs_cannot_hide_changed_archive(synthetic_capture):
    from panda_manipulation.capture_log import POLICY
    from hashlib import sha256
    import run_mtc_plan_smoke as planning
    base,backend,_=synthetic_capture
    if backend!='native':
        assert grade_fixture(synthetic_capture)['passed']
        return
    config=runner.read(base/'experiment_config.json');result=runner.read(base/'result.json')
    raw=(base/'launch.log').read_bytes();(base/'launch_raw.log').write_bytes(raw)
    normalized=planning.sanitize_output(raw.decode())
    (base/'launch.log').write_text(normalized)
    digest=sha256(raw).hexdigest()
    config['capture_log_policy']=POLICY
    result['capture_log']=dict(policy=POLICY,verified=True,errors=[],retries_added=0,filesystem_type='ext4',
        writer_group_closed=True,writer_stream_closed=True,copy_after_close=True,temporary_removed=True,
        bytes=len(raw),hot_log_sha256=digest,archive_sha256=digest)
    result['native_log_normalization']=dict(policy='native_launch_log_sanitization_v1',raw_file='launch_raw.log',normalized_file='launch.log',
        raw_sha256=digest,normalized_sha256=sha256(normalized.encode()).hexdigest())
    put(base/'experiment_config.json',config);put(base/'result.json',result)
    assert grade_fixture(synthetic_capture)['passed']
    for fault in ('raw','sanitized','copy_proof','normalization'):
        changed=deepcopy(result)
        if fault=='raw':(base/'launch_raw.log').write_bytes(raw+b'changed')
        elif fault=='sanitized':(base/'launch.log').write_text(normalized+'changed')
        elif fault=='copy_proof':changed['capture_log']['copy_after_close']=False
        else:changed['native_log_normalization']['raw_sha256']='b'*64
        put(base/'result.json',changed)
        value=grade_fixture(synthetic_capture)
        assert not value['passed'] and not value['integrity_verified'],(fault,value['errors'])
        (base/'launch_raw.log').write_bytes(raw);(base/'launch.log').write_text(normalized);put(base/'result.json',result)


def test_actual_policy_readers_and_measurements_replay_in_synthetic_healthy_fixture(synthetic_capture):
    result = grade_fixture(synthetic_capture, return_code=0)
    assert result['passed'], result['errors']
    assert result['integrity_verified'] and result['task_terminal_verified'] and result['evidence_files_sha256']


@pytest.mark.parametrize('fault', ['source', 'debugger', 'snapshot', 'shutdown', 'health_relabel', 'terminal', 'runtime', 'exit', 'metric', 'metric_relabel'])
def test_replay_rejects_unqualified_or_relabelled_evidence(synthetic_capture, fault):
    base, backend, commit = synthetic_capture
    config = runner.read(base / 'experiment_config.json'); result = runner.read(base / 'result.json')
    if fault == 'source':
        check = lambda *args: (_ for _ in ()).throw(ValueError('source differs'))
        grade = runner.grade_capture(base, backend, commit, snapshot(), source_check=check)
    else:
        if fault == 'debugger':config['debugger_observer_interference'] = True
        elif fault == 'snapshot':config['controlled_target_snapshot']['snapshot_id'] = 'wrong'
        elif fault == 'shutdown':
            cleanup = runner.read(base / 'cleanup.json'); cleanup['gazebo_stop_service']['clean_exit_observed'] = False; put(base / 'cleanup.json', cleanup)
        elif fault == 'health_relabel':
            health = runner.read(base / 'shutdown_health.json'); health['started_nodes'] = []; put(base / 'shutdown_health.json', health)
        elif fault == 'terminal':result['native_result' if backend == 'native' else 'pipeline_result']['final_state'] = 'WAITING'
        elif fault == 'runtime':result['owned_execution_files_after']['files']['gazebo_sdk']['sha256'] = 'b' * 64
        elif fault == 'metric':result['physical_validation' if backend == 'native' else 'physical_row']['place_error_m'] = .2
        elif fault == 'metric_relabel':
            physical = result['physical_validation' if backend == 'native' else 'physical_row']
            if backend == 'native':physical['final_pose'][0] += .2
            else:physical['final_x'] += .2
        put(base / 'experiment_config.json', config); put(base / 'result.json', result)
        grade = grade_fixture(synthetic_capture, return_code=7 if fault == 'exit' else 0)
    assert not grade['passed'] and grade['errors']


def test_minimal_owned_file_identity_binds_both_copies_plugin_sdk_and_interpreter(tmp_path):
    root = tmp_path / 'repo'; sdk = tmp_path / 'sdk'; python = tmp_path / 'python'
    for path in (root / 'build/panda_manipulation_cpp/libowned_execute_capability.so',
                 root / 'install/panda_manipulation_cpp/lib/libowned_execute_capability.so',
                 root / 'install/panda_manipulation_cpp/share/panda_manipulation_cpp/owned_execute_plugin.xml', sdk, python):
        path.parent.mkdir(parents=True, exist_ok=True); path.write_text(path.name)
    before = execution_files(root, sdk=sdk, executable=python)
    assert validate_identity(before) == before and set(before['files']) == ROLES
    sdk.write_text('changed')
    assert execution_files(root, sdk=sdk, executable=python) != before
    with pytest.raises(ValueError):validate_identity(dict(schema_version=1, files={}))


@pytest.mark.parametrize('fault', ['none', 'digest', 'source', 'coverage', 'blob', 'worktree_bytes'])
def test_source_manifest_verification_checks_actual_git_bytes_and_coverage(monkeypatch, fault):
    from hashlib import sha256
    import run_gazebo_physics_benchmark as physics
    path = 'scripts/run_gazebo_physics_benchmark.py'
    commit = runner.git('rev-parse', 'HEAD')
    committed = runner.subprocess.check_output(runner.GIT + ['show', commit + ':' + path], cwd=ROOT)
    value = sha256(committed + (b'\n# synthetic worktree drift\n' if fault == 'worktree_bytes' else b'')).hexdigest()
    files = {path: value if fault != 'blob' else 'f' * 64}
    digest = sha256((path + '\0' + files[path] + '\n').encode()).hexdigest()
    manifest = dict(files=files, sha256=digest)
    config = dict(source_commit=commit, source_sha256=digest)
    monkeypatch.setattr(physics, 'benchmark_source_manifest', lambda: dict(files={path: value, **({'missing.py': value} if fault == 'coverage' else {})}))
    if fault == 'digest':manifest['sha256'] = '0' * 64
    if fault == 'source':config['source_commit'] = 'b' * 40
    if fault == 'none':runner.verify_source(manifest, config, commit)
    else:
        with pytest.raises(ValueError):runner.verify_source(manifest, config, commit)


@pytest.mark.parametrize('event', [dict(event='arm_controller_result', action_status=6, error_code=-4),
                                 dict(event='hand_controller_result', action_status=6, error_code=-5)])
def test_prior_structured_controller_failure_is_not_hidden_by_later_success(event):
    assert fixed.controller_failure(dict(final_state='SUCCESS', execution_events=[event]), '')


def test_controller_verified_and_planning_failed_in_different_json_fields_are_not_an_abort():
    payload=dict(gripper_command_history=[dict(reason='controller and endpoint verified',success=True)],
        failure_reason='direct-place candidate validation failed: fraction=0.870, required=1.000, moveit_error_code=1')
    log='[pick_plan_pipeline-18] [ERROR] [gazebo_pick_pipeline]: '+json.dumps(payload)
    task=dict(final_state='FAILED',arm_action_deadline_events=[dict(outcome='SUCCESS')])
    assert not fixed.controller_failure(task,log)
    assert task['final_state']=='FAILED'


@pytest.mark.parametrize('message',['Controller panda_arm_controller failed',
    'State tolerances failed for joint 0','Aborted due to path tolerance violation',
    'Failed to execute trajectory'])
@pytest.mark.parametrize('encoding',['plain','json_value','json_key','invalid_json'])
def test_genuine_controller_failure_messages_remain_failures_in_all_log_encodings(message,encoding):
    if encoding=='plain':line=message
    elif encoding=='json_value':line=json.dumps(dict(message=message))
    elif encoding=='json_key':line=json.dumps({message:True})
    else:line='{invalid '+message
    log='[gazebo-1] [ERROR] [controller]: '+line
    assert fixed.controller_failure(dict(final_state='SUCCESS'),log)


@pytest.mark.parametrize('mode', ['plan', 'missing_qualification', 'failed_qualification', 'synthetic_complete', 'inspection_failure'])
def test_cli_defaults_to_no_launch_and_requires_qualification_before_any_dispatch(tmp_path, monkeypatch, mode):
    from types import SimpleNamespace
    root = tmp_path / 'repo'; (root / 'docs').mkdir(parents=True)
    put(root / 'docs/regression_cohorts_v1.json', fixed.protocol_manifest())
    monkeypatch.setattr(runner, 'ROOT', root)
    if not runner.DEFAULT_SNAPSHOT.exists():
        monkeypatch.setattr(runner, 'load_snapshot', lambda *args, **kwargs: snapshot())
    monkeypatch.setattr(runner, 'git', lambda *args: 'a' * 40 if args[0] == 'rev-parse' else '')
    calls = []
    def child(command, **kwargs):
        calls.append(command)
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(runner.subprocess, 'run', child)
    def identity():
        if mode == 'inspection_failure':raise LookupError('missing SDK package')
        return dict(source_commit='a' * 40, dirty='')
    monkeypatch.setattr(runner, 'runtime_identity', identity)
    monkeypatch.setattr(runner, 'grade_capture', lambda *args, **kwargs: verdict(passed=mode == 'synthetic_complete'))
    output = root / 'artifacts/runs/cli'
    arguments = ['--output-dir', str(output)]
    if mode != 'plan':arguments += ['--execute']
    if mode in ('failed_qualification', 'synthetic_complete', 'inspection_failure'):
        arguments += ['--readiness-native', str(tmp_path / 'native'), '--readiness-python', str(tmp_path / 'python')]
    assert runner.main(arguments) == (0 if mode in ('plan', 'synthetic_complete') else 2)
    report = runner.read(output / 'summary.json')
    assert len(calls) == (20 if mode == 'synthetic_complete' else 0)
    assert report['unrun'] == (0 if mode == 'synthetic_complete' else 20)
    assert report['stable_acceptance_completed'] is False
    if mode == 'inspection_failure':assert 'LookupError' in report['halt_reason']
    with pytest.raises(SystemExit):runner.main(arguments)


@pytest.mark.parametrize('stage', ['before', 'after', 'invoke', 'grade'])
def test_inspector_and_dependency_exceptions_are_retained_and_never_dispatch_next_case(stage):
    import subprocess
    plan = frozen(); journal = fixed.initial_journal(plan); calls = []; inspections = []
    def error():raise subprocess.CalledProcessError(1, ['fixture-inspector'])
    def identity():
        inspections.append(1)
        if stage == 'before' or stage == 'after' and len(inspections) == 2:error()
        return 'same'
    def invoke(case):
        calls.append(case)
        if stage == 'invoke':error()
        return 0
    def grade(case, code):
        if stage == 'grade':error()
        return verdict()
    report, halt = fixed.execute(plan, journal, identity=identity, frozen_identity='same',
        invoke=invoke, grade=grade, persist=lambda *args: None)
    assert halt and len(calls) == (0 if stage == 'before' else 1)
    assert report['unrun'] == (20 if stage == 'before' else 19)
    assert all(row['gate'] == 'INCOMPLETE' for row in report['backends'].values())


def test_historical_failed_capture_keeps_original_verdict_when_current_source_rejects_it(tmp_path):
    base = unpack(private_fixture('command_clearance_20261015/captures/python_normal'), tmp_path / 'old')
    result = runner.grade_capture(base, 'python', 'a' * 40, snapshot())
    assert result['original_capture_state'] == 'FAILED' and not result['passed']
    assert result['original_capture_errors'] == ['complete launch shutdown health was not verified']
    assert not result['integrity_verified']
