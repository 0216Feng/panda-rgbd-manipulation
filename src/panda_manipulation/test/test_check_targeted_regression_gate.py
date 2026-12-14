"""Synthetic receipts for the ordering gate, not physical evidence."""

from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts' / 'diagnostics'))
import check_targeted_regression_gate as gate


def put(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, sort_keys=True), encoding='utf-8')


@pytest.fixture
def campaign(tmp_path):
    plan = dict(policy=gate.POLICY, source_commit='a'*40, runtime_sha256='b'*64, world_sha256='c'*64,
        checks=dict(cold_scene='python', descent_clock='python', native_admission='native'), previous_snapshot_ids=['d'*64])
    path = tmp_path/'plan.json'
    put(path, plan)
    seal = gate.digest(path)
    evidence = tmp_path/'evidence'

    def write(stage, slot, kind, target, option, **changes):
        raw = Path('raw')/stage/f'{slot}.json'
        put(evidence/raw, dict(trial=slot, stage=stage))
        common = dict(source_commit=plan['source_commit'], runtime_sha256=plan['runtime_sha256'], plan_sha256=seal,
            batch=stage, slot=slot, kind=kind, attempt=1, independently_verified=True, passed=True,
            raw_artifact={'path': raw.as_posix(), 'sha256': gate.digest(evidence/raw)})
        if kind == 'control':
            common.update(check=target, backend=plan['checks'][target], decision=option, branch_observed=True, motion_commands=0)
        else:
            snap = sha256(f'{stage}.{target}'.encode()).hexdigest()
            common.update(snapshot_id=snap, world_sha256=plan['world_sha256'], fresh_world=True,
                collector_scope_id=sha256(f'{stage}.{slot}'.encode()).hexdigest()[:32], collector_empty_verified=True)
            if kind == 'task':
                common.update(backend=option, integrity_verified=True, controller_failure=False,
                    physical_lift_placement_verified=True, measured_home_verified=True, strict_shutdown_verified=True,
                    observed_checks=sorted(key for key, backend in plan['checks'].items() if backend == option))
        put(evidence/stage/f'{slot}.json', dict(common, **changes))

    def complete(*stages):
        for row in gate.schedule(plan['checks']):
            if row[0] in stages:
                write(*row)

    def assess(required='confirm'):
        return gate.assess(plan, seal, evidence, required_stage=required)

    return plan, seal, path, evidence, write, complete, assess


def test_screening_and_confirmation_are_distinct(campaign):
    _, _, _, _, _, complete, assess = campaign
    assert assess()['next_receipt'] == 'controls/cold_scene.admit.json'
    complete('controls', 'screen')
    assert assess('screen')['state'] == 'RECEIPTS_VERIFIED'
    assert assess()['next_receipt'] == 'confirm/01.source.json'
    complete('confirm')
    result = assess()
    assert result['state'] == 'RECEIPTS_VERIFIED'
    assert result['verified'] == dict(controls=6, screen=15, confirm=15)
    assert result['formal_slots_credited'] == result['qualification_slots_credited'] == 0


def test_failure_blocks_all_later_slots(campaign):
    _, _, _, _, write, complete, assess = campaign
    complete('controls')
    write('screen', '01.source', 'source', '01', None)
    write('screen', '01.native', 'task', '01', 'native', passed=False)
    assert assess()['failed_receipt'] == 'screen/01.native.json'
    write('screen', '01.python', 'task', '01', 'python')
    with pytest.raises(ValueError, match='after a failed slot'):
        assess()


def test_cannot_skip_screening(campaign):
    _, _, _, _, _, complete, assess = campaign
    complete('controls', 'confirm')
    with pytest.raises(ValueError, match='before an earlier slot'):
        assess()


@pytest.mark.parametrize('overrides', [dict(observed_checks=[]), dict(measured_home_verified=False),
    dict(physical_lift_placement_verified=False), dict(runtime_sha256='f'*64), dict(attempt=2)])
def test_wrong_runtime_or_incomplete_physical_proof_is_rejected(campaign, overrides):
    _, _, _, _, write, complete, assess = campaign
    complete('controls')
    write('screen', '01.source', 'source', '01', None)
    write('screen', '01.native', 'task', '01', 'native', **overrides)
    with pytest.raises(ValueError):
        assess()


def test_historical_snapshot_and_unsealed_bytes_are_rejected(campaign):
    _, _, _, evidence, write, complete, assess = campaign
    complete('controls')
    write('screen', '01.source', 'source', '01', None, snapshot_id='d'*64)
    with pytest.raises(ValueError, match='source was reused'):
        assess()
    write('screen', '01.source', 'source', '01', None)
    put(evidence/'raw/screen/01.source.json', {'edited': True})
    with pytest.raises(ValueError, match='raw evidence missing, reused or changed'):
        assess()


def test_control_requires_no_motion_and_actual_branch(campaign):
    _, _, _, _, write, _, assess = campaign
    write('controls', 'cold_scene.admit', 'control', 'cold_scene', 'admit')
    write('controls', 'cold_scene.refuse', 'control', 'cold_scene', 'refuse', motion_commands=1)
    with pytest.raises(ValueError, match='declared no-motion result'):
        assess()
    write('controls', 'cold_scene.refuse', 'control', 'cold_scene', 'refuse', branch_observed=False)
    with pytest.raises(ValueError, match='declared no-motion result'):
        assess()


def test_cli_distinguishes_pending_from_an_edited_plan(campaign):
    _, seal, plan_path, evidence, *_ = campaign
    script = Path(gate.__file__)
    cmd = [sys.executable, '-B', str(script), '--plan', str(plan_path), '--evidence', str(evidence), '--plan-sha256', seal]
    result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    assert result.returncode == 3 and json.loads(result.stdout)['state'] == 'WAITING'
    plan_path.write_text('{}', encoding='utf-8')
    result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    assert result.returncode == 2 and 'plan bytes changed' in result.stderr
