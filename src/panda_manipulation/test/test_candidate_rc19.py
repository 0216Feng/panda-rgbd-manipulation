"""Release-candidate scope consistency, not new physical acceptance."""
import json
from pathlib import Path
from panda_manipulation import public_recovered_evidence as public

ROOT=Path(__file__).resolve().parents[3]


def test_candidate_matches_frozen_execution_evidence_without_claiming_a_tag_or_stable():
    record=json.loads((ROOT/'docs/releases/manifests/v1.1.0-rc.19.json').read_text())
    data=json.loads((ROOT/'artifacts/baselines/recovered_cohort_20261028/evidence.json').read_text())
    public.validate(data)
    assert record['version']=='1.1.0-rc.19'
    stable = json.loads((ROOT/'docs/releases/manifests/v1.1.0.json').read_text())
    assert stable['version']=='1.1.0' and stable['tag']=='v1.1.0' and stable['status']=='stable'
    assert (ROOT/'VERSION').read_text().strip()=='1.2.0'
    assert record['source_boundary_commit']==data['source_boundaries']['new_execution']
    assert record['tag_state']=='not_created_pending_authorization'
    assert record['publication']['state']=='queued_local' and record['publication']['requires_explicit_authorization']
    assert record['publication']['raw_private_notes_included'] is False
    validation=record['validation'];summary=data['summary']
    assert validation['tests_total']==data['software_validation']['python_cases']==4517
    assert validation['native_successes']==summary['backends']['native']['successes']==30
    assert validation['python_successes']==summary['backends']['python']['successes']==29
    assert validation['task_attempts']==summary['task_attempts']==61
    for key in ('old_v1_gate_awarded','ordinary_v2_gate_awarded','stable_m2_acceptance_completed',
            'clean_environment_reproduction_completed','framework_ranking_supported','private_capture_replay_performed_by_public_verifier'):
        assert validation[key] is False
    assert all((ROOT/path).is_file() for path in record['evidence']+record['release_notes'])


def test_gate_inventory_retains_original_criteria_and_does_not_promote_recovered_data():
    status=json.loads((ROOT/'docs/releases/history/rc19-status.json').read_text())
    assert [g['id'] for g in status['gates']]==list(range(1,8))
    assert status['criteria_changed'] is status['stable_acceptance_completed'] is False
    for gate in status['gates']:
        if gate['status']=='CLOSED' and gate['id']==1:
            folder=ROOT/'artifacts/baselines/postplan_qualified_20261121'
            proof=json.loads((folder/'planning-reconciliation.json').read_text())
            measured=json.loads((ROOT/'artifacts/baselines/conditioning_matrix_20261108/summary.json').read_text())
            assert gate['closed_on_source']==proof['release_source'] and not gate['remaining']
            assert proof['fresh_planning_trials']==0 and proof['historical_trials']==90
            assert [r['slot'] for r in proof['expanded_parameters']]==list(range(1,91))
            assert (proof['fixed_sets'],proof['fixed_ranking_rows'],proof['original_source_bindings'])==(3,24,3098)
            assert measured['complete'] and measured['dataset_valid'] and measured['audited_plan_successes']==63
            assert len(measured['groups'])==30 and sum(r['attempts'] for r in measured['groups'])==90
            assert not measured['general_performance_improvement_demonstrated']
        elif gate['status']=='CLOSED' and gate['id']==7:
            folder=ROOT/'artifacts/baselines/postplan_qualified_20261121'
            study=json.loads((folder/'bounded-planning.json').read_text())
            assert gate['closed_on_source']==study['source'] and not gate['remaining']
            old,current=study['matrices']
            assert not old['matrix_passed'] and current['matrix_passed'] and study['source_files_verified']>15
            assert study['qualification_or_physical_trials']==0
            assert [r['mode'] for r in current['rows']]==['upstream','control','objective','reject']
            assert old['plan_sha256']!=current['plan_sha256']
            for r in current['rows'][:3]:
                assert r['criterion_met'] and r['task_state']=='SUCCESS'
                assert r['metrics']['conditioning_min_sigma_m_per_rad']>0 and r['metrics']['conditioning_max_joint_step_rad']>0
            rejected=current['rows'][-1]
            assert rejected['task_state']=='FAILED' and rejected['criterion_met'] and rejected['rejected_states']>0 and rejected['metrics'] is None
            assert status['gates'][0]['status']=='CLOSED'
        elif gate['status']=='CLOSED':
            assert gate['id']==2 and not gate['remaining']
            folder=ROOT/'artifacts/baselines/postplan_qualified_20261121'
            q=json.loads((folder/'qualification.json').read_text())
            proof=json.loads((folder/'native-capability.json').read_text())
            assert gate['closed_on_source']==proof['source_commit']==q['source_commit']
            assert q['six_of_six'] and len(q['tasks'])==6 and all(r['passed'] and r['integrity_verified'] for r in q['tasks'])
            native=[r for r in q['tasks'] if r['slot'].endswith('.native')]
            assert len(native)==len(proof['layouts'])==3
            for r in native:
                measured=proof['layouts'][r['slot'].split('.')[1]]
                assert measured['result_sha256']==r['result_sha256'] and measured['physics']==r['physics']
                assert measured['clean_exit'] and measured['attached_then_detached'] and measured['home_samples']>=3
                assert measured['arm_actions']==8 and measured['hand_actions']==3 and measured['measured_endpoints']==11
        else:
            assert gate['status'] in ('OPEN','PARTIAL') and gate['remaining']
        assert all((ROOT/path).is_file() for path in gate['evidence'])
    physical=status['gates'][3]
    assert physical['recovered_random_numeric_limits_met'] and physical['old_random_gate_awarded'] is False
    assert '27/30' in physical['remaining'] and '9/10' in physical['remaining'] and '10/10' in physical['remaining']


def test_bilingual_experiment_indexes_preserve_historical_checkpoints():
    for path in (ROOT/'docs/experiments.md',ROOT/'docs/experiments.zh-CN.md'):
        text=path.read_text()
        assert 'v1.1.0-rc.19' in text and 'recovered_cohort_20261028/overview.png' in text
        assert 'v1.1.0-status.json' in text and 'verify_recovered_evidence.py' in text


def test_independent_guest_build_does_not_replace_the_physical_gate():
    status=json.loads((ROOT/'docs/releases/history/rc19-status.json').read_text())
    gate=status['gates'][4]
    folder=ROOT/'artifacts/baselines/clean_noble_20261124'
    proof=json.loads((folder/'software-and-verifier.json').read_text())
    interrupted=proof['stages']['snapshot-install']
    software=proof['software']
    assert gate['clean_os_source']==software['commit'] and gate['status']=='PARTIAL' and not gate['container_run']
    assert interrupted['resumed_from_same_plan'] and interrupted['original_plan_versions_verified']==1358
    assert not interrupted['original_install_completed'] and proof['failed_software']['python_failed']==25
    assert proof['clean_build_verified'] and proof['tests_verified'] and proof['installed_graph_verified']
    assert proof['sdk_verdicts'][0]['sdk_version']=='8.15.0' and proof['snapshots'][0]['sdk']=='8.11.0'
    assert software['test_xml']['build/panda_manipulation/pytest.xml']['tests']==7064
    assert all(v['failures']==v['errors']==0 for v in software['test_xml'].values())
    assert software['installed_verifier']['cases']==['clear','collision_detected','clear']
    assert software['installed_verifier']['commands_sent']==0 and not software['physical_execution_verified']
    assert not proof['stable_gate_awarded'] and not status['stable_acceptance_completed']
