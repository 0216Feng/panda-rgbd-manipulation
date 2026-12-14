"""Synthetic public-package checks; they never stand in for physical evidence replay."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import sys

import pytest
from panda_manipulation import public_recovered_evidence as public

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import curate_recovered_cohort as curator


def fixture():
    boundaries=dict(input_capture='a'*40,original_execution='a'*40,parent_execution='b'*40,
        consumer_audit='c'*40,new_execution='d'*40)
    rows=[]
    for repetition in range(1,11):
        for index,scenario in enumerate(public.SCENARIOS):
            backends=public.BACKENDS if (repetition+index)%2 else tuple(reversed(public.BACKENDS))
            for backend in backends:
                n=len(rows);scene=f'random.{scenario}.{repetition:02d}';passed=n!=1
                kind='legacy_record' if n<24 else 'sealed_continuation' if n==24 else 'known_terminal_recovery' if n==25 else 'new_execution'
                rows.append(dict(case_id=scene+'.'+backend,scene_id=scene,backend=backend,scenario=scenario,repetition=repetition,
                    kind=kind,passed=passed,controller_failure=False,integrity_verified=True,attempts=2 if n==24 else 1,
                    execution_source_commit=boundaries['original_execution' if n<24 else 'parent_execution' if n<26 else 'new_execution'],
                    input_capture_source_commit=boundaries['input_capture'],elapsed_s=100.+n,
                    setup_target_xy_m=[.5+repetition*.001,(-.04,0.,.04)[index]],
                    metrics=dict(lift_delta_m=.1 if passed else None,place_error_m=.001+n*.00001 if passed else None,
                        final_tilt_deg=.001 if passed else None),errors=[] if passed else ['original task failed; placement unavailable']))
    source_hash=sha256(b'unit fixture').hexdigest()
    original={f'src/unit/file_{n:03d}.py':source_hash for n in range(390)}
    files={boundaries['original_execution']:original,boundaries['parent_execution']:dict(original),
        boundaries['new_execution']:dict(original),boundaries['consumer_audit']:{'scripts/unit_audit.py':source_hash}}
    proof={key:True for key in ('exact_session_reconstruction_verified','runtime_admission_verified','session_files_unchanged',
        'parent_files_unchanged','original_646_files_unchanged')}
    proof.update(state='COMPLETED',writer_active=False,owned_processes_remaining=0,archive_sha256='e'*64,
        completed_audit_sha256='f'*64,git_blobs=['1'*40,'2'*40,'3'*40])
    flags=dict(simulation_only=True,controlled_frozen_input_replay=True,ground_truth_assisted_payload_calibration=True,
        private_raw_evidence_published=False,old_v1_gate_awarded=False,ordinary_v2_gate_awarded=False,
        stable_acceptance_completed=False,framework_ranking_supported=False,unbiased_reliability_claimed=False)
    return dict(policy=public.POLICY,verification_scope=public.SCOPE,source_boundaries=boundaries,records=rows,
        summary=public.summarize(rows),retained_interruption=dict(case_id=rows[24]['case_id'],attempt=1,state='USER_INTERRUPTED',
            original_state='RUNNING',graded=False,producer_finalization_complete=False),scope_flags=flags,
        private_audit_attestation=proof,source_files_by_commit=files,
        collision_assets={f'package://unit/mesh_{n}.stl':'a'*64 for n in range(10)},
        record_order_sha256=public.digest([r['case_id'] for r in rows]),
        software_validation=dict(source_commit=boundaries['new_execution'],python_cases=4517,failures=0,errors=0,
            skips=0,cpp_unit_rerun=False,junit_sha256='b'*64))


def renderer(data,directory):
    (directory/'overview.png').write_bytes(b'unit image fixture; not a rendered physics claim')
    (directory/'overview.svg').write_text('<svg xmlns="http://www.w3.org/2000/svg"/>')


def test_derived_package_keeps_every_slot_failure_and_missing_measurement(tmp_path):
    data=fixture();result=public.validate(data)
    assert result['recorded_slots']==60 and result['task_attempts']==61
    assert result['successes']==59 and result['new_successes']==34
    assert result['backends']['python']['all_finite_statistics']['place_error_m']['missing_n']==1
    assert result['backends']['python']['strata']['negative_y']['successes']==9
    out=tmp_path/'public';curator.export(data,out,renderer=renderer)
    checked=public.verify_directory(out)
    assert checked['private_capture_replay_performed'] is checked['old_v1_gate_awarded'] is False
    assert checked['git_source_bindings_verified'] is None
    assert '[简体中文]' in (out/'README.md').read_text()
    assert '[English]' in (out/'README.zh-CN.md').read_text()
    assert 'never zero-imputed' in (out/'README.md').read_text()


@pytest.mark.parametrize('damage',('drop_failure','promote_failure','impute_zero','duplicate','case','scenario','attempt',
    'kind','source_role','input_source','stats','nan','bool_metric','unsafe_verdict','private_path','coverage','mesh','order',
    'old_gate','stable_gate','ranking','private_capture','bad_software','backing','unexpected_field','newline_source'))
def test_public_data_refuses_false_totals_scopes_source_roles_and_private_content(damage):
    data=fixture();rows=data['records']
    if damage=='drop_failure':rows.pop(1)
    elif damage=='promote_failure':rows[1]['passed']=True
    elif damage=='impute_zero':rows[1]['metrics']['place_error_m']=0.
    elif damage=='duplicate':rows[2]=deepcopy(rows[0])
    elif damage=='case':rows[2]['case_id']='wrong'
    elif damage=='scenario':rows[2]['scenario']='unknown'
    elif damage=='attempt':rows[24]['attempts']=1
    elif damage=='kind':rows[25]['kind']='new_execution'
    elif damage=='source_role':rows[26]['execution_source_commit']=data['source_boundaries']['original_execution']
    elif damage=='input_source':rows[26]['input_capture_source_commit']=data['source_boundaries']['new_execution']
    elif damage=='stats':data['summary']['successes']=60
    elif damage=='nan':rows[2]['metrics']['place_error_m']=float('nan')
    elif damage=='bool_metric':rows[2]['metrics']['place_error_m']=False
    elif damage=='unsafe_verdict':rows[2]['controller_failure']=True
    elif damage=='private_path':rows[1]['errors'].append('/home/private_user/robot/file.log')
    elif damage=='coverage':data['source_files_by_commit'][data['source_boundaries']['original_execution']].pop('src/unit/file_000.py')
    elif damage=='mesh':data['collision_assets'].pop('package://unit/mesh_0.stl')
    elif damage=='order':data['record_order_sha256']='f'*64
    elif damage=='old_gate':data['scope_flags']['old_v1_gate_awarded']=True
    elif damage=='stable_gate':data['scope_flags']['stable_acceptance_completed']=True
    elif damage=='ranking':data['scope_flags']['framework_ranking_supported']=True
    elif damage=='private_capture':data['scope_flags']['private_raw_evidence_published']=True
    elif damage=='bad_software':data['software_validation']['failures']=False
    elif damage=='backing':data['private_audit_attestation']['owned_processes_remaining']=False
    elif damage=='unexpected_field':rows[0]['unrelated_private_text']='not allowed'
    else:data['source_files_by_commit'][data['source_boundaries']['new_execution']]['src/injected\nrequest.py']='e'*64
    with pytest.raises((ValueError,KeyError)):public.validate(data)


@pytest.mark.parametrize('path',('C:\\Users\\Someone\\file.txt','C:/Users/Someone/file.txt',
    '/mnt/c/Users/Someone/file.txt','/home/someone/file.txt','docs/resume.md','docs/interview_notes.zh-CN.md'))
def test_privacy_checks_raw_strings_not_json_escaped_spellings(path):
    with pytest.raises(ValueError):public.check_privacy(dict(value=[path]))


def test_export_never_overwrites_or_accepts_changed_public_files(tmp_path):
    data=fixture();out=tmp_path/'out';curator.export(data,out,renderer=renderer)
    before={p.name:p.read_bytes() for p in out.iterdir()}
    with pytest.raises(ValueError):curator.export(data,out,renderer=renderer)
    assert before=={p.name:p.read_bytes() for p in out.iterdir()}
    (out/'overview.svg').write_text('changed')
    with pytest.raises(ValueError):public.verify_directory(out)


def test_export_refuses_private_text_in_rendered_svg(tmp_path):
    def private_renderer(data,directory):
        renderer(data,directory);(directory/'overview.svg').write_text('<svg>/home/person/image</svg>')
    with pytest.raises(ValueError):curator.export(fixture(),tmp_path/'bad',renderer=private_renderer)


def test_optional_git_verification_checks_every_bound_blob(monkeypatch,tmp_path):
    data=fixture();public.validate(data);calls=[]
    def git(command,*,cwd,input):
        calls.append(command)
        count=len(input.decode().splitlines());content=b'unit fixture'
        return (b'0'*40+b' blob '+str(len(content)).encode()+b'\n'+content+b'\n')*count
    monkeypatch.setattr(public.subprocess,'check_output',git)
    assert public.verify_git(data,tmp_path)==1171 and len(calls)==4
    files=data['source_files_by_commit'][data['source_boundaries']['new_execution']]
    files['src/unit/file_000.py']='f'*64
    with pytest.raises(ValueError):public.verify_git(data,tmp_path)


def test_public_check_does_not_silently_accept_extra_private_payload(tmp_path):
    out=tmp_path/'out';curator.export(fixture(),out,renderer=renderer)
    (out/'private.log').write_text('not public')
    with pytest.raises(ValueError):public.verify_directory(out)
