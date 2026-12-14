"""Portable derived-evidence checks, not a substitute for private capture replay."""
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import statistics
import subprocess

POLICY='public_recovered_cohort_v1'
SCOPE='derived arithmetic, schema, file hashes and optional historical Git bindings; not private capture replay'
KINDS={'legacy_record':24,'sealed_continuation':1,'known_terminal_recovery':1,'new_execution':34}
BACKENDS=('native','python')
SCENARIOS=('negative_y','center_y','positive_y')
METRICS=('lift_delta_m','place_error_m','final_tilt_deg','elapsed_s')
RECORD_FIELDS={'case_id','scene_id','backend','scenario','repetition','kind','passed','controller_failure',
    'integrity_verified','attempts','execution_source_commit','input_capture_source_commit','elapsed_s','metrics','errors','setup_target_xy_m'}
PRIVATE=re.compile(r'(?i)(?:[a-z]:[\\/]users[\\/]|/mnt/[a-z]/users/|/home/|/Users/|docs/(?:resume|interview_notes|long_term_roadmap)\.)')


def canonical(value):return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)


def digest(value):return sha256(canonical(value).encode()).hexdigest()


def require(value,message):
    if not value:raise ValueError(message)


def hash_value(value,length=64):
    return isinstance(value,str) and len(value)==length and all(c in '0123456789abcdef' for c in value)


def finite(value):return type(value) in (int,float) and math.isfinite(value)


def check_privacy(value):
    if isinstance(value,str):require(not PRIVATE.search(value),'public output contains a private path or career document')
    elif isinstance(value,dict):
        for key,item in value.items():check_privacy(key);check_privacy(item)
    elif isinstance(value,(list,tuple)):
        for item in value:check_privacy(item)


def summarize(records):
    output={}
    for backend in BACKENDS:
        rows=[r for r in records if r['backend']==backend]
        stats={}
        for key in METRICS:
            values=[r['elapsed_s'] if key=='elapsed_s' else r['metrics'].get(key) for r in rows]
            valid=[v for v in values if finite(v)]
            stats[key]=dict(valid_n=len(valid),missing_n=len(values)-len(valid),
                mean=statistics.mean(valid) if valid else None,median=statistics.median(valid) if valid else None,
                minimum=min(valid) if valid else None,maximum=max(valid) if valid else None)
        strata={name:dict(planned=10,recorded=sum(r['scenario']==name for r in rows),
            successes=sum(r['passed'] for r in rows if r['scenario']==name)) for name in SCENARIOS}
        passed=sum(r['passed'] for r in rows)
        output[backend]=dict(planned=30,recorded=len(rows),successes=passed,failures=len(rows)-passed,
            strata=strata,all_finite_statistics=stats,
            numeric_limits_met=len(rows)==30 and passed>=27 and all(s['recorded']==10 and s['successes']>=9 for s in strata.values()))
    return dict(planned_slots=60,recorded_slots=len(records),successes=sum(r['passed'] for r in records),
        failures=sum(not r['passed'] for r in records),task_attempts=sum(r['attempts'] for r in records),
        new_records=sum(r['kind']=='new_execution' for r in records),
        new_successes=sum(r['passed'] for r in records if r['kind']=='new_execution'),backends=output)


def validate(data):
    require(data['policy']==POLICY and data['verification_scope']==SCOPE,'public policy/scope differs')
    check_privacy(data)
    boundaries=data['source_boundaries']
    require(set(boundaries)=={'input_capture','original_execution','parent_execution','consumer_audit','new_execution'},'source roles differ')
    require(all(hash_value(v,40) for v in boundaries.values()),'invalid source commit')
    records=data['records'];require(len(records)==60,'planned denominator must remain 60')
    require(dict(Counter(r['kind'] for r in records))==KINDS,'import/new record counts differ')
    ids=set();seen=set()
    for index,row in enumerate(records):
        require(set(row)==RECORD_FIELDS,'unexpected public record fields')
        require(row['backend'] in BACKENDS and row['scenario'] in SCENARIOS,'unknown backend or stratum')
        rep=row['repetition'];require(type(rep) is int and 1<=rep<=10,'invalid repetition')
        expected=f"random.{row['scenario']}.{rep:02d}"
        require(row['scene_id']==expected and row['case_id']==expected+'.'+row['backend'],'case identity differs')
        require(isinstance(row['setup_target_xy_m'],list) and len(row['setup_target_xy_m'])==2
            and all(finite(v) for v in row['setup_target_xy_m']),'invalid declared world setup coordinates')
        key=(row['backend'],row['scenario'],rep)
        require(key not in seen and row['case_id'] not in ids,'duplicate slot');seen.add(key);ids.add(row['case_id'])
        expected_kind='legacy_record' if index<24 else 'sealed_continuation' if index==24 else 'known_terminal_recovery' if index==25 else 'new_execution'
        require(row['kind']==expected_kind,'record origin order differs')
        commit=boundaries['original_execution' if index<24 else 'parent_execution' if index<26 else 'new_execution']
        require(row['execution_source_commit']==commit and row['input_capture_source_commit']==boundaries['input_capture'],'capture/execution roles were relabelled')
        require(type(row['passed']) is bool and row['integrity_verified'] is True and row['controller_failure'] is False,'unsafe or malformed verdict')
        require(type(row['attempts']) is int and row['attempts']==(2 if index==24 else 1),'attempt count changed')
        require(set(row['metrics'])==set(METRICS)-{'elapsed_s'},'metric fields differ')
        for value in [row['elapsed_s'],*row['metrics'].values()]:require(value is None or finite(value),'nonfinite/boolean metric')
        if row['passed']:require(all(finite(v) for v in row['metrics'].values()),'passing task has missing physical measurement')
        require(isinstance(row['errors'],list) and all(isinstance(s,str) for s in row['errors']),'malformed failure reasons')
    require(records[1]['case_id']=='random.negative_y.01.python' and records[1]['passed'] is False,'original failure was replaced')
    require(all(v is None for v in records[1]['metrics'].values()),'missing failure measurements were imputed')
    require(records[25]['passed'] is True,'known terminal recovery was relabelled')
    require(canonical(data['summary'])==canonical(summarize(records)),'derived totals or finite-value statistics differ')
    require(data['summary']['task_attempts']==61,'interrupted attempt disappeared')
    interruption=data['retained_interruption']
    require(interruption==dict(case_id=records[24]['case_id'],attempt=1,state='USER_INTERRUPTED',
        original_state='RUNNING',graded=False,producer_finalization_complete=False),'interruption scope differs')
    for flag,expected in [('simulation_only',True),('controlled_frozen_input_replay',True),
            ('ground_truth_assisted_payload_calibration',True),('private_raw_evidence_published',False),
            ('old_v1_gate_awarded',False),('ordinary_v2_gate_awarded',False),('stable_acceptance_completed',False),
            ('framework_ranking_supported',False),('unbiased_reliability_claimed',False)]:
        require(data['scope_flags'].get(flag) is expected,'scope flag differs: '+flag)
    proof=data['private_audit_attestation']
    for key in ('exact_session_reconstruction_verified','runtime_admission_verified','session_files_unchanged',
            'parent_files_unchanged','original_646_files_unchanged'):
        require(proof.get(key) is True,'private attestation flag missing')
    require(proof['state']=='COMPLETED' and proof['writer_active'] is False and type(proof['owned_processes_remaining']) is int and proof['owned_processes_remaining']==0,'attested lifecycle incomplete')
    require(hash_value(proof['completed_audit_sha256']) and hash_value(proof['archive_sha256']),'missing backing hashes')
    require(len(proof['git_blobs'])==3 and all(hash_value(v,40) for v in proof['git_blobs']),'missing local backing objects')
    software=data['software_validation']
    require(type(software['python_cases']) is int and software['python_cases']>0
        and all(type(software[k]) is int and software[k]==0 for k in ('failures','errors','skips')),'software validation incomplete')
    require(software['source_commit']==boundaries['new_execution'] and software['cpp_unit_rerun'] is False,'software source/scope differs')
    require(hash_value(software['junit_sha256']),'missing software evidence binding')
    bindings=data['source_files_by_commit']
    require(set(bindings)==set(boundaries.values()),'source-binding roles incomplete')
    for commit,files in bindings.items():
        require(hash_value(commit,40) and isinstance(files,dict) and files,'invalid source binding')
        for name,value in files.items():
            require(not Path(name).is_absolute() and '..' not in Path(name).parts
                and not any(c in name for c in ('\n','\r','\0')) and hash_value(value),'unsafe source path/hash')
    original=bindings[boundaries['original_execution']]
    require(len(original)>=390,'original registered execution/grading coverage reduced')
    for commit in (boundaries['parent_execution'],boundaries['new_execution']):
        require(all(bindings[commit].get(name)==value for name,value in original.items()),'registered execution equivalence differs')
    require(data['record_order_sha256']==digest([r['case_id'] for r in records]),'order binding differs')
    require(len(data['collision_assets'])==10 and all(name.startswith('package://') and hash_value(v) for name,v in data['collision_assets'].items()),'collision asset coverage differs')
    return data['summary']


def verify_git(data,repo):
    git=['git','-c','safe.directory='+Path(repo).as_posix(),'-c','core.autocrlf=false','-c','core.safecrlf=false']
    count=0
    for commit,files in data['source_files_by_commit'].items():
        names=sorted(files)
        raw=subprocess.check_output(git+['cat-file','--batch'],cwd=repo,
            input=''.join(commit+':'+name+'\n' for name in names).encode());offset=0
        for name in names:
            end=raw.index(b'\n',offset);header=raw[offset:end].split()
            require(len(header)==3 and header[1]==b'blob','historical Git source missing')
            size=int(header[2]);offset=end+1;content=raw[offset:offset+size];offset+=size
            require(raw[offset:offset+1]==b'\n' and sha256(content).hexdigest()==files[name],'historical source bytes differ: '+name)
            offset+=1;count+=1
        require(offset==len(raw),'extra Git source bytes')
    return count


def verify_directory(directory,*,repo=None):
    directory=Path(directory);manifest=json.loads((directory/'archive_manifest.json').read_text())
    require(not directory.is_symlink(),'public directory is linked')
    require(set(manifest)=={'evidence.json','README.md','README.zh-CN.md','overview.png','overview.svg'},'unexpected public payload files')
    actual={p.name for p in directory.iterdir() if p.is_file() and p.name!='archive_manifest.json'}
    require(set(manifest)==actual,'public file manifest incomplete')
    for name,expected in manifest.items():
        require(Path(name).name==name and hash_value(expected),'unsafe archive manifest entry')
        require(not (directory/name).is_symlink(),'linked public payload')
        require(sha256((directory/name).read_bytes()).hexdigest()==expected,'public file changed: '+name)
    data=json.loads((directory/'evidence.json').read_text());summary=validate(data)
    checked=verify_git(data,repo) if repo is not None else None
    return dict(final_state='SUCCESS',recorded_slots=summary['recorded_slots'],successes=summary['successes'],
        failures=summary['failures'],task_attempts=summary['task_attempts'],git_source_bindings_verified=checked,
        verification_scope=SCOPE,private_capture_replay_performed=False,old_v1_gate_awarded=False,stable_acceptance_completed=False)
