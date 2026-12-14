#!/usr/bin/env python3
"""Export a compact public view; private captures and local paths stay private."""
import argparse
from copy import deepcopy
from hashlib import sha256
import io
import json
from pathlib import Path
import subprocess
import sys
import tarfile
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from panda_manipulation import public_recovered_evidence as public
from panda_manipulation import known_terminal_recovery as recovery,resumable_experiment as flow


def git_files(commit,names):
    names=sorted(names);git=['git','-c','safe.directory='+ROOT.as_posix(),'-c','core.autocrlf=false','-c','core.safecrlf=false']
    stream=io.BytesIO(subprocess.check_output(git+['cat-file','--batch'],cwd=ROOT,
        input=''.join(commit+':'+name+'\n' for name in names).encode()));result={}
    for name in names:
        head=stream.readline().split();public.require(len(head)==3 and head[1]==b'blob','missing historical source')
        data=stream.read(int(head[2]));public.require(stream.read(1)==b'\n','invalid Git stream')
        result[name]=sha256(data).hexdigest()
    public.require(not stream.read(),'extra Git bytes');return result


def merge(target,files):
    for name,value in files.items():
        public.require(name not in target or target[name]==value,'source versions mixed inside a commit')
        target[name]=value


def build(run,session_dir):
    run=Path(run);audit=flow.read(run/'completed_audit.json');note=flow.read(run/'completed_git_note.json')
    store=recovery.RecoverySession(session_dir);store.verify_evidence();body=store.plan['body'];origin=body['origin']
    public.require(store.state=='COMPLETED' and not store.writer_active(),'only a stopped completed cohort can be exported')
    public.require(flow.inventory(store.root)==audit['session_inventory'],'completed session bytes changed')
    public.require(audit['source_commit']==note['source_commit']==body['source_commit'],'audit/source boundary differs')
    for key in ('session_files_unchanged','parent_files_unchanged','original_646_files_unchanged','exact_session_reconstruction_verified','runtime_admission_verified'):
        public.require(note[key] is True,'private audit/backing not verified')
    public.require(note['state']=='COMPLETED' and note['new_records']==34,'incomplete backing attestation')
    raw=subprocess.check_output(['git','-c','safe.directory='+ROOT.as_posix(),'cat-file','blob',note['blob']],cwd=ROOT)
    public.require(sha256(raw).hexdigest()==note['archive_sha256'],'private backing object differs')
    with tarfile.open(fileobj=io.BytesIO(raw),mode='r:gz') as archive:
        member=archive.getmember('software_validation/completed_audit.json')
        public.require(member.isfile() and archive.extractfile(member).read()==(run/'completed_audit.json').read_bytes(),'local audit differs from sealed Git evidence')
    boundaries=dict(input_capture=origin['runtime']['source_commit'],original_execution=origin['runtime']['source_commit'],
        parent_execution=body['recovery']['parent_plan']['body']['source_commit'],
        consumer_audit=body['recovery']['audit']['audit_source_commit'],new_execution=body['source_commit'])
    files={commit:{} for commit in boundaries.values()};merge(files[boundaries['original_execution']],origin['code_files'])
    for commit in (boundaries['parent_execution'],boundaries['new_execution']):merge(files[commit],origin['code_files'])
    merge(files[boundaries['consumer_audit']],body['recovery']['audit']['audit_source_files'])
    for row in store.rows['tasks'][24:]:
        base=store.root/row['attempts'][-1]['directory'];manifest=flow.read(base/'source_manifest.json');config=flow.read(base/'experiment_config.json')
        commit=config['source_commit'];public.require(commit in files,'unknown capture source')
        merge(files[commit],manifest['files'])
    extra=('scripts/run_legacy_bridge_capture.py','scripts/run_legacy_random_bridge.py','scripts/run_resumable_random_regression.py')
    merge(files[boundaries['parent_execution']],git_files(boundaries['parent_execution'],extra))
    merge(files[boundaries['new_execution']],git_files(boundaries['new_execution'],(*extra,
        'scripts/run_known_terminal_recovery.py','scripts/run_recovered_bridge_capture.py')))
    for commit,bindings in files.items():public.require(git_files(commit,bindings)==bindings,'capture source hashes differ from Git')
    records=[]
    for index,(source,slot) in enumerate(zip(audit['records'],store.rows['tasks'])):
        verdict=slot['verdict'];lineage=verdict.get('bridge_execution_lineage',{})
        expected=dict(case_id=slot['case_id'],scene_id=slot['scene_id'],backend=slot['backend'],scenario=slot['scenario'],
            repetition=slot['repetition'],kind='legacy_record' if index<24 else 'sealed_continuation' if index==24 else 'known_terminal_recovery' if index==25 else 'new_execution',
            passed=verdict['passed'],controller_failure=verdict['controller_failure'],integrity_verified=verdict['integrity_verified'],
            attempts=len(slot['attempts']),execution_source_commit=lineage.get('execution_source_commit',origin['runtime']['source_commit']),
            input_capture_source_commit=origin['runtime']['source_commit'],elapsed_s=verdict.get('elapsed_s'),
            metrics=verdict.get('metrics',{}),errors=verdict.get('errors',[]))
        public.require(public.canonical(source)==public.canonical(expected),'audited row differs from retained ledger')
        row={k:deepcopy(source[k]) for k in public.RECORD_FIELDS-{'setup_target_xy_m'}}
        row['setup_target_xy_m']=deepcopy(slot['target_xy']);records.append(row)
    suite=ET.parse(run/'full.xml').getroot().find('testsuite')
    flags=dict(simulation_only=True,controlled_frozen_input_replay=True,ground_truth_assisted_payload_calibration=True,
        private_raw_evidence_published=False,old_v1_gate_awarded=False,ordinary_v2_gate_awarded=False,
        stable_acceptance_completed=False,framework_ranking_supported=False,unbiased_reliability_claimed=False)
    proof={key:note[key] for key in ('exact_session_reconstruction_verified','runtime_admission_verified','session_files_unchanged',
        'parent_files_unchanged','original_646_files_unchanged','state','writer_active','owned_processes_remaining','archive_sha256')}
    proof.update(completed_audit_sha256=sha256((run/'completed_audit.json').read_bytes()).hexdigest(),git_blobs=[note['blob'],*note['base_blobs']])
    data=dict(policy=public.POLICY,verification_scope=public.SCOPE,source_boundaries=boundaries,records=records,
        summary=public.summarize(records),retained_interruption=dict(case_id=records[24]['case_id'],attempt=1,
            state='USER_INTERRUPTED',original_state='RUNNING',graded=False,producer_finalization_complete=False),
        scope_flags=flags,private_audit_attestation=proof,source_files_by_commit=files,collision_assets=deepcopy(origin['model_assets']),
        record_order_sha256=public.digest([r['case_id'] for r in records]),input_corpus_id=store.corpus['corpus_id'],
        session_plan_id=store.plan['plan_id'],source_profile=body['execution_profile'],
        runtime_binding=dict(sdk_sha256=body['runtime']['selected_sensor_runtime']['sdk_sha256'],
            sensor_sha256=body['runtime']['selected_sensor_runtime']['selected_sensor']['sha256'],
            sensor_implementation=body['runtime']['selected_sensor_runtime']['selected_sensor']['implementation']),
        software_validation=dict(source_commit=body['source_commit'],python_cases=int(suite.attrib['tests']),
            failures=int(suite.attrib['failures']),errors=int(suite.attrib['errors']),skips=int(suite.attrib['skipped']),
            cpp_unit_rerun=False,junit_sha256=sha256((run/'full.xml').read_bytes()).hexdigest()))
    public.validate(data);return data


def report(data,chinese=False):
    summary=data['summary'];table=[]
    for backend in public.BACKENDS:
        row=summary['backends'][backend];metric=row['all_finite_statistics']['place_error_m']
        table.append(f"| {backend.title()} | {row['successes']}/30 | "+' | '.join(f"{row['strata'][s]['successes']}/10" for s in public.SCENARIOS)
            +f" | {metric['mean']*1000:.3f} | {metric['maximum']*1000:.3f} | {metric['valid_n']} |")
    languages='[English](README.md) | [简体中文](README.zh-CN.md)\n\n'
    if chinese:
        return languages+'''# 恢复后的仿真任务批次

60 个固定槽位、61 次任务尝试，保留原 1 次用户中断。输入为同一份冻结 RGB-D 语料；
实际执行涉及多个 commit，包含已知终态的事后消费端恢复，不是新一轮未中断实验。

![任务结果和放置误差](overview.png)

| 后端 | 完整任务 | 负 Y | 中心 Y | 正 Y | 平均误差 mm | 最大误差 mm | 有效测量数 |
| --- | --- | --- | --- | --- | --- | --- | --- |
'''+ '\n'.join(table)+f'''

总计 {summary['successes']}/60，恢复后新增 {summary['new_successes']}/{summary['new_records']}。
原失败 `random.negative_y.01.python` 未替换，其缺失测量不补零。原父账本保持 HALTED，
第 26 轮由已有终态重判导入，没有再次物理执行。原 24 条、后续 2 条和新 34 条的来源
分别保存在 `evidence.json`，旧 qualification 6 轮不混入分母。

## 核验

```bash
python3 scripts/verify_recovered_evidence.py
python3 scripts/verify_recovered_evidence.py --with-git
```

公开自检核对结构、统计、文件哈希；第二条还核对历史 Git 源码绑定。它不会重判未公开
的原始物理采集。原始证据的独立重判、完整重构与进程清理由本地审计记录证明，原始包
含机器路径，继续保留在私有 Git notes，不纳入此公开包。文件哈希不防御同时重写所有
记录的管理员。`setup_target_xy_m` 是场景布置坐标，不是声称新检测到的目标坐标。

## 边界

仅仿真、已知直立方块、冻结视觉输入；载荷标定和验证使用 Gazebo 真值。Python 检查
登记包内网格，不能冒充原生运行时模型侧车。此批不授予旧 v1/v2 或稳定版验收，不能
推导无偏可靠性或框架因果排名。后端采集耗时口径不同，原 30 秒目标未证明达到。
固定、避障、停止、当前源码算法消融和干净环境复现等发布门槛仍需按验收计划核对。
软件测试数来自执行源码的冻结报告，C++ 单测未重跑。此包及新候选版本未自动上传。
'''
    return languages+'''# Recovered Simulation Task Cohort

Sixty fixed slots and 61 attempts retain one user interruption. The same frozen
RGB-D corpus is replayed across multiple execution commits with retrospective
consumer recovery, not a newly uninterrupted experiment.

![Task outcomes and placement error](overview.png)

| Backend | Full tasks | Negative Y | Center Y | Positive Y | Mean error mm | Maximum mm | Measured n |
| --- | --- | --- | --- | --- | --- | --- | --- |
'''+ '\n'.join(table)+f'''

Total {summary['successes']}/60; newly dispatched tasks {summary['new_successes']}/{summary['new_records']}.
The original `random.negative_y.01.python` failure is retained, with missing
measurements never zero-imputed. The parent remains HALTED; task 26 is read back
and imported without physical repetition. `evidence.json` separates 24 original,
two continuation/recovered and 34 new records. Six prior qualification tasks are
not pooled into the denominator.

## Verify

```bash
python3 scripts/verify_recovered_evidence.py
python3 scripts/verify_recovered_evidence.py --with-git
```

The public check verifies structure, arithmetic and file hashes; the second
command also verifies historical Git source bindings. It does not replay private
raw physics captures. Independent capture replay, exact reconstruction and
cleanup are attested by the local audit; raw machine-path-bearing data remains
in private Git notes, outside this public package. Hashes do not defend against
an administrator rewriting all records. `setup_target_xy_m` is declared world
setup, not a claim of new live target detection.

## Limits

Simulation, known upright boxes and frozen visual inputs; payload calibration
and validation use Gazebo truth. Python package-mesh checking is not native
runtime-model sidecar observation. No old v1/v2/stable gate, unbiased reliability
or causal framework ranking is awarded. Backend elapsed conventions differ;
the original 30 s target is not established. Fixed/obstacle/stop, current-source
algorithm ablations and clean-environment reproduction still require acceptance
review. Software counts bind the execution-source report; C++ unit tests were
not rerun. No automatic remote upload or stable release is performed.
'''


def export(data,directory,renderer=None):
    public.validate(data);directory=Path(directory)
    if directory.exists():raise ValueError('never overwrite a public evidence package')
    directory.mkdir(parents=True)
    (directory/'evidence.json').write_text(json.dumps(data,indent=2,ensure_ascii=True,allow_nan=False)+'\n',encoding='utf-8')
    for name,chinese in [('README.md',False),('README.zh-CN.md',True)]:
        text=report(data,chinese);public.check_privacy(text);(directory/name).write_text(text,encoding='utf-8')
    if renderer is None:
        from plot_recovered_evidence import render
        renderer=render
    renderer(data,directory)
    public.check_privacy((directory/'overview.svg').read_text())
    hashes={p.name:sha256(p.read_bytes()).hexdigest() for p in sorted(directory.iterdir()) if p.is_file()}
    (directory/'archive_manifest.json').write_text(json.dumps(hashes,indent=2)+'\n',encoding='utf-8')
    return public.verify_directory(directory)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,default=ROOT/'artifacts/runs/known_terminal_recovery_20261028')
    parser.add_argument('--session-dir',type=Path,default=ROOT/'artifacts/runs/known_terminal_recovered_20261028')
    parser.add_argument('--output-dir',type=Path,default=ROOT/'artifacts/baselines/recovered_cohort_20261028')
    args=parser.parse_args(argv);out=args.output_dir.resolve()
    if not out.is_relative_to(ROOT/'artifacts/baselines'):parser.error('public output must be a new curated baseline directory')
    data=build(args.run,args.session_dir);print(json.dumps(export(data,out),sort_keys=True));return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(1)
