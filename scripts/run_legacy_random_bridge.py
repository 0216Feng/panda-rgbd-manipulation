#!/usr/bin/env python3
"""Read-only audit by default; explicit copy/import and execution are separate actions."""
import argparse
from copy import deepcopy
from hashlib import sha256
import io
from pathlib import Path
import subprocess
import sys
from urllib.parse import urlsplit

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
import run_random_regression as old
import run_resumable_random_regression as runner
import run_gazebo_physics_benchmark as benchmark
from panda_manipulation import legacy_experiment_bridge as bridge,resumable_experiment as flow
from panda_manipulation import random_regression as protocol,regression_scene as scene,execution_profiles as profiles

GRADERS=('scripts/run_random_regression.py','scripts/run_fixed_regression.py','scripts/run_sensor_fixed_regression.py')


def git_blobs(commit,names):
    names=sorted(names)
    raw=io.BytesIO(subprocess.check_output(old.reader.GIT+['cat-file','--batch'],cwd=ROOT,
        input=''.join(commit+':'+name+'\n' for name in names).encode()))
    result={}
    for name in names:
        header=raw.readline().decode().split()
        if len(header)!=3 or header[1]!='blob':raise ValueError('historical source blob missing: '+name)
        data=raw.read(int(header[2]))
        if raw.read(1)!=b'\n':raise ValueError('malformed Git blob stream')
        result[name]=sha256(data).hexdigest()
    if raw.read():raise ValueError('extra Git blob bytes')
    return result


def required_historical_files(commit):
    paths=subprocess.check_output(old.reader.GIT+['ls-tree','-r','-z','--name-only',commit],cwd=ROOT).decode().split('\0')
    prefixes=[p.relative_to(ROOT).as_posix()+'/' for p in benchmark.PACKAGE_ROOTS]
    return {p for p in paths if p and '__pycache__' not in Path(p).parts and (
        p=='scripts/run_gazebo_physics_benchmark.py' or any(p.startswith(root) for root in prefixes)
        and (Path(p).suffix.lower() in benchmark.SOURCE_SUFFIXES or Path(p).name=='CMakeLists.txt'))}


def historical_checker(commit,code_files):
    mandatory=required_historical_files(commit)
    def check(manifest,config,requested):
        files=manifest['files']
        if requested!=commit or config['source_commit']!=commit or not mandatory.issubset(files):
            raise ValueError('historical source identity or original coverage differs')
        digest=sha256()
        for name,value in sorted(files.items()):
            if name not in code_files or value!=code_files[name]:raise ValueError('historical file/hash differs: '+name)
            digest.update(name.encode()+b'\0'+value.encode()+b'\n')
        if digest.hexdigest()!=manifest['sha256'] or config['source_sha256']!=manifest['sha256']:
            raise ValueError('historical source manifest digest differs')
    return check


def equivalent_files(code_files):
    changed=[name for name,value in code_files.items()
        if not (ROOT/name).is_file() or sha256((ROOT/name).read_bytes()).hexdigest()!=value]
    if changed:raise ValueError('execution/grading bytes changed: '+', '.join(changed[:8]))


def verify_registered_execution(origin):
    commit=origin['runtime']['source_commit'];files=origin['code_files']
    if not (required_historical_files(commit)|set(GRADERS)).issubset(files):
        raise ValueError('registered execution/grading coverage was reduced')
    if git_blobs(commit,files)!=files:raise ValueError('registered execution hashes differ from historical Git')
    equivalent_files(files)


def verify_model_assets(assets):
    from ament_index_python.packages import get_package_share_directory
    for uri,expected in assets.items():
        parsed=urlsplit(uri)
        if parsed.scheme!='package' or not parsed.netloc or parsed.query or parsed.fragment:
            raise ValueError('unrecognized registered collision asset URI')
        relative=Path(parsed.path.lstrip('/'))
        if '..' in relative.parts:raise ValueError('collision asset escapes package')
        package=Path(get_package_share_directory(parsed.netloc)).resolve()
        path=(package/relative).resolve()
        if not path.is_relative_to(package) or sha256(path.read_bytes()).hexdigest()!=expected:
            raise ValueError('registered collision mesh changed: '+uri)


def replay_legacy(base,qualified,origin):
    commit=origin['runtime']['source_commit'];runtime=origin['runtime']
    checker=historical_checker(commit,origin['code_files']);counts={}
    for label,directory in [('cohort',base),('qualification',qualified)]:
        frozen=flow.read(directory/'plan.json');journal=flow.read(directory/'journal.json')
        protocol.validate_journal(frozen,journal)
        recorded_runtime=flow.read(directory/'runtime_identity.json')
        if protocol.canonical(recorded_runtime)!=protocol.canonical(runtime):raise ValueError('legacy qualification/runtime differs')
        corpus=protocol.make_corpus(frozen,journal,runtime)
        if protocol.canonical(corpus)!=protocol.canonical(flow.read(directory/'corpus.json')):
            raise ValueError('legacy corpus replay differs')
        old.verify_inputs(directory,corpus,runtime)
        count=0
        for row in journal['sources']:
            if row['status']!='RECORDED' or row['verdict']['passed'] is not True:raise ValueError('legacy source not complete')
            actual=old.grade_source_capture(directory/'sources'/row['scene_id'],row,commit,runtime,
                acquisition_plan=frozen,return_code=row['collector_return_code'],source_check=checker)
            if protocol.canonical(actual)!=protocol.canonical(row['verdict']):raise ValueError('legacy source verdict changed')
        by_scene={b['scene_id']:b for b in corpus['body']['inputs']}
        for row in journal['tasks']:
            if row['status']!='RECORDED':continue
            snapshot=old.load_snapshot(directory/'sources'/row['scene_id']/'snapshot.json')
            actual=old.reader.grade_capture(directory/'captures'/row['case_id'],row['backend'],commit,snapshot,
                source_check=checker,return_code=row['collector_return_code'],expected_runtime=runtime,
                scene_context=by_scene[row['scene_id']]['context'],execution_profile=origin['plan']['body']['execution_profile'])
            if protocol.canonical(actual)!=protocol.canonical(row['verdict']):raise ValueError('legacy task verdict changed: '+row['case_id'])
            if label=='qualification' and not actual['passed']:raise ValueError('legacy qualification failed')
            count+=1
        if label=='qualification' and (count!=6 or len(journal['sources'])!=3):raise ValueError('legacy qualification incomplete')
        counts[label]=dict(sources=len(journal['sources']),recorded_tasks=count)
    return counts


def audit(legacy_dir,qualification_dir,pause_dir,*,replay=True):
    legacy_dir=Path(legacy_dir).resolve();qualification_dir=Path(qualification_dir).resolve();pause_dir=Path(pause_dir).resolve()
    frozen=flow.read(legacy_dir/'plan.json');journal=flow.read(legacy_dir/'journal.json')
    pause=flow.read(pause_dir/'checkpoint.json');inventory=flow.inventory(legacy_dir)
    saved=flow.read(pause_dir/'run_inventory.json')
    if inventory!={name:r['sha256'] for name,r in saved.items()}:raise ValueError('legacy files differ from explicit pause inventory')
    for name,value in flow.read(pause_dir/'checkpoint_manifest.json').items():
        if sha256((pause_dir/name).read_bytes()).hexdigest()!=value:raise ValueError('pause checkpoint changed')
    files={};assets={}
    for directory in (legacy_dir,qualification_dir):
        for path in directory.rglob('source_manifest.json'):
            for name,value in flow.read(path)['files'].items():
                if name in files and files[name]!=value:raise ValueError('legacy source captures mix code versions')
                files[name]=value
        for path in directory.rglob('model_inputs.json'):
            for uri,value in flow.read(path)['collision_mesh_files'].items():
                if uri in assets and assets[uri]!=value:raise ValueError('legacy captures mix collision geometry')
                assets[uri]=value
    commit=frozen['body']['source_commit']
    if git_blobs(commit,files)!=files:raise ValueError('legacy source bindings differ from historical Git')
    files.update(git_blobs(commit,GRADERS));equivalent_files(files);verify_model_assets(assets)
    runtime=old.runtime_identity();original_runtime=flow.read(legacy_dir/'runtime_identity.json')
    if protocol.canonical(bridge.runtime_payload(runtime))!=protocol.canonical(bridge.runtime_payload(original_runtime)):
        raise ValueError('compiled binaries, selected sensor or registered dependency versions changed')
    origin=dict(plan=frozen,journal=journal,corpus=flow.read(legacy_dir/'corpus.json'),runtime=original_runtime,
        pause=pause,cohort_files=inventory,qualification_files=flow.inventory(qualification_dir),
        pause_files=flow.inventory(pause_dir),code_files=files,model_assets=assets,
        legacy_directory=str(legacy_dir),qualification_directory=str(qualification_dir),pause_directory=str(pause_dir))
    bridge.validate_origin(origin)
    counts=replay_legacy(legacy_dir,qualification_dir,origin) if replay else None
    return origin,runtime,dict(policy=bridge.POLICY,execution_source_commit=runtime['source_commit'],
        input_source_commit=commit,execution_files_verified=len(files),collision_assets_verified=len(assets),legacy_files_verified=len(inventory),
        physical_bytes_equivalent=True,replayed=counts,dirty=runtime['dirty'],dispatch_performed=False,
        old_v1_gate_awarded=False,formal_gate_awarded=False)


class Adapter:
    completed_gate='PASS_BRIDGE'
    def __init__(self,store):self.store=store

    def current_identity(self,store,signals=None):
        if store.corpus is None:raise ValueError('legacy import is incomplete; no dispatch')
        runtime=runner.metadata_call(store,'bridge execution identity',old.runtime_identity,signals)
        if protocol.canonical(runtime)!=protocol.canonical(store.plan['body']['runtime']):raise ValueError('bridge source/runtime changed')
        verify_registered_execution(store.plan['body']['origin'])
        verify_model_assets(store.plan['body']['origin']['model_assets'])
        store.verify_evidence()
        old.verify_inputs(store.root/'legacy',store.corpus,store.plan['body']['origin']['runtime'])
        return runtime

    def qualification_reference(self,path,commit,runtime,profile):
        store=self.store;body=store.plan['body'];origin=body['origin']
        if (commit!=body['source_commit'] or profile!=body['execution_profile']
                or protocol.canonical(runtime)!=protocol.canonical(body['runtime'])):
            raise ValueError('bridge qualification execution identity differs')
        counts=replay_legacy(store.root/'legacy',store.root/'legacy_qualification',origin)
        if counts['qualification']['recorded_tasks']!=6:raise ValueError('qualification replay incomplete')
        return body['qualification']

    def command(self,store,group,row,output):
        if group!='tasks':raise ValueError('bridge must reuse sealed legacy sources, not acquire replacements')
        return [sys.executable,'scripts/run_legacy_bridge_capture.py','--bridge-dir',str(store.root),'--case-id',row['case_id']]

    def verify_capture_source(self,manifest,config,commit):
        old.reader.verify_source(manifest,config,commit)

    def grade(self,store,group,row,output,code):
        if group!='tasks':raise ValueError('unexpected source execution in bridge')
        body=store.plan['body'];origin=body['origin']
        source=runner.source_dir(store,row['scene_id']);snapshot=old.load_snapshot(source/'snapshot.json')
        context=next(b['context'] for b in store.corpus['body']['inputs'] if b['scene_id']==row['scene_id'])
        def execution_source_check(manifest,config,input_commit):
            if input_commit!=origin['runtime']['source_commit']:raise ValueError('legacy input version differs')
            self.verify_capture_source(manifest,config,body['source_commit'])
        value=old.reader.grade_capture(output,row['backend'],origin['runtime']['source_commit'],snapshot,
            source_check=execution_source_check,return_code=code,expected_runtime=body['runtime'],scene_context=context,
            execution_profile=body['execution_profile'])
        model_path=output/'model_inputs.json'
        if row['backend']=='native' or model_path.exists():
            model=flow.read(model_path)
            if model['collision_mesh_files']!=origin['model_assets']:
                raise ValueError('new attempt uses unregistered collision assets')
        if row['backend']=='python':
            verify_model_assets(origin['model_assets'])
            value['bridge_collision_asset_scope']='registered package meshes; Python producer has no runtime model sidecar'
        lineage_path=self.lineage_path(store,row)
        expected=lineage(store,row,snapshot)
        if protocol.canonical(flow.read(lineage_path))!=protocol.canonical(expected):
            raise ValueError('new attempt execution/input lineage changed')
        value['bridge_execution_lineage']=expected
        return value

    @staticmethod
    def lineage_path(store,row):
        return store.root/'lineage'/f"{row['case_id']}-{row['attempts'][-1]['attempt']:03d}.json"

    def sidecars(self,store,group,row,output):
        path=self.lineage_path(store,row)
        return (path,) if path.exists() else ()


def lineage(store,row,snapshot):
    return dict(policy=bridge.SPEC['metadata_adapter'],bridge_plan_id=store.plan['plan_id'],
        execution_source_commit=store.plan['body']['source_commit'],
        input_capture_source_commit=snapshot['body']['source_commit'],legacy_plan_id=store.base['plan_id'],
        case_id=row['case_id'],attempt=row['attempts'][-1]['attempt'],snapshot_id=snapshot['snapshot_id'],
        registered_code_sha256=flow.digest(store.plan['body']['origin']['code_files']),
        physical_code_changed=False,original_gate_awarded=False)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path)
    parser.add_argument('--legacy-dir',type=Path)
    parser.add_argument('--qualification-dir',type=Path)
    parser.add_argument('--pause-checkpoint',type=Path)
    parser.add_argument('--report',type=Path)
    parser.add_argument('--import-data',action='store_true')
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--resume',action='store_true')
    parser.add_argument('--acknowledge-interruption')
    controls=parser.add_mutually_exclusive_group()
    controls.add_argument('--pause',action='store_true');controls.add_argument('--pause-now',action='store_true')
    controls.add_argument('--status',action='store_true')
    parser.add_argument('--reason',default='user bridge pause')
    args=parser.parse_args(argv)
    if args.acknowledge_interruption and (not args.resume or not args.execute):
        parser.error('interruption acknowledgement requires --resume --execute')
    if args.resume or args.pause or args.pause_now or args.status:
        if not args.output_dir:parser.error('--output-dir required')
        if args.legacy_dir or args.qualification_dir or args.pause_checkpoint or args.import_data:
            parser.error('continuation uses frozen import metadata; origin flags cannot change')
        if not args.output_dir.resolve().is_relative_to(ROOT/'artifacts/runs'):
            parser.error('bridge must be inside ignored artifacts/runs')
        store=bridge.BridgeSession(args.output_dir)
        if args.pause or args.pause_now:store.request_pause('cancel' if args.pause_now else 'boundary',args.reason)
        if not args.execute:
            value=store.summary();value['writer_active']=store.writer_active();print(protocol.canonical(value));return 0
        if not args.resume or args.pause or args.pause_now or args.status:parser.error('execution requires explicit --resume')
        code=runner.run(store,resume=True,acknowledge=args.acknowledge_interruption,adapter=Adapter(store))
        print(protocol.canonical(store.summary()));return code
    if args.execute:parser.error('audit/import never executes; use a separate --resume --execute invocation')
    if not args.legacy_dir or not args.qualification_dir or not args.pause_checkpoint:
        parser.error('audit requires --legacy-dir, --qualification-dir and --pause-checkpoint')
    origin,runtime,report=audit(args.legacy_dir,args.qualification_dir,args.pause_checkpoint)
    if args.report:flow.atomic(args.report,report)
    if args.import_data:
        if runtime['dirty']:parser.error('commit bridge software before freezing imported execution identity')
        if not args.output_dir or not args.output_dir.resolve().is_relative_to(ROOT/'artifacts/runs'):
            parser.error('new ignored --output-dir inside artifacts/runs required')
        frozen=bridge.plan(runtime['source_commit'],runtime,origin)
        store=bridge.import_session(args.output_dir,frozen,legacy_dir=args.legacy_dir,
            qualification_dir=args.qualification_dir,pause_dir=args.pause_checkpoint)
        print(protocol.canonical(store.summary()))
    else:print(protocol.canonical(report))
    return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,OSError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
