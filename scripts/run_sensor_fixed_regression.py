#!/usr/bin/env python3
"""Plan by default; v2 input/sensor fixed cohort requires same-source qualification."""
import argparse
from hashlib import sha256
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation import sensor_regression as fixed
from panda_manipulation import sensor_runtime
from panda_manipulation.controlled_target_snapshot import load_snapshot
import run_fixed_regression as legacy

DEFAULT_SNAPSHOT=ROOT/'artifacts/baselines/shared_sensor_runtime_20261018/evidence/captures/serialized_source_01/snapshot.json'


def runtime_identity():
    value=legacy.runtime_identity()
    selection=sensor_runtime.select_sensor_library(ROOT,fixed.SPEC['sensor_implementation'])
    frozen=sensor_runtime.freeze_sensor_runtime(selection)
    world,binding,method=sensor_runtime.prepare_sensor_world(legacy.WORLD.read_bytes(),selection,fixed.SPEC['sensor_binding'])
    if (frozen['sdk_sha256']!=fixed.SPEC['sdk_sha256'] or selection['sha256']!=fixed.SPEC['sensor_sha256']
            or binding['base_world_sha256']!=fixed.SPEC['base_world_sha256'] or sha256(world).hexdigest()!=fixed.SPEC['fixed_world_sha256']):
        raise ValueError('actual v2 world/runtime differs from frozen protocol')
    if legacy.git('rev-parse','HEAD:src/panda_gazebo_sensors')!=legacy.git('rev-parse',fixed.SPEC['candidate_source_commit']+':src/panda_gazebo_sensors'):
        raise ValueError('candidate source tree differs')
    return dict(value,selected_sensor_runtime=frozen,derived_world_sha256=sha256(world).hexdigest())


def grade_capture(base,backend,commit,snapshot,**options):
    return legacy.grade_capture(base,backend,commit,snapshot,protocol_context=fixed.protocol_manifest(),**options)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--snapshot-file',type=Path,default=DEFAULT_SNAPSHOT)
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--readiness-native',type=Path)
    parser.add_argument('--readiness-python',type=Path)
    args=parser.parse_args(argv);out=args.output_dir.resolve()
    if out.exists() or not out.is_relative_to(ROOT/'artifacts/runs'):parser.error('new ignored output required; no resume/replacement')
    commit=legacy.git('rev-parse','HEAD')
    if legacy.git('status','--porcelain'):parser.error('commit source before freezing v2 plan')
    snapshot=load_snapshot(args.snapshot_file.resolve())
    frozen=fixed.plan(commit,snapshot)
    if legacy.read(ROOT/'docs/regression_cohorts_v2.json')!=fixed.protocol_manifest():parser.error('committed v2 protocol differs from generator')
    journal=fixed.initial_journal(frozen);out.mkdir(parents=True)
    legacy.write(out/'plan.json',frozen);legacy.write(out/'input_snapshot.json',snapshot)
    def persist(rows,halt):
        legacy.write(out/'journal.json',rows)
        legacy.write(out/'summary.json',dict(fixed.summary(rows),halt_reason=halt,execute_requested=args.execute))
        csv,markdown=fixed.reports(rows)
        legacy.write_text(out/'attempts.csv',csv);legacy.write_text(out/'report.md',markdown)
    persist(journal,None)
    if not args.execute:
        print('PLAN ONLY v2: twenty fixed positions remain UNRUN; no ROS process launched.');return 0
    if args.readiness_native is None or args.readiness_python is None:
        persist(journal,'same-source untraced v2 native/Python qualification required');return 2
    def identity():
        return dict(runtime_identity(),input_snapshot_sha256=sha256((out/'input_snapshot.json').read_bytes()).hexdigest(),
                    plan_file_sha256=sha256((out/'plan.json').read_bytes()).hexdigest())
    try:
        frozen_runtime=identity()
        readiness={backend:grade_capture(path.resolve(),backend,commit,snapshot,expected_runtime=frozen_runtime)
            for backend,path in (('native',args.readiness_native),('python',args.readiness_python))}
    except Exception as error:
        persist(journal,'qualification inspection: '+type(error).__name__+': '+str(error));return 2
    legacy.write(out/'readiness.json',readiness);legacy.write(out/'runtime_identity.json',frozen_runtime)
    if frozen_runtime['dirty'] or not all(row['passed'] for row in readiness.values()):
        persist(journal,'same-source untraced v2 qualification failed; no dispatch');return 2
    def invoke(case):
        destination=out/'captures'/case['case_id']
        if destination.exists():raise ValueError('existing capture cannot be replaced')
        print('Starting '+case['case_id'],flush=True)
        with (out/(case['case_id']+'_runner.log')).open('x') as output:
            return subprocess.run(fixed.command(case,destination,out/'input_snapshot.json',sys.executable),cwd=ROOT,
                                  stdout=output,stderr=subprocess.STDOUT).returncode
    report,halt=fixed.execute(frozen,journal,identity=identity,frozen_identity=frozen_runtime,invoke=invoke,
        grade=lambda case,code:grade_capture(out/'captures'/case['case_id'],case['backend'],commit,snapshot,
                                            return_code=code,expected_runtime=frozen_runtime),persist=persist)
    print(dict(report,halt_reason=halt),flush=True)
    return 0 if not halt and all(value['gate']=='PASS' for value in report['backends'].values()) else 1


if __name__=='__main__':raise SystemExit(main())
