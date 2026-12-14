#!/usr/bin/env python3
"""One verified legacy-input capture. Only the input-commit metadata gate is adapted."""
import argparse
import importlib
import os
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
import run_legacy_random_bridge as bridge_runner
from panda_manipulation import legacy_experiment_bridge as bridge,resumable_experiment as flow
from panda_manipulation import regression_scene as scene,execution_profiles as profiles
from panda_manipulation.experiment_process import TAG


def input_gate(original,store,row,snapshot):
    def verified(scene_id,value,world,execution_commit):
        if (scene_id!=row['scene_id'] or execution_commit!=store.plan['body']['source_commit']
                or flow.digest(value)!=flow.digest(snapshot)):
            raise ValueError('bridge input identity differs')
        return original(scene_id,value,world,store.plan['body']['origin']['runtime']['source_commit'])
    return verified


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bridge-dir',type=Path,required=True);parser.add_argument('--case-id',required=True)
    args=parser.parse_args(argv);store=bridge.BridgeSession(args.bridge_dir)
    if (os.environ.get(TAG)!=store.plan['plan_id'] or not store.writer_active()
            or store.state!='RUNNING' or store.active!=('tasks',args.case_id)):
        raise ValueError('capture requires its live owning bridge dispatcher and active slot')
    adapter=bridge_runner.Adapter(store);adapter.current_identity(store)
    row=store.row('tasks',args.case_id);output=store.root/row['attempts'][-1]['directory']
    source=bridge_runner.runner.source_dir(store,row['scene_id'])
    snapshot=bridge_runner.old.load_snapshot(source/'snapshot.json')
    record=bridge_runner.lineage(store,row,snapshot)
    flow.atomic(adapter.lineage_path(store,row),record)
    original=scene.require_task_input
    scene.require_task_input=input_gate(original,store,row,snapshot)
    command=profiles.command(scene.command(row['backend'],row['scene_id'],output,source/'snapshot.json',sys.executable),
        row['backend'],store.plan['body']['execution_profile'])
    previous=sys.argv
    try:
        module=importlib.import_module('run_mtc_gazebo_smoke' if row['backend']=='native' else 'run_shared_hand_python_smoke')
        sys.argv=[command[1],*command[2:]]
        return module.main()
    finally:
        sys.argv=previous;scene.require_task_input=original


if __name__=='__main__':raise SystemExit(main())
