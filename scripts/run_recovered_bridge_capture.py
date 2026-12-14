#!/usr/bin/env python3
"""One owned capture from an explicit known-terminal recovery ledger."""
import argparse
import importlib
import os
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
import run_known_terminal_recovery as runner
from run_legacy_bridge_capture import input_gate
from panda_manipulation import known_terminal_recovery as recovery,resumable_experiment as flow
from panda_manipulation import regression_scene as scene,execution_profiles as profiles
from panda_manipulation.experiment_process import TAG


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-dir',type=Path,required=True);parser.add_argument('--case-id',required=True)
    args=parser.parse_args(argv);store=recovery.RecoverySession(args.session_dir)
    if (os.environ.get(TAG)!=store.plan['plan_id'] or not store.writer_active()
            or store.state!='RUNNING' or store.active!=('tasks',args.case_id)):
        raise ValueError('recovery capture requires its live owning dispatcher and active task')
    adapter=runner.Adapter(store);adapter.current_identity(store)
    row=store.row('tasks',args.case_id);output=store.root/row['attempts'][-1]['directory']
    source=runner.cli.runner.source_dir(store,row['scene_id']);snapshot=runner.cli.old.load_snapshot(source/'snapshot.json')
    flow.atomic(adapter.lineage_path(store,row),runner.cli.lineage(store,row,snapshot))
    command=profiles.command(scene.command(row['backend'],row['scene_id'],output,source/'snapshot.json',sys.executable),
        row['backend'],store.plan['body']['execution_profile'])
    original=scene.require_task_input;previous=sys.argv
    try:
        scene.require_task_input=input_gate(original,store,row,snapshot)
        module=importlib.import_module('run_mtc_gazebo_smoke' if row['backend']=='native' else 'run_shared_hand_python_smoke')
        sys.argv=[command[1],*command[2:]];return module.main()
    finally:sys.argv=previous;scene.require_task_input=original


if __name__=='__main__':raise SystemExit(main())
