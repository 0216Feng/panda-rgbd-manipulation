#!/usr/bin/env python3
"""Separate same-model flat-pad qualification. Formal cohorts are not admitted here."""
import argparse
from functools import partial
from hashlib import sha256
from pathlib import Path
import re
import sys

import run_bounded_hand_obstacle as hand
from capture_controlled_rgbd_snapshot import SOURCE_EXIT_RUNTIME_KEY
from panda_manipulation import bounded_obstacle_qualification as bounded
from panda_manipulation import qualification_package_inventory as packages
from panda_manipulation import qualified_python_success as success_path, regression_scene
from panda_manipulation.admission_model import installed_descriptions
from panda_manipulation.finger_contact_geometry import FLAT,installed_pad_spawn_digest
from panda_manipulation.stock_pinch_support import verify_mount
from panda_manipulation.arm_stop_clock import POLICY as STOP_CLOCK_POLICY
from panda_manipulation.rgbd_bridge_partition import (
    EXIT_OPTION,EXIT_RUNTIME_KEY,ORDERED_EXIT_POLICIES,ORDERED_RECOVERY_RGBD_EXIT,ORDERED_TYPED_RGBD_EXIT_POLICIES,exit_runtime,
)


POLICY='bounded_hand_flat_pad_qualification_session_v1'
registry=bounded.pad_qualification_registry
base=hand.base
runner=hand.runner


def runtime_identity(clock, *, pacing=None, target_pose=None, bridge_exit=None, python_success_path=None):
    from run_fixed_regression import ROOT, WORLD, runtime_identity as execution_identity
    from panda_manipulation.sensor_runtime import bounded_pad_sensor_runtime

    inventory=packages.capture()
    render_runtime=bounded_pad_sensor_runtime(ROOT,WORLD.read_bytes())
    runtime=(hand.runtime_identity(clock) if render_runtime is None
             else hand.runtime_identity(clock,base_runtime=dict(execution_identity(),**render_runtime)))
    if pacing is not None:
        runtime[regression_scene.PACING_KEY]=pacing
    if target_pose is not None:
        runtime[regression_scene.TARGET_POSE_PROFILE_KEY]=target_pose
    regression_scene.world_options(runtime)
    xml,_=installed_descriptions(FLAT)
    verify_mount(xml,contact_profile=FLAT)
    runtime[bounded.PAD_MODEL_KEY]=sha256(xml.encode()).hexdigest()
    runtime[bounded.PAD_SPAWN_KEY]=installed_pad_spawn_digest()
    runtime[bounded.PAD_STOP_CLOCK_KEY]=STOP_CLOCK_POLICY
    if bridge_exit is not None:
        from owned_gazebo_attach import CONTROL_BRIDGE
        runtime[EXIT_RUNTIME_KEY]=dict(policy=bridge_exit,bridge_sha256=sha256(CONTROL_BRIDGE.read_bytes()).hexdigest())
        if bridge_exit in ORDERED_TYPED_RGBD_EXIT_POLICIES:
            from panda_manipulation.gazebo_stop_ack import (
                CLIENT_SHA_KEY,SUPERVISOR_SHA_KEY,client_digest,installed_client,supervisor_digest,
            )
            client = installed_client(recovery=True) if bridge_exit==ORDERED_RECOVERY_RGBD_EXIT else installed_client()
            runtime[EXIT_RUNTIME_KEY][CLIENT_SHA_KEY]=client_digest(client)
            if bridge_exit==ORDERED_RECOVERY_RGBD_EXIT:
                runtime[EXIT_RUNTIME_KEY][SUPERVISOR_SHA_KEY]=supervisor_digest()
            runtime[SOURCE_EXIT_RUNTIME_KEY]=dict(runtime[EXIT_RUNTIME_KEY])
        exit_runtime(runtime)
    runtime[packages.KEY]=inventory
    packages.verify(runtime)
    return success_path.bind_runtime(runtime, python_success_path)


def plan(commit,family,mode,run_id,runtime,*,qualification=None,directory=None):
    regression_scene.world_options(runtime)
    exit_runtime(runtime)
    success_path.runtime_policy(runtime)
    model=runtime.get(bounded.PAD_MODEL_KEY)
    if not isinstance(model,str) or not re.fullmatch('[0-9a-f]{64}',model):
        raise ValueError('sealed pad qualification requires an installed model fingerprint')
    frozen=runtime[bounded.RUNTIME_KEY]
    if frozen!=bounded.runtime_record(frozen['profile_path'],frozen['clock'],frozen['hand'],frozen['bridge']):
        raise ValueError('pad qualification runtime differs')
    return base.session_plan(commit,family,mode,run_id,runtime,registry.plan(commit,family,mode,run_id),
        qualification=qualification,directory=directory,policy=POLICY)


class Session(base.Session):
    policy=POLICY
    cohort_protocol=registry
    validate=staticmethod(partial(hand.validate,make_plan=plan))

    def summary(self):
        value=super().summary()
        passed=(self.state=='COMPLETED' and value['recorded_tasks']==len(self.rows['tasks']) and all(
            b['gate']=='DEVELOPMENT_PASS_SCENE' for b in value['backends'].values()))
        value.update(policy=POLICY,pad_qualification_passed=passed,formal_slots=0)
        return value


class Adapter(hand.Adapter):
    def current_identity(self,store,signals=None):
        runtime=store.plan['body']['runtime']
        clock=Path(runtime[bounded.RUNTIME_KEY]['profile_path'])
        return runner.current_identity(store,signals,runtime_identity=partial(
            runtime_identity,clock,**regression_scene.world_options(runtime),
            bridge_exit=(exit_runtime(runtime) or {}).get('policy'),python_success_path=success_path.runtime_policy(runtime)))


def main(argv=None):
    p=argparse.ArgumentParser(add_help=False,allow_abbrev=False)
    p.add_argument('--controller-clock-profile',type=Path)
    p.add_argument('--simulation-pacing-profile',choices=[regression_scene.PACED_055])
    p.add_argument('--target-pose-acquisition-profile',choices=[regression_scene.TARGET_POSE_100_HZ])
    p.add_argument(EXIT_OPTION,choices=ORDERED_EXIT_POLICIES)
    p.add_argument(success_path.OPTION,choices=(success_path.POLICY,))
    p.add_argument('--verify-qualification',type=Path)
    args,rest=p.parse_known_args(sys.argv[1:] if argv is None else argv)
    settings=(args.controller_clock_profile,args.simulation_pacing_profile,args.target_pose_acquisition_profile,args.control_bridge_exit_policy,
              args.qualified_python_success_path)
    if args.verify_qualification is not None:
        if rest or any(setting is not None for setting in settings):
            p.error('verification takes just a sealed run directory')
        store=Session(args.verify_qualification)
        b=store.plan['body']
        result=base.qualification_reference(store.root,b['source_commit'],b['runtime'],b['execution_profile'],
            store.base['body']['family'],session_type=Session,adapter_type=Adapter)
        print(registry.canonical(result));return 0
    if any(v in rest for v in ('--resume','--pause','--pause-now','--status')) and any(
            setting is not None for setting in settings):
        p.error('cannot replace runtime settings for a sealed run')
    def identify():
        if args.controller_clock_profile is None:raise ValueError('new pad plan requires the controller clock')
        return runtime_identity(args.controller_clock_profile,pacing=args.simulation_pacing_profile,
                                target_pose=args.target_pose_acquisition_profile,
                                bridge_exit=args.control_bridge_exit_policy,python_success_path=args.qualified_python_success_path)
    def no_cohort(*_):
        raise ValueError('formal pad slots require a separate same-model stop qualification')
    return base.main(rest,session_type=Session,adapter_type=Adapter,make_plan=plan,qualify=no_cohort,
        runtime_identity=identify,families=('fixed','random','obstacle'))


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
