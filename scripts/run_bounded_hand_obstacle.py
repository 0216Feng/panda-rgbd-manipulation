#!/usr/bin/env python3
"""Run fresh bounded-hand obstacle qualification or its separately gated cohort."""
import argparse
from functools import partial
from pathlib import Path
import sys

import run_scene_handoff_qualification as sync
from panda_manipulation import bounded_obstacle_qualification as bounded

POLICY = 'bounded_hand_obstacle_session_v1'
base = sync.base.goal.base
runner = base.runner


def runtime_identity(profile_path, *, base_runtime=None):
    from ament_index_python.packages import get_package_share_directory
    from controller_clock_diagnostic import freeze
    from panda_manipulation.hand_effort_runtime import TaskEffortRuntime
    from panda_manipulation.rgbd_bridge_partition import partition
    runtime = runner.old.runtime_identity() if base_runtime is None else dict(base_runtime)
    path = profile_path.resolve(strict=True)
    installed = Path(get_package_share_directory('panda_manipulation')) / 'config/gazebo_bridge.yaml'
    tracked = base.ROOT / 'src/panda_manipulation/config/gazebo_bridge.yaml'
    raw = installed.read_bytes()
    if raw != tracked.read_bytes():
        raise ValueError('installed bridge differs from the declared source')
    runtime[bounded.RUNTIME_KEY] = bounded.runtime_record(
        path, freeze(path), TaskEffortRuntime.load_inputs(), partition(raw)[2])
    return runtime


def _plan(commit, family, mode, run_id, runtime, *, qualification=None, directory=None, registry, session_policy):
    frozen = runtime[bounded.RUNTIME_KEY]
    if frozen != bounded.runtime_record(frozen['profile_path'], frozen['clock'], frozen['hand'], frozen['bridge']):
        raise ValueError('bounded runtime declaration differs')
    if registry is bounded.eight_worker_nominal_registry:
        return base.session_plan(commit,family,mode,run_id,runtime,registry.plan(commit,family,mode,run_id),
            qualification=qualification,directory=directory,policy=session_policy)
    return sync.base.plan(commit,family,mode,run_id,runtime,qualification=qualification,
                          directory=directory,registry=registry,session_policy=session_policy)


plan=partial(_plan,registry=bounded.registry,session_policy=POLICY)


def validate(value,*,make_plan=plan):
    body = value['body']
    acquisition = body['acquisition_plan']['body']
    expected = make_plan(body['source_commit'],acquisition['family'],acquisition['mode'],acquisition['run_id'],
                    body['runtime'],qualification=body['qualification'],directory=body['directory'])
    if bounded.registry.canonical(value) != bounded.registry.canonical(expected):
        raise ValueError('bounded qualification/cohort plan differs')


class Session(sync.Session):
    policy = POLICY
    cohort_protocol = bounded.registry
    validate = staticmethod(validate)


class Adapter(sync.Adapter):
    def current_identity(self, store, signals=None):
        profile = Path(store.plan['body']['runtime'][bounded.RUNTIME_KEY]['profile_path'])
        return runner.current_identity(store, signals, runtime_identity=partial(runtime_identity, profile))

    def command(self, store, group, row, output):
        cmd = runner.command(store, group, row, output)
        if group == 'sources':
            return cmd
        cmd += ['--placement-goal-xy', *map(str, bounded.registry.parent.PLACEMENT_XY)]
        return store.cohort_protocol.task_command(cmd,row['backend'],runtime=store.plan['body']['runtime'])


QUINTIC_POLICY='bounded_hand_quintic_release_session_v1'
quintic_plan=partial(_plan,registry=bounded.quintic_registry,session_policy=QUINTIC_POLICY)


class QuinticSession(Session):
    policy=QUINTIC_POLICY
    cohort_protocol=bounded.quintic_registry
    validate=staticmethod(partial(validate,make_plan=quintic_plan))


EIGHT_WORKER_POLICY='bounded_hand_quintic_eight_worker_session_v1'
eight_worker_plan=partial(_plan,registry=bounded.eight_worker_registry,session_policy=EIGHT_WORKER_POLICY)


class EightWorkerSession(Session):
    policy=EIGHT_WORKER_POLICY
    cohort_protocol=bounded.eight_worker_registry
    validate=staticmethod(partial(validate,make_plan=eight_worker_plan))


NOMINAL_POLICY='bounded_hand_quintic_eight_worker_nominal_session_v1'
nominal_plan=partial(_plan,registry=bounded.eight_worker_nominal_registry,session_policy=NOMINAL_POLICY)


class EightWorkerNominalSession(base.Session):
    policy=NOMINAL_POLICY
    cohort_protocol=bounded.eight_worker_nominal_registry
    validate=staticmethod(partial(validate,make_plan=nominal_plan))

    def summary(self):
        value=super().summary()
        value['policy']=self.policy
        value['nominal_qualification_passed']=(self.base['body']['mode']=='qualification' and self.state=='COMPLETED'
            and value['task_unrun']==0 and all(b['gate']=='DEVELOPMENT_PASS_SCENE' for b in value['backends'].values()))
        return value


def main(argv=None,*,session_type=Session,make_plan=plan,families=None):
    # Resume takes the exact clock from the sealed plan, never a CLI override.
    argv = sys.argv[1:] if argv is None else argv
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--controller-clock-profile', type=Path)
    args, rest = parser.parse_known_args(argv)
    controls = ('--resume', '--pause', '--pause-now', '--status')
    if any(flag in rest for flag in controls) and args.controller_clock_profile is not None:
        parser.error('controller clock cannot be overridden during resume/control/status')

    def identify():
        if args.controller_clock_profile is None:
            raise ValueError('new declaration requires --controller-clock-profile')
        return runtime_identity(args.controller_clock_profile)

    options={} if families is None else {'families':families}
    return base.main(rest,session_type=session_type,adapter_type=Adapter,make_plan=make_plan,**options,
                     qualify=partial(sync.qualification_reference,session_type=session_type),runtime_identity=identify)


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError, TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr)
        raise SystemExit(2)
