#!/usr/bin/env python3
"""Run one formal family only after all four same-source pad qualifications replay."""
import argparse
from copy import deepcopy
import fcntl
from pathlib import Path
import sys
import uuid

import run_moving_stop_regression as stop
import run_pad_qualification as normal
from panda_manipulation import bounded_obstacle_qualification as bounded, pad_release_admission as admission
from panda_manipulation import execution_profiles as profiles, regression_scene, resumable_experiment as flow
from panda_manipulation import qualified_python_success as success_path
from panda_manipulation.rgbd_bridge_partition import EXIT_OPTION,ORDERED_EXIT_POLICIES,exit_runtime


ROOT=normal.base.ROOT
NORMAL_POLICY='flat_pad_formal_grasp_session_v1'
STOP_POLICY='flat_pad_formal_stop_session_v1'


def formal_plan(runtime,family,run_id,certificate,*,directory=None):
    exit_runtime(runtime)
    refs=admission.validate(certificate,runtime)
    commit=runtime['source_commit']
    if family=='stop':
        return stop.plan(commit,'cohort',run_id,runtime,obstacle_ref=refs['obstacle'],qualification=refs['stop'],
            directory=directory,acquisition_protocol=stop.protocol.pad,session_policy=STOP_POLICY,formal_admission=certificate)
    registry=bounded.pad_formal_registry
    acquisition=registry.plan(commit,family,'cohort',run_id)
    value=normal.base.session_plan(commit,family,'cohort',run_id,runtime,acquisition,
        qualification=refs[family],directory=directory,policy=NORMAL_POLICY)
    return registry.envelope(dict(value['body'],formal_admission=deepcopy(certificate)),'plan_id')


def validate_plan(value):
    b=value['body'];a=b['acquisition_plan']['body']
    if value!=formal_plan(b['runtime'],a['family'],a['run_id'],b.get('formal_admission'),directory=b['directory']):
        raise ValueError('formal pad session plan differs')


class NormalSession(normal.Session):
    policy=NORMAL_POLICY
    cohort_protocol=bounded.pad_formal_registry
    validate=staticmethod(validate_plan)

    def summary(self):
        value=super().summary()
        value.update(policy=self.policy,formal_slots=value['planned_tasks'],
            release_family_passed=value['prospective_suite_limits_met'])
        return value


class StopSession(stop.PadStopSession):
    policy=STOP_POLICY
    validate=staticmethod(validate_plan)

    def summary(self):
        value=super().summary()
        value.update(policy=self.policy,formal_slots=value['planned_tasks'],
            release_family_passed=value['formal_stop_gate_passed'])
        return value


def private_dir(path):
    path=Path(path).resolve()
    parent=ROOT/'artifacts/runs'
    if path==parent or not path.is_relative_to(parent):
        raise ValueError('use a private artifacts/runs child directory')
    return path


def qualification_session(family,path):
    return (stop.PadStopSession if family=='stop' else normal.Session)(private_dir(path))


def verify_qualification_set(runtime,paths):
    if set(paths)!=set(admission.QUAL_COUNTS) or len({private_dir(p) for p in paths.values()})!=4:
        raise ValueError('four distinct qualification directories required')
    sessions={f:qualification_session(f,p) for f,p in paths.items()}
    # Reject mismatches before starting the expensive reads of the sealed captures.
    for f,store in sessions.items():
        body=store.plan['body'];b=store.base['body'];s=store.summary()
        target=admission.QUAL_COUNTS[f]
        if (body['runtime']!=runtime or body['source_commit']!=runtime['source_commit']
                or body['execution_profile']!=profiles.FULL_RESET or b['family']!=f or b['mode']!='qualification'
                or store.state!='COMPLETED' or len(b['tasks'])!=target or s['recorded_tasks']!=target
                or len(b['sources'])!=target//2 or s['source_successes']!=target//2
                or any(not row['verdict']['passed'] for row in store.rows['tasks'])):
            raise ValueError('same-source completed pad qualification required: '+f)
    refs={}
    for f,store in sessions.items():
        session,adapter=(stop.PadStopSession,stop.Adapter) if f=='stop' else (normal.Session,normal.Adapter)
        refs[f]=normal.base.qualification_reference(store.root,runtime['source_commit'],runtime,profiles.FULL_RESET,f,
            session_type=session,adapter_type=adapter)
    return admission.seal(runtime,refs)


def reverify(certificate,runtime):
    refs=admission.validate(certificate,runtime)
    if verify_qualification_set(runtime,{f:r['directory'] for f,r in refs.items()})!=certificate:
        raise ValueError('qualification receipts changed since formal declaration')
    return refs


class AllFamilyAdmission:
    # A new run has just replayed the same certificate before writing its plan.
    verified=None

    def qualification_reference(self,path,commit,runtime,profile):
        b=self.store.plan['body'];family=self.store.base['body']['family'];certificate=b['formal_admission']
        if commit!=runtime['source_commit'] or profile!=profiles.FULL_RESET:
            raise ValueError('formal execution identity differs')
        if self.verified==certificate:
            refs=admission.validate(certificate,runtime)
            for name,receipt in refs.items():
                s=qualification_session(name,receipt['directory']).summary()
                if (s['session_plan_id'],s['head_event_id'])!=(receipt['plan_id'],receipt['head_event_id']):
                    raise ValueError('qualification head changed after admission')
        else:
            refs=reverify(certificate,runtime)
        ref=refs[family]
        if Path(path).resolve()!=Path(ref['directory']).resolve():raise ValueError('formal family receipt mismatch')
        return ref


class NormalAdapter(AllFamilyAdmission,normal.Adapter):
    pass


class StopAdapter(AllFamilyAdmission,stop.Adapter):
    pass


def replay_formal(store,adapter):
    store.verify_evidence();normal.runner.verify_inputs(store)
    if store.state!='COMPLETED':raise ValueError('formal replay requires a completed family')
    for group in ('sources','tasks'):
        for row in store.rows[group]:
            if row['status']!='RECORDED':raise ValueError('missing formal slot')
            actual=adapter.grade(store,group,row,store.root/row['attempts'][-1]['directory'],row['collector_return_code'])
            if actual!=row['verdict']:raise ValueError('formal replay differs from sealed verdict')
    return dict(store.summary(),independent_formal_replay=True,
                admission_id=store.plan['body']['formal_admission']['admission_id'])


def audit_matrix(directory):
    root=private_dir(directory)
    stores={family:(StopSession if family=='stop' else NormalSession)(root/family)
            for family in admission.FORMAL_COUNTS}
    head=stores['fixed'].plan['body']
    cert=head['formal_admission'];runtime=head['runtime']
    for family,store in stores.items():
        b=store.plan['body'];s=store.summary()
        count=admission.FORMAL_COUNTS[family]
        if (b['runtime']!=runtime or b['formal_admission']!=cert or s['family']!=family or s['state']!='COMPLETED'
                or s['planned_tasks']!=count or s['recorded_tasks']!=count):
            raise ValueError('formal matrix needs 160 same-admission completed slots: '+family)
    reverify(cert,runtime)
    results={f:replay_formal(s,(StopAdapter if f=='stop' else NormalAdapter)(s)) for f,s in stores.items()}
    return dict(source_commit=runtime['source_commit'],admission_id=cert['admission_id'],formal_slots=160,
                physical_stop_matrix_passed=all(v['release_family_passed'] for v in results.values()),
                families=results,stable_acceptance_completed=False)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--family',choices=tuple(admission.FORMAL_COUNTS))
    p.add_argument('--output-dir',type=Path)
    p.add_argument('--audit-matrix',type=Path,help='replay four completed family directories under a common root')
    p.add_argument('--controller-clock-profile',type=Path)
    p.add_argument('--simulation-pacing-profile',choices=[regression_scene.PACED_055])
    p.add_argument('--target-pose-acquisition-profile',choices=[regression_scene.TARGET_POSE_100_HZ])
    p.add_argument(EXIT_OPTION,choices=ORDERED_EXIT_POLICIES)
    p.add_argument(success_path.OPTION,choices=(success_path.POLICY,))
    for family in admission.QUAL_COUNTS:p.add_argument('--'+family+'-qualification',type=Path)
    p.add_argument('--execute',action='store_true');p.add_argument('--resume',action='store_true')
    p.add_argument('--acknowledge-interruption')
    options=p.add_mutually_exclusive_group()
    for control in ('status','pause','pause-now','verify-formal'):options.add_argument('--'+control,action='store_true')
    a=p.parse_args(argv)
    paths={f:getattr(a,f+'_qualification') for f in admission.QUAL_COUNTS}
    control=a.status or a.pause or a.pause_now or a.verify_formal
    settings=(a.controller_clock_profile,a.simulation_pacing_profile,a.target_pose_acquisition_profile,
              a.control_bridge_exit_policy,a.qualified_python_success_path)
    if a.audit_matrix is not None:
        if (a.family or a.output_dir or any(settings) or any(paths.values())
                or a.resume or a.execute or a.acknowledge_interruption or control):p.error('matrix audit takes only its root')
        report=audit_matrix(a.audit_matrix)
        print(flow.legacy.canonical(report));return int(not report['physical_stop_matrix_passed'])
    if a.family is None or a.output_dir is None:p.error('formal family and output directory required')
    out=private_dir(a.output_dir)
    session,adapter=(StopSession,StopAdapter) if a.family=='stop' else (NormalSession,NormalAdapter)
    if a.acknowledge_interruption and not (a.resume and a.execute):p.error('acknowledgement requires resume execution')
    if a.resume or control:
        if any(setting is not None for setting in settings) or any(paths.values()):
            p.error('cannot replace a frozen admission')
        if (control and (a.execute or a.resume)) or (a.resume and not a.execute):p.error('resume requires execution; controls do not execute')
        store=session(out)
        if store.base['body']['family']!=a.family:raise ValueError('formal family cannot change')
        if a.pause or a.pause_now:store.request_pause('cancel' if a.pause_now else 'boundary','user requested formal pause')
        if control:
            if a.verify_formal:
                b=store.plan['body'];reverify(b['formal_admission'],b['runtime'])
                report=replay_formal(store,adapter(store))
                print(flow.legacy.canonical(report));return int(not report['release_family_passed'])
            print(flow.legacy.canonical(store.summary()));return 0
    else:
        if out.exists() or a.controller_clock_profile is None or None in paths.values():
            p.error('new formal session requires an empty directory, the clock and all four qualifications')
    with (ROOT/'artifacts/runs/normal_release_family.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        verified=None
        if not a.resume:
            runtime=normal.runtime_identity(a.controller_clock_profile,pacing=a.simulation_pacing_profile,
                                           target_pose=a.target_pose_acquisition_profile,
                                           bridge_exit=a.control_bridge_exit_policy,python_success_path=a.qualified_python_success_path)
            verified=verify_qualification_set(runtime,paths)
            store=session.create(out,formal_plan(runtime,a.family,uuid.uuid4().hex,verified))
            if not a.execute:print(flow.legacy.canonical(store.summary()));return 0
        driver=adapter(store);driver.verified=verified
        rc=normal.runner.run(store,resume=a.resume,acknowledge=a.acknowledge_interruption,adapter=driver)
    print(flow.legacy.canonical(store.summary()));return rc


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED:',error,file=sys.stderr);raise SystemExit(2)
