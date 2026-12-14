#!/usr/bin/env python3
"""Explicitly induced simulator torque, not natural reliability or qualification."""
from copy import deepcopy
import sys
import run_native_refresh_diagnostic as base
from panda_manipulation import native_refresh_stress_diagnostic as protocol

POLICY='native_refresh_controlled_stress_session_v1'


def plan(commit,run_id,runtime,directory=None):
    body=deepcopy(base.plan(commit,run_id,runtime,directory)['body'])
    body.update(policy=POLICY,acquisition_plan=protocol.plan(commit,run_id),controlled_intervention=True,unmodified_operation=False)
    body['spec']['policy']=POLICY
    return protocol.envelope(body,'plan_id')


def validate(value):
    b=value['body'];expected=plan(b['source_commit'],b['acquisition_plan']['body']['run_id'],b['runtime'],b['directory'])
    if protocol.canonical(value)!=protocol.canonical(expected):raise ValueError('stress session changed')


class Session(base.Session):
    policy=POLICY
    validate=staticmethod(validate)
    cohort_protocol=protocol

    def summary(self):
        value=super().summary();value.update(policy=POLICY,controlled_intervention=True,unmodified_operation=False)
        return value


class Adapter(base.Adapter):
    def command(self,store,group,row,output):
        command=super().command(store,group,row,output)
        return command+(['--calibration-refresh-stress-profile',row['stress_profile']] if group=='tasks' else [])

    def grade(self,store,group,row,output,code):
        return super().grade(store,group,row,output,code,calibration_stress_profile=row.get('stress_profile') if group=='tasks' else None)


def main(argv=None):return base.main(argv,session_type=Session,adapter_type=Adapter,make_plan=plan)


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
