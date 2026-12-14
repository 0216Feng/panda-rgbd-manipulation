#!/usr/bin/env python3
"""Fresh connected-workcell obstacle qualification, with immutable purpose-bound sources and task resume."""
from functools import partial
import sys
import run_stock_obstacle_qualification as base
from panda_manipulation import connected_obstacle_qualification as protocol

POLICY='release_connected_stock_obstacle_session_v1'
plan=partial(base.plan,registry=protocol,session_policy=POLICY)


class Session(base.Session):
    policy=POLICY
    cohort_protocol=protocol
    validate=staticmethod(partial(base.validate,registry=protocol,session_policy=POLICY))


Adapter=base.Adapter
if __name__=='__main__':
    try:raise SystemExit(base.goal.base.main(session_type=Session,adapter_type=Adapter,make_plan=plan))
    except (OSError,ValueError,KeyError,TypeError) as exc:
        print('REFUSED: '+str(exc),file=sys.stderr);raise SystemExit(2)
