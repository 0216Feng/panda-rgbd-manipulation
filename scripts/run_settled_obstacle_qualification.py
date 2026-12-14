"""New three-source, six-slot obstacle qualification with stationary Python transfer handoff."""
from functools import partial
import sys
import run_stock_obstacle_qualification as base
from panda_manipulation import settled_obstacle_qualification as protocol

POLICY='stock_pivot40_settled_obstacle_session_v1'
plan=partial(base.plan,registry=protocol,session_policy=POLICY)


class Session(base.Session):
    policy=POLICY
    cohort_protocol=protocol
    validate=staticmethod(partial(base.validate,registry=protocol,session_policy=POLICY))


if __name__=='__main__':
    try:raise SystemExit(base.goal.base.main(session_type=Session,adapter_type=base.Adapter,make_plan=plan))
    except (OSError,ValueError,KeyError,TypeError) as exc:
        print('REFUSED: '+str(exc),file=sys.stderr);raise SystemExit(2)
