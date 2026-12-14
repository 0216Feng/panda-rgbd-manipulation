"""Prospective qualification and sixty-slot obstacle cohort for the post-plan contact hold."""
from functools import partial
import sys
import run_scene_handoff_qualification as sync
from panda_manipulation.settled_obstacle_qualification import held_registry as protocol

POLICY='postplan_contact_hold_obstacle_session_v1'
plan=partial(sync.base.plan,registry=protocol,session_policy=POLICY)


class Session(sync.Session):
    policy=POLICY
    cohort_protocol=protocol
    validate=staticmethod(partial(sync.base.validate,registry=protocol,session_policy=POLICY))


if __name__=='__main__':
    try:raise SystemExit(sync.base.goal.base.main(session_type=Session,adapter_type=sync.Adapter,make_plan=plan,
        qualify=partial(sync.qualification_reference,session_type=Session)))
    except (OSError,ValueError,KeyError,TypeError) as exc:
        print('REFUSED: '+str(exc),file=sys.stderr);raise SystemExit(2)
