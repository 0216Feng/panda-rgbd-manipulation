#!/usr/bin/env python3
"""Fixed and stratified-random cohorts with the shared eight-worker release runtime."""
import sys
from run_bounded_hand_obstacle import EightWorkerNominalSession,main,nominal_plan


if __name__=='__main__':
    try:raise SystemExit(main(session_type=EightWorkerNominalSession,make_plan=nominal_plan,families=('fixed','random')))
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr)
        raise SystemExit(2)
