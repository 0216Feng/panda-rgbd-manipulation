#!/usr/bin/env python3
"""Fresh obstacle qualification for bounded hand, quintic release and 8 verified SDK workers."""
import sys
from run_bounded_hand_obstacle import EightWorkerSession,eight_worker_plan,main


if __name__=='__main__':
    try:raise SystemExit(main(session_type=EightWorkerSession,make_plan=eight_worker_plan))
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
