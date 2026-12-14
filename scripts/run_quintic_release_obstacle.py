#!/usr/bin/env python3
"""Fresh obstacle qualification for the preregistered quintic release profile."""
import sys
from run_bounded_hand_obstacle import QuinticSession,main,quintic_plan

if __name__=='__main__':
    try:raise SystemExit(main(session_type=QuinticSession,make_plan=quintic_plan))
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr)
        raise SystemExit(2)
