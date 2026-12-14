#!/usr/bin/env python3
"""Independent same-model flat-pad moving-arm stop qualification."""
import sys

from run_moving_stop_regression import PadStopSession,main


if __name__=='__main__':
    try:raise SystemExit(main(session_type=PadStopSession))
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED:',error,file=sys.stderr);raise SystemExit(2)
