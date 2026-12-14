#!/usr/bin/env python3
"""Owned, measured moving-arm stop qualification under the eight-worker runtime."""
import sys
from run_moving_stop_regression import EightWorkerStopSession,main

if __name__=='__main__':
    try:raise SystemExit(main(session_type=EightWorkerStopSession))
    except (OSError,ValueError,KeyError,TypeError) as exc:
        print('REFUSED:',exc,file=sys.stderr)
        raise SystemExit(2)
