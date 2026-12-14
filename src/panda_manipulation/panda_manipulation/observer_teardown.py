"""Bound collector-side ROS destruction after the owned launch and raw log have closed."""
from contextlib import contextmanager
import faulthandler
from math import isfinite
from time import monotonic
from .resumable_experiment import atomic

LIMIT_S=15.


@contextmanager
def observer_teardown(directory,destroy,shutdown,*,timeout=LIMIT_S):
    if not isfinite(timeout) or timeout<=0 or timeout>LIMIT_S:raise ValueError('invalid observer teardown limit')
    try:
        yield
    finally:
        path=directory/'observer_teardown.json'
        started=monotonic();record=dict(policy='post_launch_observer_teardown_v1',limit_s=timeout,state='STARTED')
        atomic(directory/'observer_teardown_started.json',record)
        with (directory/'observer_teardown_trace.log').open('x') as trace:
            # Python signal handlers cannot interrupt a C extension stuck joining a DDS thread.
            faulthandler.dump_traceback_later(timeout,exit=True,file=trace)
            try:
                try:destroy()
                finally:shutdown()
            finally:faulthandler.cancel_dump_traceback_later()
        elapsed=monotonic()-started
        if not 0<=elapsed<timeout:raise RuntimeError('observer teardown exceeded deadline')
        atomic(path,dict(record,state='COMPLETED',elapsed_s=elapsed))
