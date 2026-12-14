from types import SimpleNamespace

import pytest

from panda_manipulation.guarded_geometry_read import read_geometry_until_deadline


class Future:
    def add_done_callback(self, callback):
        self.callback = callback

    def result(self):
        if isinstance(self.value, Exception):
            raise self.value
        return self.value

    def deliver(self, value):
        self.value = value
        self.callback(self)


class Clock:
    def __init__(self):
        self.now = 0.0
        self.timers = []

    def schedule(self, interval, callback):
        timer = SimpleNamespace(interval=interval,when=self.now+interval,callback=callback,disposed=False)
        self.timers.append(timer)
        return timer

    def advance(self, target):
        while True:
            ready = [timer for timer in self.timers if not timer.disposed and timer.when<=target]
            if not ready:
                self.now = target
                return
            timer = min(ready,key=lambda item:item.when)
            self.now = timer.when
            timer.when += timer.interval
            timer.callback()


def read(*, available=True):
    clock = Clock()
    pending,removed,success,failures,attempts = [],[],[],[],[]

    def request(_):
        future = Future()
        pending.append(future)
        return future

    client = SimpleNamespace(service_is_ready=lambda:available,call_async=request,remove_pending_request=removed.append)
    read_geometry_until_deadline(client,object(),remaining_s=lambda:5.0-clock.now,
        schedule=clock.schedule,dispose_timer=lambda timer:setattr(timer,'disposed',True),
        retry_period_s=1.2,received=success.append,failed=failures.append,attempted=attempts.append)
    return clock,pending,removed,success,failures,attempts


@pytest.mark.parametrize('arrival', [.04,1.151])
def test_valid_geometry_before_the_real_deadline_is_not_discarded(arrival):
    clock,pending,removed,success,failures,attempts = read()
    clock.advance(arrival)
    pending[0].deliver('complete geometry')
    clock.advance(6.)
    assert len(pending)==1 and not removed and attempts==[5.]
    assert success==['complete geometry'] and not failures
    assert all(timer.disposed for timer in clock.timers)


def test_retry_can_win_and_closed_window_ignores_original_reply():
    clock,pending,removed,success,failures,_ = read()
    clock.advance(1.2)
    assert len(pending)==2
    pending[1].deliver('replacement geometry')
    pending[0].deliver('delayed original')
    clock.advance(6.)
    assert success==['replacement geometry'] and not failures
    assert removed==[pending[0]]


def test_one_rpc_failure_does_not_mask_another_ready_reply():
    clock,pending,_,success,failures,_ = read()
    clock.advance(1.2)
    pending[0].deliver(RuntimeError('first read lost'))
    pending[1].deliver('complete geometry')
    assert success==['complete geometry'] and not failures


def test_lost_responses_keep_original_cadence_and_are_detached_at_cutoff():
    clock,pending,removed,success,failures,attempts = read()
    clock.advance(5.0)
    assert attempts==pytest.approx([5.0,3.8,2.6,1.4,.2])
    assert len(pending)==5 and removed==pending
    for future in pending:
        future.deliver('late geometry')
    clock.advance(8.0)
    assert not success and failures==['service response timed out']
    assert all(timer.disposed for timer in clock.timers)


def test_late_callback_cannot_beat_the_deadline_timer():
    clock,pending,_,success,failures,_ = read()
    clock.now=5.001
    pending[0].deliver('too late')
    assert not success and failures==['service response timed out']


def test_unavailable_service_keeps_the_original_retry_reason():
    clock,pending,_,success,failures,attempts = read(available=False)
    assert not pending and not success and not attempts
    assert failures==['service unavailable'] and all(timer.disposed for timer in clock.timers)
