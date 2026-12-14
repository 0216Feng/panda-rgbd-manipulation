"""Only cold read-only controller discovery may consume part of the original RPC window."""

from types import SimpleNamespace

from controller_manager_msgs.srv import ListControllers
import pytest

from panda_manipulation.computation_budget import ComputationBudget
from panda_manipulation.hand_effort_control import ControllerConfiguration


class Node:
    def __init__(self):
        self.now = 0.
        self.active = True
        self.providers = 0
        self.ready = False
        self.timer = None
        self.sent = []
        self.computation_budget = ComputationBudget(clock=lambda:self.now)
        self.computation_budget.start()

    def create_client(self, _, name):
        return SimpleNamespace(srv_name=name,service_is_ready=lambda:self.ready)

    def count_services(self, name):
        assert name=='/controller_manager/list_controllers'
        return self.providers

    def create_timer(self, interval, callback, *, clock):
        timer=SimpleNamespace(callback=callback,cancelled=False)
        timer.cancel=lambda:setattr(timer,'cancelled',True)
        assert interval==.02 and self.timer is None
        self.timer=timer
        return timer

    def destroy_timer(self,timer):
        assert timer is self.timer and timer.cancelled
        self.timer=None

    def call_place_precheck_service(self,client,request,success,failure,**options):
        self.sent.append((client,request,success,failure,options))


def setup(at=0.):
    n=Node()
    n.now=at
    config=ControllerConfiguration(n,clock=lambda:n.now)
    config.state='CONFIGURING'
    successes,failures=[],[]
    config.failure=failures.append
    return n,config,successes,failures


def submit(config,successes):
    config.rpc('active_controller',config.list,ListControllers.Request(),successes.append,wait_for_initial_list=True)


def test_delayed_discovery_uses_only_the_remaining_rpc_window():
    n,config,success,failed=setup()
    submit(config,success)
    waiting=n.timer
    assert not n.sent and config.pending and waiting is not None
    n.now=.25;n.providers=1;n.ready=False
    waiting.callback()
    assert not n.sent
    n.now=.4;n.ready=True
    waiting.callback()
    assert waiting.cancelled and n.timer is None and len(n.sent)==1
    assert n.sent[0][-1]==dict(timeout_s=pytest.approx(.6),remove_pending_on_failure=True)
    waiting.callback()
    assert len(n.sent)==1
    n.now=.6
    response=ListControllers.Response()
    n.sent[0][2](response)
    assert success==[response] and not failed and not config.pending
    assert config.events[0]['accepted'] and config.events[0]['requested_monotonic_s']==0.
    assert [x['kind'] for x in n.computation_budget.events]==['start','admission']


@pytest.mark.parametrize('mode',('missing','duplicate','budget_expired','stopped'))
def test_no_request_when_discovery_cannot_be_admitted(mode):
    n,config,success,failed=setup(39.8 if mode=='budget_expired' else 0.)
    submit(config,success)
    waiting=n.timer
    assert waiting and not n.sent
    if mode=='stopped':
        config.stop('task terminal')
        n.providers=1;n.ready=True
    elif mode=='duplicate':
        n.now=.3;n.providers=2;n.ready=True
    elif mode=='budget_expired':
        n.now=40.
    else:
        n.now=1.
    waiting.callback()
    assert not n.sent and not success and not config.pending and waiting.cancelled
    if mode=='stopped':
        assert not failed and config.state=='STOPPED' and config.events[-1]['pending_rpc'] is False
    else:
        assert len(failed)==1 and config.state=='FAILED'
        assert {'missing':'original one-second','duplicate':'multiple providers','budget_expired':'computation budget'}[mode] in failed[0]


def test_ready_but_late_response_still_refuses_original_deadline():
    n,config,success,failed=setup()
    submit(config,success)
    n.now=.88;n.providers=1;n.ready=True
    n.timer.callback()
    assert len(n.sent)==1 and n.sent[0][-1]['timeout_s']==pytest.approx(.12)
    n.now=1.01
    n.sent[0][2](ListControllers.Response())
    assert not success and not config.pending
    assert failed==['configuration RPC exceeded original one-second deadline']


def test_noninitial_rpc_cannot_request_readiness_wait():
    n,config,success,failed=setup()
    with pytest.raises(ValueError,match='only the initial read-only'):
        config.rpc('reserve',config.set,ListControllers.Request(),success.append,wait_for_initial_list=True)
    assert not n.sent and n.timer is None
