import json
from types import SimpleNamespace

import pytest

from panda_manipulation import collector_scope as scope, experiment_process as process


@pytest.fixture(autouse=True)
def no_inherited_scope(monkeypatch):
    for key in scope.CONTROL_ENV:
        monkeypatch.delenv(key, raising=False)


def test_required_scope_never_falls_back_with_missing_socket(tmp_path, monkeypatch):
    monkeypatch.setenv(scope.REQUIRED_ENV, '1')
    log = tmp_path/'collector.log'
    with pytest.raises(ValueError, match='incomplete required collector scope'):
        process.run_collector(['not-a-real-program'], tmp_path, tmp_path, log, 'trial', lambda: None)
    assert not log.exists()


def test_scoped_ledger_cannot_resume_using_global_proc_scan():
    with pytest.raises(ValueError, match='cannot resume the frozen kernel-scoped collector'):
        process.visibility_proof(dict(collector_policy=scope.POLICY))


def test_readiness_requires_current_boot_and_empty_scope(monkeypatch):
    monkeypatch.setenv(scope.TOKEN_ENV,'token')
    monkeypatch.setattr(scope,'boot_id',lambda:'expected')
    monkeypatch.setattr(scope,'connect',lambda:FakePeer())
    monkeypatch.setattr(scope,'message',lambda _:dict(policy=scope.POLICY,boot_id='other',empty=True))
    with pytest.raises(ValueError,match='not ready and empty'):
        scope.ready()
    monkeypatch.setattr(scope,'message',lambda _:dict(policy=scope.POLICY,boot_id='expected',empty=False))
    with pytest.raises(ValueError,match='not ready and empty'):
        scope.ready()


class FakePeer:
    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass

    def sendmsg(self, payload, fds):
        self.request = json.loads(payload[0])
        assert len(fds) == 1

    def sendall(self, payload):
        self.request = json.loads(payload)


@pytest.fixture
def fake_protocol(monkeypatch):
    peer = FakePeer()
    start = dict(state='running',policy=scope.POLICY,boot_id='boot',scope_id='one')
    result = dict(return_code=0,cancelled=False,cleanup=dict(actions=[],forced=False,remaining=[],visibility_error=None),
                  collector_scope=dict(policy=scope.POLICY,boot_id='boot',scope_id='one',session_id='trial',empty_verified=True))
    responses = iter((start,result))
    monkeypatch.setattr(scope,'boot_id',lambda:'boot')
    monkeypatch.setattr(scope,'connect',lambda:peer)
    monkeypatch.setattr(scope,'message',lambda _:next(responses))
    monkeypatch.setattr(scope,'select',SimpleNamespace(select=lambda *args:([peer],[],[])))
    return peer, result


def test_terminal_evidence_must_match_enrolled_scope(tmp_path, fake_protocol):
    _, result = fake_protocol
    result['collector_scope']['scope_id']='different'
    with pytest.raises(ValueError,match='same enrolled scope'):
        scope.run(['not-a-real-program'],tmp_path,tmp_path,tmp_path/'capture.log','trial',lambda:None,{},
                  cancel_grace_s=45,poll_s=.2)


def test_collector_command_preserves_workload_environment_without_scope_capability(tmp_path, fake_protocol):
    peer, result = fake_protocol
    env = dict(PATH='/usr/bin', ROS_DOMAIN_ID='101', **{k:'do not pass' for k in scope.CONTROL_ENV})
    (tmp_path/'result.json').write_text('{}')
    answer=scope.run(['not-a-real-program'],tmp_path,tmp_path,tmp_path/'capture.log','trial',lambda:None,env,
                     cancel_grace_s=45,poll_s=.2)
    assert peer.request['env']==dict(PATH='/usr/bin',ROS_DOMAIN_ID='101')
    assert peer.request['argv']==['not-a-real-program']
    assert answer==dict(result,producer_result_present=True)
