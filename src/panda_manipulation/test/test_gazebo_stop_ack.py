from copy import deepcopy
import json
from subprocess import CompletedProcess, TimeoutExpired

import pytest

from panda_manipulation import gazebo_stop_ack as ack
from panda_manipulation import rgbd_bridge_partition as exit_policy


def ack_data():
    warmup = dict(sent=True, received=True, handled=True, data=False)
    return dict(protocol=ack.PROTOCOL, total_budget_ms=2000, elapsed_us=205000,
                warmup=warmup, stop=dict(warmup, data=True))


@pytest.fixture
def receipt():
    return dict(requested=True, acknowledged=True, clean_exit_observed=True,
                client_protocol=ack.PROTOCOL, stop_client_sha256='a'*64,
                return_code=0, response=json.dumps(ack_data()))


def test_typed_positive_ack(receipt):
    assert ack.has_warmed_ack(receipt)


@pytest.mark.parametrize('phase,field,bad', [
    ('warmup','received',False), ('warmup','handled',False), ('warmup','data',True),
    ('stop','sent',False), ('stop','received',False), ('stop','data',False),
    ('stop','handled',1), ('stop','data','true'),
])
def test_refuse_missing_or_forged_receipt(receipt, phase, field, bad):
    data = ack_data()
    data[phase][field] = bad
    receipt['response'] = json.dumps(data)
    assert not ack.has_warmed_ack(receipt)


@pytest.mark.parametrize('replacement', [
    dict(return_code=1), dict(return_code=False), dict(requested=False),
    dict(response='data: true'), dict(response=''), dict(stop_client_sha256=None),
    dict(response=json.dumps(dict(ack_data(), elapsed_us=2000001))),
    dict(response=json.dumps(dict(ack_data(), total_budget_ms=3000))),
])
def test_exit_zero_or_claimed_ack_is_not_enough(receipt, replacement):
    receipt.update(replacement)
    assert not ack.has_warmed_ack(receipt)


def test_single_bound_executable_subprocess_and_no_cold_fallback(monkeypatch, tmp_path):
    exe = tmp_path/'panda_sdk_stop_client'
    exe.write_bytes(b'bound executable')
    monkeypatch.setattr(ack,'installed_client',lambda:exe)
    calls=[]

    def request(argv, **kwargs):
        calls.append((argv,kwargs))
        return CompletedProcess(argv,0,json.dumps(ack_data()),'')

    monkeypatch.setattr(ack.subprocess,'run',request)
    env={'GZ_PARTITION':'private-owned'}
    report=dict(requested=True,acknowledged=False)
    ack.request_warmed_stop(report,env)
    assert report['acknowledged'] and report[ack.CLIENT_SHA_KEY]==ack.client_digest(exe)
    assert calls==[([str(exe)],dict(env=env,capture_output=True,text=True,timeout=5))]

    def timeout(argv, **kwargs):
        calls.append((argv,kwargs))
        raise TimeoutExpired(argv,5)

    monkeypatch.setattr(ack.subprocess,'run',timeout)
    report=dict(requested=True,acknowledged=False)
    with pytest.raises(TimeoutExpired):
        ack.request_warmed_stop(report,env)
    assert not report['acknowledged'] and len(calls)==2 and calls[0]==calls[1]


def test_stop_refuses_to_launch_without_partition(monkeypatch):
    monkeypatch.setattr(ack,'installed_client',lambda:pytest.fail('must not resolve or run the client'))
    with pytest.raises(ValueError,match='owned transport partition'):
        ack.request_warmed_stop(dict(requested=True,acknowledged=False),{})


@pytest.mark.parametrize('typed_policy',exit_policy.ORDERED_TYPED_RGBD_EXIT_POLICIES)
def test_frozen_client_fingerprint_is_mandatory_for_typed_policy_only(typed_policy):
    key=exit_policy.EXIT_RUNTIME_KEY
    legacy=dict(policy=exit_policy.ORDERED_RGBD_EXIT,bridge_sha256='a'*64)
    assert exit_policy.exit_runtime({key:legacy})==legacy
    warmed=dict(legacy,policy=typed_policy)
    with pytest.raises(ValueError,match='malformed'):
        exit_policy.exit_runtime({key:warmed})
    warmed[ack.CLIENT_SHA_KEY]='b'*64
    if typed_policy==exit_policy.ORDERED_RECOVERY_RGBD_EXIT:
        with pytest.raises(ValueError,match='malformed'):
            exit_policy.exit_runtime({key:warmed})
        warmed[ack.SUPERVISOR_SHA_KEY]='c'*64
    assert exit_policy.exit_runtime({key:warmed})==warmed
    cooked=deepcopy(warmed)
    cooked['policy']=exit_policy.ORDERED_RGBD_EXIT
    with pytest.raises(ValueError,match='malformed'):
        exit_policy.exit_runtime({key:cooked})


def recovery_data():
    a = dict(started_ns=1,warmup=None,stop=None,cancelled_without_permit=True,return_code=-15,issues=[])
    warmup = dict(phase='warmup',sent=True,received=True,handled=True,data=False,start_ns=860000000,return_ns=1052000000)
    stopped = dict(warmup,phase='stop',data=True,start_ns=1054000000,return_ns=1055000000)
    b = dict(started_ns=850000001,warmup=warmup,stop=stopped,cancelled_without_permit=False,return_code=0,issues=[])
    return dict(protocol=ack.RECOVERY_PROTOCOL,budget_ns=2000000000,hedge_ns=850000000,start_ns=0,
                deadline_ns=2000000000,decision_ns=1056000000,selected=1,permit_sent_ns=1053000000,
                accepted=True,reason='stop_receipt',forced_cleanup=False,workers=[a,b])


def test_typed_policies_do_not_accept_each_others_evidence(receipt):
    assert not ack.has_warmed_ack(receipt,recovery=True)
    receipt.update(client_protocol=ack.RECOVERY_PROTOCOL,response=json.dumps(recovery_data()),stop_supervisor_sha256='b'*64)
    assert ack.has_warmed_ack(receipt,recovery=True)
    assert not ack.has_warmed_ack(receipt)


@pytest.mark.parametrize('damage',[
    lambda d:d.update(decision_ns=2000000001),
    lambda d:d.update(budget_ns=2000000000.0),
    lambda d:d.update(selected=0),
    lambda d:d.update(selected=True),
    lambda d:d.update(forced_cleanup=True),
    lambda d:d.update(permit_sent_ns=1051000000),
    lambda d:d['workers'][1].update(started_ns=849999999),
    lambda d:d['workers'][1]['warmup'].update(return_ns=2000000001),
    lambda d:d['workers'][1]['warmup'].update(data=True),
    lambda d:d['workers'][0].update(stop=deepcopy(d['workers'][1]['stop'])),
    lambda d:d['workers'][0].update(cancelled_without_permit=False),
    lambda d:d['workers'].append(deepcopy(d['workers'][1])),
    lambda d:d['workers'][1]['stop'].update(received=False),
    lambda d:d['workers'][1].update(issues=['malformed']),
])
def test_invalid_recovery_ack_does_not_authorize_exit(receipt,damage):
    data = recovery_data()
    damage(data)
    receipt.update(client_protocol=ack.RECOVERY_PROTOCOL,response=json.dumps(data),stop_supervisor_sha256='b'*64)
    assert not ack.has_warmed_ack(receipt,recovery=True)


def test_recovery_ack_requires_supervisor_identity(receipt):
    receipt.update(client_protocol=ack.RECOVERY_PROTOCOL,response=json.dumps(recovery_data()))
    assert not ack.has_warmed_ack(receipt,recovery=True)


def test_recovery_client_selected_only_by_explicit_policy(monkeypatch,tmp_path):
    path = tmp_path/ack.RECOVERY_EXECUTABLE
    path.write_bytes(b'candidate executable')
    calls=[]

    def executable(*, recovery=False):
        assert recovery is True
        return path

    def request(executable, environment):
        calls.append((executable,environment))
        return recovery_data()

    monkeypatch.setattr(ack,'installed_client',executable)
    monkeypatch.setattr(ack.fresh_stop_supervisor,'supervise',request)
    env={'GZ_PARTITION':'private-owned'}
    report=dict(requested=True,acknowledged=False)
    ack.request_warmed_stop(report,env,recovery=True)
    assert report['acknowledged'] and report[ack.CLIENT_SHA_KEY]==ack.client_digest(path)
    assert report[ack.SUPERVISOR_SHA_KEY]==ack.supervisor_digest()
    assert calls==[(path,env)]
