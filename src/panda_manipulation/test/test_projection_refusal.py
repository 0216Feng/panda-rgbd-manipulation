import json
from copy import deepcopy
import pytest
from hashlib import sha256
from panda_manipulation.projection_refusal import PREFIX,record,decode,replay
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.transfer_spline_projection import STRETCH_PROFILES_MILLI
from test_carry_time_law import fixture
from types import SimpleNamespace


def test_real_worker_reproduces_infeasible_synthetic_input_only():
    traj=fixture()
    event=dict(step='ompl_to_pre_place',phase='ATTACHED_TRANSFER',executed=False,controller_commanded=False,
               retimed_trajectory_sha256=trajectory_digest(traj))
    reason=PREFIX+json.dumps([dict(stretch_milli=s,infeasible_joint='panda_joint1') for s in STRETCH_PROFILES_MILLI])
    event['projection_refused_reference']=record(event,traj,reason)
    assert sha256(decode(event)).hexdigest()==event['projection_refused_reference']['cdr_sha256']
    assert replay(event)==reason
    with pytest.raises(ValueError):decode(dict(event,controller_commanded=True))
    broken=deepcopy(event);broken['projection_refused_reference']['cdr_sha256']='0'*64
    with pytest.raises(ValueError,match='bytes'):decode(broken)


@pytest.mark.parametrize('valid',[True,False])
def test_calibrated_callback_never_dispatches_or_masks_original_failure(monkeypatch,valid):
    from panda_manipulation import calibrated_suffix,transfer_spline_projection
    t=fixture()
    e=dict(step='ompl_to_pre_place',phase='ATTACHED_TRANSFER',executed=False,controller_commanded=False,
           retimed_trajectory_sha256=trajectory_digest(t) if valid else '')
    reason=PREFIX+'[]'
    def refuse(node,trajectory,success,fail,*,calibrated_rest):
        assert calibrated_rest
        fail(reason)
    monkeypatch.setattr(transfer_spline_projection,'project_async',refuse)
    operation=SimpleNamespace(node=SimpleNamespace(enable_flat_transfer_spline_projection=True))
    errors=[]
    calibrated_suffix.Execution.schedule_retimed(operation,e,t,None,lambda _:pytest.fail('dispatch'),errors.append)
    assert errors==[reason] and ('projection_refused_reference' in e)==valid
    assert ('projection_refusal_capture_error' in e)!=valid
