from types import SimpleNamespace

import pytest

import panda_manipulation.late_held_diagnostic as diag


@pytest.mark.parametrize('initial',[False,True])
def test_callback_restores_gc_state_even_when_guard_raises(monkeypatch,initial):
    current=[initial]
    fake=SimpleNamespace(isenabled=lambda: current[0],disable=lambda:current.__setitem__(0,False),
                         enable=lambda:current.__setitem__(0,True))
    monkeypatch.setattr(diag,'gc',fake)
    with pytest.raises(ValueError,match='refusal'):
        with diag.defer_cyclic_gc():
            assert not current[0]
            raise ValueError('guard refusal')
    assert current[0] is initial


@pytest.mark.parametrize('flat_pad',[False,True])
def test_gc_preparation_spends_the_original_budget_and_never_collects_during_live_motion(monkeypatch,flat_pad):
    calls=[]
    fake=SimpleNamespace(collect=lambda gen:calls.append(gen) or 0)
    monkeypatch.setattr(diag,'gc',fake)
    node=SimpleNamespace(arm_action_operation=SimpleNamespace(finished=False),
                         computation_budget=SimpleNamespace(check=lambda:calls.append('budget')),
                         **{name:name!='fixed_pad_diagnostic' or flat_pad for name in diag.HELD_ENTRY_FIELDS})
    with pytest.raises(ValueError,match='arm action is live'):
        diag.prepare_gc_boundary(node)
    assert not calls
    node.arm_action_operation.finished=True
    result=diag.prepare_gc_boundary(node)
    generation=0 if flat_pad else 2
    assert calls==['budget',generation,'budget']
    assert result['generation']==generation
    assert result['end_ns']>=result['start_ns'] and result['collected']==0
