from collections import Counter
from copy import deepcopy
import json
from pathlib import Path
import pytest
from panda_manipulation.regression_cohorts import SPEC,matrix,protocol_manifest,fixed_summary,wilson


@pytest.mark.parametrize('family,count',[('fixed',20),('random',60),('obstacle',60),('stop',20)])
def test_frozen_cohorts_have_balanced_unique_cases_and_shared_pair_inputs(family,count):
    cases=matrix(family);assert len(cases)==count and len({v['case_id'] for v in cases})==count
    assert Counter(v['backend'] for v in cases)==dict(native=count//2,python=count//2)
    for first,second in zip(cases[::2],cases[1::2]):
        assert first['target_xy']==second['target_xy'] and first['obstacle']==second['obstacle'] and first['backend']!=second['backend']
    assert matrix(family)==cases


def rows():return [dict(v,passed=True,controller_failure=False,integrity_verified=True) for v in matrix('fixed')]


def test_fixed_gate_keeps_ten_as_denominator_and_does_not_promote_small_smoke():
    result=fixed_summary(rows()[:2]);assert all(v['gate']=='INCOMPLETE' and v['planned']==10 and v['unrun']==9 for v in result.values())
    assert all(v['gate']=='PASS' for v in fixed_summary(rows()).values())


@pytest.mark.parametrize('fault',['two_failures','controller','cleanup','duplicate','undeclared','boolean'])
def test_acceptance_cannot_hide_failures_or_reclassify_unsafe_success(fault):
    data=rows();native=[v for v in data if v['backend']=='native']
    if fault=='two_failures':native[0]['passed']=native[1]['passed']=False
    elif fault=='controller':native[0]['controller_failure']=True
    elif fault=='cleanup':native[0]['integrity_verified']=False
    elif fault=='duplicate':data.append(deepcopy(data[0]))
    elif fault=='undeclared':data[0]['case_id']='new'
    else:data[0]['passed']=1
    if fault in ('duplicate','undeclared','boolean'):
        with pytest.raises(ValueError):fixed_summary(data)
    else:assert fixed_summary(data)['native']['gate']=='FAIL'


def test_protocol_manifest_is_canonical_and_does_not_claim_seeded_ompl_or_ready_adapters():
    assert protocol_manifest()==protocol_manifest()
    body=protocol_manifest()['body'];assert body['spec']==SPEC and body['ompl_rng_seed_claimed'] is False
    assert body['random_and_obstacle_adapters_ready'] is False and SPEC['required_command_clearance_policy']=='phase_world_clearance_v1'
    assert wilson(0,0) is None and wilson(10,10)[0]==pytest.approx(.7224672,abs=1e-6)


def test_committed_protocol_manifest_cannot_drift_from_frozen_source_generator():
    root=Path(__file__).resolve().parents[3]
    assert json.loads((root/'docs/regression_cohorts_v1.json').read_text())==protocol_manifest()
