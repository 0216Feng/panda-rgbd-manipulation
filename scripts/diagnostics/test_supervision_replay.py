from types import SimpleNamespace
import pytest
from audit_stock_obstacle_qualification import replay_missing_supervision


def test_missing_supervision_only_replays_as_failed_for_exact_recovered_slot(tmp_path):
    events=[dict(body=dict(kind='RECORDED',value=dict(group='tasks',slot='last',attempt=1,return_code=None))),
            dict(body=dict(kind='HALTED',value=dict(reason='terminal evidence at crash recovery failed; no replacement')))]
    store=SimpleNamespace(root=tmp_path,events=events)
    raw=dict(passed=True,integrity_verified=True,errors=[])
    value=replay_missing_supervision(store,'tasks','last',1,None,raw)
    assert not value['passed'] and not value['integrity_verified'] and raw['passed'] and len(value['errors'])==1
    for key,attempt,code in [('another',1,None),('last',2,None),('last',1,0)]:
        with pytest.raises(ValueError):replay_missing_supervision(store,'tasks',key,attempt,code,raw)
    supervision=tmp_path/'supervision';supervision.mkdir()
    (supervision/'tasks-last-001.json').write_text('{"return_code":0}')
    assert replay_missing_supervision(store,'tasks','last',1,0,raw)==raw
    with pytest.raises(ValueError):replay_missing_supervision(store,'tasks','last',1,None,raw)
