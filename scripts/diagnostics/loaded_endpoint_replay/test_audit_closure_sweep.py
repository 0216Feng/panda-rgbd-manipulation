import pytest

from audit_closure_sweep import SCHEDULE, grade


def trace(anomaly=None):
    rows = []
    for n,opening in enumerate(SCHEDULE):
        pairs = ''
        if n>=29:
            pairs += ' panda_leftfinger/target_cube'
        if n>=31:
            pairs += ' target_cube/panda_rightfinger'
        if anomaly=='loss' and n==30:
            pairs = ''
        if anomaly=='table' and n==5:
            pairs += ' panda_leftfinger/work_table'
        rows.append(f'GRASP 0 {opening} 0 0 0' + pairs)
    return '\n'.join(rows)


def test_closed_bilateral_contact_requires_every_intermediate_sample():
    result = grade(trace())
    assert result['passed']
    assert len(result['samples'])==33
    assert result['first_contact_m']['panda_rightfinger']==SCHEDULE[31]
    with pytest.raises(ValueError,match='incomplete'):
        grade('\n'.join(trace().splitlines()[:-1]))


@pytest.mark.parametrize('anomaly,reason',[('loss','contact_disappeared'),('table','unexpected_contact_pair')])
def test_intermediate_contact_anomaly_refuses_safe_looking_endpoint(anomaly,reason):
    result = grade(trace(anomaly))
    assert not result['passed']
    assert reason in result['reasons']
