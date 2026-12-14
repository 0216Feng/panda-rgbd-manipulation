import pytest

pytest.importorskip('cv2')

from audit_live_silhouette import compare, sync


def rgb(stamps, accepted):
    return [dict(stamp_ns=t,accepted=accepted,**({'center_m':[.54,.1,.04]} if accepted else {}))
            for t in stamps]


def depth(stamps, y=.1):
    return [dict(stamps_ns=[t,t],valid=True,center_m=[.54,y,.0405]) for t in stamps]


def test_one_use_and_max_skew():
    stamps = [100_000_000,200_000_000,500_000_000]
    frames = rgb(stamps,True)
    pairs = depth([100_000_000,600_000_000])
    assert [(a['stamp_ns'],b['stamps_ns'][0]) for a,b in sync(frames,pairs)] == [(stamps[0],stamps[0])]


def test_comparison_requires_full_pre_and_refused_endpoint_with_distinct_pairs():
    stamps = [100_000_000,200_000_000,300_000_000]
    pre, end = rgb(stamps,True), rgb(stamps,False)
    result = compare(pre,depth(stamps),end,depth(stamps))
    assert result['comparison_passed']
    assert not result['closure_authorized']
    disagreement = compare(pre,depth(stamps),end,depth(stamps,.103))
    assert not disagreement['comparison_passed']
    assert disagreement['refusal_reasons'] == ['reference_disagreement']
    assert not compare(pre,depth(stamps),pre,depth(stamps))['comparison_passed']
    assert not compare(pre,depth(stamps),end,depth(stamps[:2]))['comparison_passed']


def test_comparison_rejects_duplicate_source_stamp_and_nonfinite_center():
    stamps = [100_000_000,200_000_000,300_000_000]
    pre, end = rgb(stamps,True), rgb(stamps,False)
    with pytest.raises(ValueError,match='acquisition pairing'):
        compare(pre,depth(stamps),end,depth([stamps[0],stamps[0],stamps[-1]]))
    with pytest.raises(ValueError,match='acquisition reuse'):
        compare(pre,depth(stamps),[end[0],end[0],end[-1]],depth(stamps))
    with pytest.raises(ValueError,match='invalid observation center'):
        compare(pre,depth(stamps),end,depth(stamps,float('nan')))
