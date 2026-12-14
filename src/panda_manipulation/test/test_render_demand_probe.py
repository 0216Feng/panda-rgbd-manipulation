import pytest

from diagnostics import run_render_demand_probe as probe


def trace(stalls):
    rows={};marks=[];stream=1.;i=1
    for phase,bad in zip(probe.PHASES,stalls,strict=True):
        start=round(stream*1e9)
        rows[i*probe.STEP_NS]=(i,start,10_000_000_000+start)
        for n in range(8):
            i+=1;stream+=.055 if n<bad else .001
            mono=round(stream*1e9);rows[i*probe.STEP_NS]=(i,mono,10_000_000_000+mono)
        marks.append(dict(phase=phase,start_ns=start,end_ns=mono))
        i+=1;stream+=.1
    return dict(world_step=rows,gazebo_contact_receipt=rows.copy()),marks


@pytest.mark.parametrize(('stalls','expected'),[
    ((6,1,5),'depth_demand_associated_with_more_stalls_in_this_fixture'),
    ((6,5,5),'preregistered_depth_demand_reduction_not_observed'),
    ((1,0,6),'inconclusive_insufficient_baseline_events'),
])
def test_hypothesis_requires_returning_baseline_and_equal_simulation_exposure(monkeypatch,stalls,expected):
    monkeypatch.setattr(probe,'WARMUP_NS',0)
    monkeypatch.setattr(probe,'MIN_EXPOSURE',8)
    lanes,marks=trace(stalls)
    r=probe.phase_summary(lanes,marks)
    assert r['matched_steps_per_phase']==8 and r['conclusion']==expected
    assert [p['coincident_contact_gaps'] for p in r['phases']]==list(stalls)


def test_missing_native_edge_is_never_filled_from_a_nearby_stamp(monkeypatch):
    monkeypatch.setattr(probe,'WARMUP_NS',0)
    monkeypatch.setattr(probe,'MIN_EXPOSURE',8)
    lanes,marks=trace((6,1,5));del lanes['gazebo_contact_receipt'][2*probe.STEP_NS]
    with pytest.raises(ValueError,match='exact physics steps'):probe.phase_summary(lanes,marks)
