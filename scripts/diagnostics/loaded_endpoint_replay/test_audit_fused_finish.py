import pytest
from audit_fused_finish import contact_window,interval_ledger
from execute_loaded_release import TABLE_PAIR


def test_support_requires_distinct_stamps_no_fingers_and_recent_observations():
    a,b=sorted(TABLE_PAIR);pair=dict(collision1=dict(name=a),collision2=dict(name=b))
    rows=[dict(stamp_ns=10**9+i,contacts=[pair]) for i in range(3)]
    record=dict(observed_ns=10**9+4,contacts=rows,table_stamps=3,finger_contacts=0)
    assert contact_window(record)==3
    for bad in [dict(contacts=rows[:1]*3),dict(finger_contacts=1),dict(observed_ns=2*10**9)]:
        with pytest.raises(ValueError):contact_window({**record,**bad})


def test_suffix_waits_cannot_overlap_other_controller_or_replace_computation():
    intervals=[dict(issued_monotonic_s=i*2,terminal_monotonic_s=i*2+1) for i in range(5)]
    ledger=dict(zip(('execution','open_execution','recenter_execution','physical_lift','physical_transfer'),intervals))
    ledger.update(task_started_monotonic_s=0.,placement_stages=[],suffix={'home_hand':dict(
        wait_started_monotonic_s=10.,terminal_monotonic_s=11.,compute_s=6.)},complete_workcell=dict(wall_s=12.,compute_s=6.01))
    assert interval_ledger(ledger)['excluded_s']==6.
    ledger['suffix']['home_hand']['wait_started_monotonic_s']=8.
    with pytest.raises(ValueError):interval_ledger(ledger)
