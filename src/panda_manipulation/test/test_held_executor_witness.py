from copy import deepcopy

import pytest

from diagnostics.run_negative_y_held_executor_witness import analyze,TAIL_LABEL
from panda_manipulation.hand_effort_observation import delivery_record
from panda_manipulation.hand_effort_runtime import HandExecutorTrace,HELD_WINDOW_STAGE
from panda_manipulation.held_dispatch import TAIL_BATCH_JUMP


B=1_000_000_000
MS=1_000_000


def batch(batch_id,emit,callback):
    return dict(batch=batch_id,emitted_ns=B+emit*MS,delivered_ns=B+callback*MS,rows=1,
        first_native=[batch_id,B+emit*MS],last_native=[batch_id,B+emit*MS],
        rmw=delivery_record(dict(publication_sequence_number=batch_id,source_timestamp=2*B+emit*MS,
            received_timestamp=2*B+emit*MS+1000),(B+callback*MS)/1e9,2*B+callback*MS))


def fixture():
    a,b=batch(1,10,11),batch(11,50,91)
    fault=dict(revision=1,reason=TAIL_BATCH_JUMP,native_cut_ns=b['emitted_ns'],delivered_ns=b['delivered_ns'],
               batch_witness=dict(previous=a,current=b))
    trace=HandExecutorTrace(held_window_only=True); trace.open_window(B)
    trace.append(1,TAIL_LABEL,B,B+10*MS,B+12*MS,MS)
    trace.append(1,'other',B+12*MS,B+13*MS,B+89*MS,72*MS,
                 dict(take=None,body=None,gc=[[2,B+14*MS,B+84*MS]],gc_open=None,gc_incomplete=False))
    trace.append(1,TAIL_LABEL,B+89*MS,B+90*MS,B+92*MS,MS)
    trace.close_window(B+100*MS)
    return dict(held_executor_timing=trace.report(),arm_timing_events=[dict(step=HELD_WINDOW_STAGE,
        controller_commanded=False,late_held_dispatch=dict(began_ns=B,ended_ns=B+100*MS,tail_faults=[fault]))])


def test_same_window_batch_jump_has_clipped_trace_and_separate_rmw_clock():
    result=analyze(fixture())
    assert result['conclusion']=='matched_callback_interval' and not result['dispatched']
    item,=result['matched']
    assert item['middleware_receipt_gap_ns']==40*MS and item['callback_gap_ns']==80*MS
    assert item['observed_long_handler_gc_ns']==70*MS
    assert item['handler_ns']=={TAIL_LABEL:2*MS,'other':76*MS} and item['executor_selection_ns']==2*MS
    assert item['unobserved_ns']==0


@pytest.mark.parametrize('change',['no_fault','wrong_label','rmw_missing','clock_step','dropped','incomplete_gc'])
def test_incomplete_or_unmatched_window_cannot_support_attribution(change):
    task=fixture();trace=task['held_executor_timing']
    faults=task['arm_timing_events'][0]['late_held_dispatch']['tail_faults']
    current=faults[0]['batch_witness']['current']['rmw']
    if change=='no_fault':faults.clear()
    if change=='wrong_label':trace['labels'][0]='unrelated'
    if change=='rmw_missing':current['publication_sequence_number']=None
    if change=='clock_step':current['callback_wall_ns']+=MS
    if change=='dropped':trace['dropped']=1
    if change=='incomplete_gc':trace['tactile_details'][0]['gc_incomplete']=True
    assert not analyze(task)['matched']


def test_trace_rejects_overlapping_callback_spans():
    task=deepcopy(fixture())
    task['held_executor_timing']['spans'][1][2]-=MS
    with pytest.raises(ValueError,match='escapes its window'):analyze(task)
