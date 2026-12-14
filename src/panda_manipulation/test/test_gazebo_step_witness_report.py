from copy import deepcopy

import pytest
from diagnostics.gazebo_step_witness.report import align,load


def fixture(tmp_path, *, world=1_000_000, native=1_000_000):
    path=tmp_path/'trace.csv'
    rows=['lane,index,sim_ns,steady_ns,system_ns']
    for lane,delay in (('world_step',world),('gazebo_contact_receipt',native)):
        rows.extend((f'{lane},30,10000000,400000000,500000000',
                     f'{lane},31,11000000,{400000000+delay},{500000000+delay}'))
    rows.append('#status,123,1,2,0,2,0,0')
    path.write_text('\n'.join(rows)+'\n')
    anchor=dict(stamp_ns=10000000,source_time_ns=500001000,wall_ns=400002000)
    next_anchor=dict(stamp_ns=11000000,source_time_ns=551672461,wall_ns=451683111)
    return path,dict(policy='held_contact_publication_gap_replay_v1',controller_commanded=False,
                     threshold_ns=50000000,contact_anchors=[anchor,next_anchor],
                     clocks=dict(simulation_delta_ns=1000000,dds_publication_delta_ns=51671461,
                                 reader_receipt_delta_ns=51681111))


@pytest.mark.parametrize('world,native,expected',[
    (51650000,51670000,'world_step_gap_observed'),
    (1000000,51670000,'gazebo_native_receipt_gap_observed'),
    (1000000,1100000,'dds_publication_gap_observed'),
])
def test_aligns_exact_stamps_before_classifying_first_observed_gap(tmp_path,world,native,expected):
    path,proof=fixture(tmp_path,world=world,native=native)
    lanes,summary=load(path,123)
    assert summary['closed'] and summary['world_steps']==2
    assert align(lanes,proof)['first_observed_gap']==expected


def test_refuses_unclosed_or_wrong_process_and_different_step(tmp_path):
    path,proof=fixture(tmp_path)
    with pytest.raises(ValueError,match='PID'):load(path,321)
    lanes,_=load(path)
    changed=deepcopy(proof)
    changed['contact_anchors'][1]['stamp_ns']+=1
    with pytest.raises(ValueError,match='exact adjacent'):align(lanes,changed)
    path.write_text(path.read_text().split('#status')[0])
    with pytest.raises(ValueError,match='did not close'):load(path)


def test_monotonic_diagnostic_reports_host_backstep_without_relaxing_original_trace_reader(tmp_path):
    path,_=fixture(tmp_path)
    text=path.read_text().replace('world_step,31,11000000,401000000,501000000',
                                   'world_step,31,11000000,401000000,499000000')
    path.write_text(text)
    with pytest.raises(ValueError,match='unordered world_step'):load(path,123)
    lanes,report=load(path,123,monotonic_diagnostic=True)
    assert report['formal_slots']==0 and not report['dds_publication_comparison']
    assert report['host_clock_steps']==[dict(lane='world_step',previous_sim_ns=10000000,
                                           following_sim_ns=11000000,steady_delta_ns=1000000,system_delta_ns=-1000000)]
    assert lanes['world_step'][11000000][1]==401000000
    path.write_text(text.replace('world_step,31,11000000,401000000','world_step,31,11000000,399000000'))
    with pytest.raises(ValueError,match='unordered world_step'):load(path,123,monotonic_diagnostic=True)
