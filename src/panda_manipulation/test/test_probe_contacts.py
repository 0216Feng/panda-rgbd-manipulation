from types import SimpleNamespace as S
from panda_manipulation.probe_contacts import Trace


def packet(a,b):
    return S(header=S(stamp=S(sec=1,nanosec=42),frame_id=''),contacts=[
        S(collision1=S(name=a),collision2=S(name=b),positions=[S(x=1.,y=2.,z=3.)])])


def test_capture_both_orders_and_leave_unrelated_contacts_empty():
    t=Trace();cube='target_cube::link::collision'
    for i,(a,b) in enumerate([(cube,'panda::panda_leftfinger::col'),('panda_rightfinger::col',cube),('table',cube)]):
        t.observe(packet(a,b),(i+1)*20_000_000)
    t.observe(packet('table',cube),60_000_001)
    assert [r['points'] for r in t.samples]==[[[[1.,2.,3.]],[]],[[],[[1.,2.,3.]]],[[],[]]]
    assert t.decimated==1 and t.samples[0]['source_ns']==1_000_000_042 and t.samples[0]['source_frame']==''
    t.observe(packet('table',cube),0)
    assert t.invalid==1
