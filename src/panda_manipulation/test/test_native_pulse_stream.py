import json
import pytest
from geometry_msgs.msg import Pose
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from rclpy.serialization import serialize_message
from panda_manipulation.native_pulse_stream import CHANNELS,decode,replay
from panda_manipulation.start_scene_admission import NAMES


def rows():
    result=[dict(schema='pulse_native_cdr_v1',channels=CHANNELS)];size=0
    for i,msg in enumerate([JointState(name=NAMES,position=[0.]*9,velocity=[0.]*9),Contacts(),Pose(),String(data='{}')]):
        if i<2:msg.header.stamp.sec=1
        raw=serialize_message(msg);size+=len(raw)
        result.append(dict(k=i,cdr=raw.hex(),seq=12,gid=f'{i+1:032x}',wall=10**9+i,source_ns=10**9+i,ros=10**9))
    result.append(dict(rows=4,bytes=size,trigger_ns=result[-1]['wall'],last_overflow_ns=0))
    return result


@pytest.mark.parametrize('damage',[None,'anonymous','sequence','bytes','tail','trigger','empty_footer','overflow'])
def test_cdr_receipt_requires_identity_and_seal(tmp_path,damage):
    r=rows()
    if damage=='anonymous':r[2]['gid']='0'*32
    if damage=='sequence':r[1]['seq']=2**64-1
    if damage=='bytes':r[-1]['bytes']+=1
    if damage=='tail':r.append({})
    if damage=='trigger':r[-1]['trigger_ns']-=2
    if damage=='empty_footer':r.pop()
    if damage=='overflow':r[-1]['last_overflow_ns']=10**9
    f=tmp_path/'cdr';f.write_text('\n'.join(json.dumps(row) for row in r)+'\n')
    if damage:
        with pytest.raises(ValueError):decode(f)
    else:
        c,pose,events,gids=decode(f)
        assert c.joints[0]['source_ns']==10**9 and c.contacts[0]['pairs']==[]
        assert len(pose)==len(events)==1 and len(set.union(*gids))==4


def test_different_publisher_with_same_payload_cannot_be_spliced(tmp_path):
    r=rows();row=dict(r[2],gid='b'*32,wall=r[2]['wall']+1)
    r.insert(3,row);r[-1]['rows']+=1;r[-1]['bytes']+=len(bytes.fromhex(row['cdr']))
    f=tmp_path/'cdr';f.write_text('\n'.join(json.dumps(x) for x in r))
    with pytest.raises(ValueError,match='ambiguous'):replay(f,{},dict(events=[{}]))
