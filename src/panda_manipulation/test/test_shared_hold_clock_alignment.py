from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.shared_hand_execution import ARM_JOINTS,JOINTS,measured_feedback
from panda_manipulation.shared_hold_clock_alignment import HoldJointClockAlignment,validate_hold_alignment

POSITIONS=[0.]*7+[.025,.025]


def fixture(lead_ns=1_000_000):
    steady=[3.]
    ros=[49_871_000_000]
    calls=[]
    def message(stamp,velocities=None):
        sec,nanosec=divmod(stamp,10**9)
        return NS(header=NS(stamp=NS(sec=sec,nanosec=nanosec)),name=ARM_JOINTS+JOINTS,
                  position=POSITIONS.copy(),velocity=[0.]*9 if velocities is None else velocities)
    initial=message(ros[0]+lead_ns)
    node=NS(loaded_transfer_now=lambda:steady[0],latest_joint_state=initial,latest_joint_state_received_monotonic_s=2.9985)
    def validate(receipt):
        source,received=receipt
        calls.append(source)
        feedback=measured_feedback(source,ros[0]*1e-9,steady[0]-received)
        return dict(feedback=feedback,captured_monotonic_s=steady[0],ros_now_ns=ros[0],joint_received_monotonic_s=received)
    return HoldJointClockAlignment(node),node,steady,ros,calls,initial,message,validate


def test_recovers_the_same_original_joint_message_before_considering_newer_feedback():
    align,node,steady,ros,calls,initial,message,validate=fixture()
    assert align.observe(validate) is None
    newer=message(49_874_000_000)
    node.latest_joint_state=newer;node.latest_joint_state_received_monotonic_s=3.015
    steady[0]=3.02;ros[0]=49_875_000_000
    accepted=align.observe(validate)
    assert calls==[initial,initial,newer] and accepted['feedback']['stamp_ns']==49_874_000_000
    wait,=align.record['waits']
    assert wait['accepted']['feedback']['stamp_ns']==wait['source_stamp_ns']==49_872_000_000
    validate_hold_alignment(align.record,3.,3.03,True,POSITIONS)


def test_future_feedback_does_not_pass_until_original_clock_catches_up():
    align,_,steady,ros,calls,initial,_,validate=fixture()
    assert align.observe(validate) is None
    steady[0]=3.02
    assert align.observe(validate) is None
    assert calls==[initial,initial]
    steady[0]=3.051;ros[0]+=1_000_000
    with pytest.raises(ValueError,match='exceeded'):
        align.observe(validate)
    validate_hold_alignment(align.record,3.,3.052,False,POSITIONS)
    with pytest.raises(ValueError,match='unresolved'):
        validate_hold_alignment(align.record,3.,3.052,True,POSITIONS)


@pytest.mark.parametrize('fault',['large_lead','incomplete','stale_receipt','moving'])
def test_handoff_never_promotes_bad_or_moving_feedback(fault):
    align,node,steady,ros,_,initial,_,validate=fixture(21_000_000 if fault=='large_lead' else 1_000_000)
    if fault=='incomplete':initial.velocity=[]
    elif fault=='stale_receipt':node.latest_joint_state_received_monotonic_s=2.84
    elif fault=='moving':
        initial.velocity[0]=.021
        assert align.observe(validate) is None
        steady[0]+= .02;ros[0]+=2_000_000
    with pytest.raises(ValueError):align.observe(validate)


@pytest.mark.parametrize('tamper',['stamp','clock','position','receipt'])
def test_independent_readback_rejects_changed_wait_evidence(tamper):
    align,_,steady,ros,_,_,_,validate=fixture()
    assert align.observe(validate) is None
    steady[0]+=.02;ros[0]+=2_000_000
    assert align.observe(validate)
    result=deepcopy(align.record);wait,=result['waits'];a=wait['accepted']
    if tamper=='stamp':a['feedback']['stamp_ns']+=1
    elif tamper=='clock':a['ros_now_ns']-=3_000_000
    elif tamper=='position':a['feedback']['positions'][0]+=.002
    else:wait['joint_received_monotonic_s']-=.02
    with pytest.raises(ValueError):validate_hold_alignment(result,3.,3.03,True,POSITIONS)
