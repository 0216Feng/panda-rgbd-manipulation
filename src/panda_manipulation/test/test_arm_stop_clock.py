"""Clock arrival order must change evidence pairing, never the choice of a joint sample."""
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.arm_stop_clock import ClockAlignedStop,POLICY,subscribe_clock
from panda_manipulation.arm_stop_feedback import AlignedArmStopFeedback,STOP_SPEC,stop_errors
from panda_manipulation.home_feedback import JOINT_NAMES
from panda_manipulation.native_arm_cancel import NativeArmStopObserver
from test_arm_stop_feedback import pipeline
from test_native_arm_cancel import native,physical,capture_errors
from test_home_feedback import HOME


def stamp(ns):
    return NS(sec=ns//1_000_000_000,nanosec=ns%1_000_000_000)


def joint(ns,speed=0.):
    q=HOME+[.035,.035];q[0]+=.025
    return NS(name=JOINT_NAMES[:],position=q,velocity=[speed]+[0.]*8,header=NS(stamp=stamp(ns)))


def clock_report(aligned):
    return dict(STOP_SPEC,**aligned.fields(11.15),joint_names=JOINT_NAMES,probe_errors=[],command_start_positions=HOME+[.035,.035])


def populate(observer,on_clock,*,fast=False):
    for i in range(10):
        at=10.02+i*.12;ns=2_000_000_000+i*120_000_000
        late=i==8
        on_clock(ns-1_000_000 if late else ns,at-.002)
        observer.on_joint(joint(ns,.03 if late and fast else 0.),at)
        if late:on_clock(ns,at+.003)


def test_delayed_clock_retains_the_selected_receipt_and_never_accepts_negative_age():
    stop=ClockAlignedStop();stop.start(10.)
    populate(stop,lambda ns,now:stop.on_clock(stamp(ns),now))
    result=clock_report(stop)
    assert not stop_errors(result)
    assert not stop.ready(11.01) and stop.ready(11.15)
    late=result['samples'][8]
    assert late['elapsed_s']==pytest.approx(.98)
    assert late['clock_at_receipt']['stamp_ns']==late['stamp_ns']-1_000_000
    assert late['clock_confirmation']['elapsed_s']==pytest.approx(.983)
    assert late['header_age_s']==0.
    assert len(result['samples'])==10


@pytest.mark.parametrize('damage',['missing','invented','late','substituted','negative','receipt_age','regress','short'])
def test_replay_refuses_missing_or_rewritten_clock_evidence(damage):
    stop=ClockAlignedStop();stop.start(10.)
    populate(stop,lambda ns,now:stop.on_clock(stamp(ns),now))
    report=clock_report(stop);row=report['samples'][8]
    if damage=='missing':row['clock_confirmation']=None
    elif damage=='invented':row['ros_now_ns']+=1
    elif damage=='late':row['clock_confirmation']['elapsed_s']+=.51
    elif damage=='substituted':report['samples'][0]['clock_confirmation']['elapsed_s']+=.001
    elif damage=='negative':row['header_age_s']=-.001
    elif damage=='receipt_age':report['latest_receipt_age_s']=0.
    elif damage=='regress':
        earlier=report['samples'][7]
        row['clock_at_receipt']['stamp_ns']=earlier['clock_at_receipt']['stamp_ns']-1_000
    else:report['elapsed_s']=1.01
    assert stop_errors(report)


def test_unconfirmed_selected_sample_cannot_be_replaced_by_newer_joint_feedback():
    stop=ClockAlignedStop();stop.start(10.)
    stop.on_clock(stamp(2_000_000_000),10.)
    stop.on_joint(joint(2_001_000_000),10.01)
    stop.on_joint(joint(2_002_000_000),10.12)
    assert len(stop.samples)==2 and not stop.ready(11.2)
    stop.on_clock(stamp(2_002_000_000),10.53)
    assert stop.error=='selected joint feedback did not receive timely /clock confirmation'
    assert len(stop.samples)==2 and stop.samples[0]['clock_confirmation'] is None
    assert stop_errors(clock_report(stop))


def test_clock_regression_fails_even_after_valid_samples():
    stop=ClockAlignedStop();stop.start(10.)
    populate(stop,lambda ns,now:stop.on_clock(stamp(ns),now))
    stop.on_clock(stamp(2_000_000_000),11.14)
    assert stop.error is not None
    assert stop_errors(clock_report(stop))


@pytest.mark.parametrize('backend',['native','python'])
def test_both_live_observers_certify_the_same_clock_protocol_and_preserve_prefix_failure(backend):
    if backend=='native':
        task=native();observer=NativeArmStopObserver(clock_aligned=True);observer.on_result(task,10.)
        def on_clock(ns,at):observer.on_clock(NS(clock=stamp(ns)),at)
        report_at=lambda:observer.finish(11.15)
    else:
        task=pipeline();observer=AlignedArmStopFeedback();observer.on_result(task,10.)
        def on_clock(ns,at):observer.on_clock(stamp(ns),at)
        report_at=lambda:observer.result(11.15)
    populate(observer,on_clock)
    report=report_at()
    assert report['final_state']=='SUCCESS' and report['pipeline_state']=='FAILED'
    assert report['clock_alignment']==dict(policy=POLICY,error=None)
    if backend=='native':assert not capture_errors(task,report,physical())


def test_delayed_clock_does_not_hide_an_overlimit_velocity():
    stop=ClockAlignedStop();stop.start(10.)
    populate(stop,lambda ns,now:stop.on_clock(stamp(ns),now),fast=True)
    assert 'post-cancel speed exceeds limit' in stop_errors(clock_report(stop))[0]


def test_clock_subscription_uses_installed_rclpy_time_source_qos():
    from rclpy.qos import ReliabilityPolicy
    from rosgraph_msgs.msg import Clock

    entries=[]
    def subscribe(*args):entries.append(args);return entries
    callback=lambda _:None
    assert subscribe_clock(NS(create_subscription=subscribe),callback) is entries
    kind,topic,handler,qos=entries[0]
    assert (kind,topic,handler)==(Clock,'/clock',callback)
    assert qos.depth==1 and qos.reliability==ReliabilityPolicy.BEST_EFFORT
