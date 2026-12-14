"""Pair selected stop observations with an observed simulation clock, without rewriting receipts."""
from copy import deepcopy
from math import isfinite

from .hand_stop_feedback import finite
from .home_feedback import JOINT_NAMES


POLICY='arm_stop_observed_clock_alignment_v1'
MAX_AGE_NS=500_000_000
MAX_WAIT_S=.5
MAX_WINDOW_S=2.
MIN_WINDOW_S=1.
SAMPLE_INTERVAL_S=.1


def subscribe_clock(node,callback):
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from rosgraph_msgs.msg import Clock

    return node.create_subscription(Clock,'/clock',callback,
                                    QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))


def number(value):
    return type(value) in (float,int) and isfinite(value)


def stamp_ns(value):
    if type(value.sec) is not int or type(value.nanosec) is not int or value.sec<0 or not 0<=value.nanosec<1_000_000_000:
        raise ValueError('invalid ROS time')
    return value.sec*1_000_000_000+value.nanosec


def joints(message):
    names=list(message.name);p=list(message.position);v=list(message.velocity)
    if len(names)!=len(p) or len(names)!=len(v) or len(set(names))!=len(names) or not set(JOINT_NAMES).issubset(names):
        raise ValueError('incomplete stop feedback')
    by_name=dict(zip(names,zip(p,v)))
    q=[by_name[name][0] for name in JOINT_NAMES];vel=[by_name[name][1] for name in JOINT_NAMES]
    if not finite(q) or not finite(vel):raise ValueError('nonfinite stop feedback')
    return q,vel


class ClockAlignedStop:
    def __init__(self):
        self.started_at=None
        self.last_clock=None
        self.latest_at=None
        self.samples=[]
        self.pending=[]
        self.error=None

    def start(self,now):
        if self.started_at is None:self.started_at=now

    def _fail(self,message):
        if self.error is None:self.error=message

    def on_clock(self,stamp,now):
        try:ns=stamp_ns(stamp)
        except ValueError:
            if self.started_at is not None:self._fail('malformed observed /clock')
            return
        if self.started_at is None:
            self.last_clock=(ns,now)
            return
        if not 0<=now-self.started_at<=MAX_WINDOW_S or self.error:return
        if ns<=0 or self.last_clock and (ns<self.last_clock[0] or now<self.last_clock[1]):
            self._fail('observed /clock regressed or became invalid during stop window')
            return
        self.last_clock=(ns,now)
        while self.pending:
            row,receipt=self.pending[0]
            if now-receipt>MAX_WAIT_S:
                self._fail('selected joint feedback did not receive timely /clock confirmation')
                return
            if ns<row['stamp_ns']:break
            self._confirm(row,ns,now)
            self.pending.pop(0)

    def _confirm(self,row,ns,now):
        if not 0<=ns-row['stamp_ns']<=MAX_AGE_NS:
            self._fail('selected joint feedback is stale when confirmed')
            return
        row.update(ros_now_ns=ns,header_age_s=(ns-row['stamp_ns'])/1e9,
                   clock_confirmation=dict(stamp_ns=ns,elapsed_s=now-self.started_at))

    def on_joint(self,message,now):
        if (self.started_at is None or not 0<=now-self.started_at<=MAX_WINDOW_S or self.error
                or self.latest_at is not None and now-self.latest_at<SAMPLE_INTERVAL_S):return
        self.latest_at=now
        row=dict(elapsed_s=now-self.started_at,stamp_ns=None,positions=[],velocities=[],ros_now_ns=None,
                 header_age_s=None,clock_at_receipt=None,clock_confirmation=None)
        self.samples.append(row)
        try:
            ns=stamp_ns(message.header.stamp)
            row['stamp_ns']=ns
            row['positions'],row['velocities']=joints(message)
            if ns<=0 or len(self.samples)>1 and ns<=self.samples[-2]['stamp_ns']:
                raise ValueError('selected joint timestamps are not advancing')
            if self.last_clock is None:raise ValueError('no observed /clock at joint receipt')
            clock,seen=self.last_clock
            row['clock_at_receipt']=dict(stamp_ns=clock,elapsed_s=seen-self.started_at)
            if clock<=0 or not 0<=now-seen<=MAX_WAIT_S or abs(clock-ns)>MAX_AGE_NS:
                raise ValueError('joint receipt and observed /clock are not fresh')
            if ns<=clock:self._confirm(row,clock,seen)
            else:self.pending.append((row,now))
        except (ValueError,TypeError,AttributeError) as error:self._fail(str(error))

    def ready(self,now):
        if self.started_at is None:return False
        elapsed=now-self.started_at
        if elapsed>=MAX_WINDOW_S:return True
        if self.error:return elapsed>=MIN_WINDOW_S
        return (not self.pending and bool(self.samples) and elapsed>=self.samples[0]['elapsed_s']+MIN_WINDOW_S)

    def fields(self,now):
        return dict(elapsed_s=None if self.started_at is None else now-self.started_at,
                    latest_receipt_age_s=None if self.latest_at is None else now-self.latest_at,
                    samples=deepcopy(self.samples),clock_alignment=dict(policy=POLICY,error=self.error))


def check_alignment(report):
    """Recompute validity from the retained original joint receipt and observed clock witnesses."""
    evidence=report['clock_alignment'];samples=report['samples'];elapsed=report['elapsed_s']
    if isinstance(evidence,dict) and evidence.get('policy')==POLICY and isinstance(evidence.get('error'),str):
        raise ValueError(evidence['error'])
    if evidence!={'policy':POLICY,'error':None}:raise ValueError('stop clock alignment failed or differs')
    if not samples or not number(elapsed) or not samples[0]['elapsed_s']+MIN_WINDOW_S<=elapsed<=MAX_WINDOW_S:
        raise ValueError('selected stop feedback did not support a complete aligned window')
    age=report['latest_receipt_age_s']
    if not number(age) or abs(age-(elapsed-samples[-1]['elapsed_s']))>1e-9:
        raise ValueError('latest stop feedback age does not bind original receipt')
    witnesses={}
    for row in samples:
        ns=row['stamp_ns'];at=row['elapsed_s'];receipt=row['clock_at_receipt'];confirmed=row['clock_confirmation']
        for event in (receipt,confirmed):
            if (not isinstance(event,dict) or set(event)!={'stamp_ns','elapsed_s'}
                    or type(event['stamp_ns']) is not int or event['stamp_ns']<=0 or not number(event['elapsed_s'])):
                raise ValueError('missing or invalid observed /clock witness')
            if witnesses.setdefault(event['elapsed_s'],event['stamp_ns'])!=event['stamp_ns']:
                raise ValueError('same observed /clock receipt carries different stamps')
        if (not 0<=at-receipt['elapsed_s']<=MAX_WAIT_S or abs(ns-receipt['stamp_ns'])>MAX_AGE_NS
                or not 0<=confirmed['stamp_ns']-ns<=MAX_AGE_NS
                or type(row['ros_now_ns']) is not int or row['ros_now_ns']!=confirmed['stamp_ns']
                or row['header_age_s']!=(confirmed['stamp_ns']-ns)/1e9):
            raise ValueError('observed /clock does not prove fresh stop feedback')
        if ns<=receipt['stamp_ns']:
            if confirmed!=receipt:raise ValueError('ready feedback replaced its original clock witness')
        elif not at<=confirmed['elapsed_s']<=min(elapsed,at+MAX_WAIT_S):
            raise ValueError('future stop feedback was not confirmed within its original window')
    ordered=[ns for _,ns in sorted(witnesses.items())]
    if ordered!=sorted(ordered):raise ValueError('stop clock witnesses regressed')
