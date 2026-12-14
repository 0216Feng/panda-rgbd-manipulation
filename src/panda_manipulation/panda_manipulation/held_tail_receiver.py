"""Read-only DDS receipt with a bounded local snapshot transport."""
import json
import os
import re
import socket
import subprocess
import sys
from time import monotonic_ns

from .held_dispatch import LiveInputs, TAIL_TOPIC, MAX_GAP_NS


POLICY = 'independent_process_clock_tail_receiver_v2'
PROCESS_POLICY = 'independent_process_tail_receiver_v1'
THREAD_POLICY = 'independent_single_thread_tail_receiver_v1'
MAX_PACKET = 256 * 1024
MAX_READ_NS = 15_000_000
CLOCK_WAIT_NS = 4_000_000
MODULE = 'panda_manipulation.held_tail_receiver'


def clock_id(node, topic='/clock'):
    candidates=node.get_publishers_info_by_topic(topic)
    if len(candidates)!=1 or candidates[0].topic_type!='rosgraph_msgs/msg/Clock':
        raise ValueError('simulation clock does not have one publisher')
    return validate_clock_id(bytes(candidates[0].endpoint_gid).hex())


def validate_clock_id(gid):
    if not isinstance(gid,str) or not re.fullmatch(r'(?:[a-f0-9]{2}){16,24}',gid) or not int(gid,16):
        raise ValueError('simulation clock publisher is unbound')
    return gid


def decode_clock_sample(sample, until):
    if (not isinstance(sample,dict) or set(sample)!={'publisher','stamp_ns','received_ns'}
            or any(type(sample[key]) is not int for key in ('stamp_ns','received_ns'))
            or sample['stamp_ns']<=0 or not 0<sample['received_ns']<=until):
        raise ValueError('invalid native simulation clock sample')
    validate_clock_id(sample['publisher'])
    return sample


def clock_confirmation(receipt, expected, task_ns, contact_ns, batch, at):
    sample=receipt.get('clock')
    if (receipt.get('clock_invalid') is not False or not isinstance(sample,dict)
            or not expected or sample['publisher']!=expected or sample['batch']!=batch
            or not all(type(x) is int for x in (task_ns,contact_ns,sample['stamp_ns'],sample['received_ns']))
            or not 0<task_ns<contact_ns<=sample['stamp_ns']<=task_ns+MAX_GAP_NS
            or not 0<sample['received_ns']<=receipt['captured_ns']<=at
            or at-sample['received_ns']>MAX_GAP_NS):
        return None
    return sample['stamp_ns']


def snapshot_receipt(reply, pid, sequence, request_ns, observed_ns):
    captured = reply['captured_ns']
    if (any(type(x) is not int for x in (reply['pid'],reply['request'],captured,reply['revision'],request_ns,observed_ns))
            or reply['pid'] != pid or reply['request'] != sequence or min(pid,sequence)<=0 or reply['revision'] < 0
            or not 0 < request_ns <= captured <= observed_ns <= request_ns + MAX_READ_NS):
        raise ValueError('invalid or expired owned tail snapshot')
    receipt=dict(pid=pid,request=sequence,captured_ns=captured,requested_ns=request_ns,
                 observed_ns=observed_ns,revision=reply['revision'])
    if 'clock' in reply:
        sample=reply['clock']
        invalid=reply['clock_invalid']
        if type(invalid) is not bool or invalid and sample is not None:
            raise ValueError('invalid owned clock receiver state')
        if sample is not None:
            if not isinstance(sample,dict) or type(sample.get('batch')) is not int or sample['batch']<=0:
                raise ValueError('owned clock does not bind its native batch')
            decode_clock_sample({k:v for k,v in sample.items() if k!='batch'},captured)
        receipt.update(clock=sample,clock_invalid=invalid)
    return receipt


def apply_snapshot(journal, reply, receipt):
    rows,faults=reply['contacts'],reply['faults']
    revision=receipt['revision']
    if (not isinstance(rows,list) or len(rows)>journal.contacts.maxlen
            or not isinstance(faults,list) or len(faults)>min(revision,journal.tail_fault_records.maxlen)
            or any(not isinstance(x,dict) for x in rows+faults)
            or [f['revision'] for f in faults]!=list(range(revision-len(faults)+1,revision+1))
            or (not faults and revision!=0)):
        raise ValueError('invalid contact or fault inventory in tail snapshot')
    with journal.tail_lock:
        prior=journal.tail_snapshot_receipt
        if (revision<journal.tail_fault_revision or
                (prior and receipt['captured_ns']<=prior['captured_ns'])):
            raise ValueError('contact tail snapshot regressed')
        journal.contacts.clear()
        journal.contacts.extend(rows)
        journal.tail_fault_records.clear()
        journal.tail_fault_records.extend(faults)
        journal.tail_fault_revision=revision
        journal.tail_snapshot_receipt=receipt


def validate_receipt(receipt):
    value=snapshot_receipt(receipt,receipt['pid'],receipt['request'],receipt['requested_ns'],receipt['observed_ns'])
    if value!=receipt:
        raise ValueError('tail snapshot receipt fields changed')


class HeldTailReceiver:
    def __init__(self, owner, journal, *, topic=TAIL_TOPIC):
        self.journal=journal
        self.sequence=0
        self.process=None
        self.channel,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        try:
            for s in (self.channel,child):
                s.setsockopt(socket.SOL_SOCKET,socket.SO_SNDBUF,2*MAX_PACKET)
                s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,2*MAX_PACKET)
            fd=child.fileno()
            self.process=subprocess.Popen([sys.executable,'-B','-m',MODULE,'--worker',str(fd),
                owner.get_name()+'_tail_receiver',journal.contact_profile,topic],pass_fds=(fd,))
            child.close()
            self.channel.settimeout(4.)
            if self.channel.recv(8)!=b'RDY':
                raise RuntimeError('independent contact tail worker did not become ready')
            self.channel.settimeout(MAX_READ_NS/1e9)
            self.journal.tail_source=self
        except BaseException:
            self.close()
            raise
        finally:
            child.close()

    def refresh(self, *, confirm_clock=False):
        if self.journal.tail_receiver_error is not None:
            raise ValueError(self.journal.tail_receiver_error)
        try:
            if self.process.poll() is not None:
                raise ValueError('owned tail worker has exited')
            self.sequence+=1
            requested=monotonic_ns()
            self.channel.settimeout(MAX_READ_NS/1e9)
            self.channel.send(self.sequence.to_bytes(8,'big')+(b'C' if confirm_clock else b''))
            remaining=requested+MAX_READ_NS-monotonic_ns()
            if remaining<=0:raise ValueError('tail snapshot request timed out')
            self.channel.settimeout(remaining/1e9)
            data=self.channel.recv(MAX_PACKET+1)
            observed=monotonic_ns()
            if self.process.poll() is not None or not 0<len(data)<=MAX_PACKET:
                raise ValueError('missing or oversized contact tail snapshot')
            reply=json.loads(data)
            receipt=snapshot_receipt(reply,self.process.pid,self.sequence,requested,observed)
            apply_snapshot(self.journal,reply,receipt)
            return receipt
        except (OSError,ValueError,KeyError,TypeError,OverflowError) as error:
            self.journal.tail_receiver_error='independent tail snapshot failed: '+str(error)
            raise ValueError(self.journal.tail_receiver_error) from error

    def close(self):
        self.journal.tail_source=None
        if self.journal.tail_receiver_error is None:
            self.journal.tail_receiver_error='owned tail worker closed'
        if self.process is not None and self.process.poll() is None:
            try:self.channel.send(b'Q')
            except OSError:pass
        self.channel.close()
        if self.process is not None:
            try:
                if self.process.wait(timeout=2.)!=0:
                    raise RuntimeError('independent contact tail worker exited abnormally')
            except subprocess.TimeoutExpired as error:
                self.process.kill()
                self.process.wait(timeout=2.)
                raise RuntimeError('independent contact tail worker did not shut down') from error


def run_worker(fd,name,profile,topic):
    import rclpy
    from rclpy.executors import ExternalShutdownException,ShutdownException,SingleThreadedExecutor
    from std_msgs.msg import String

    journal=LiveInputs(contact_profile=profile,read_tail_clock=True)
    rclpy.init(args=[])
    node=rclpy.create_node(name,namespace='/',use_global_arguments=False,enable_rosout=False)
    exe=SingleThreadedExecutor(context=node.context)
    try:
        node.create_subscription(String,topic,journal.contact_batch,10)
        if not exe.add_node(node):raise RuntimeError('cannot register owned tail subscription')
        with socket.socket(fileno=fd) as channel:
            channel.setblocking(False)
            channel.send(b'RDY')
            sequence=0
            while rclpy.ok():
                exe.spin_once(timeout_sec=.001)
                try:msg=channel.recv(16)
                except BlockingIOError:continue
                if not msg or msg==b'Q':return
                sequence+=1
                if (len(msg) not in (8,9) or msg[8:] not in (b'',b'C')
                        or int.from_bytes(msg[:8],'big')!=sequence):
                    raise ValueError('unexpected tail snapshot request')
                if msg[8:]==b'C':
                    until=monotonic_ns()+CLOCK_WAIT_NS
                    while (not journal.tail_clock_invalid and journal.contacts
                           and (journal.tail_clock is None
                                or journal.tail_clock['stamp_ns']<journal.contacts[-1]['stamp_ns'])
                           and monotonic_ns()<until):
                        exe.spin_once(timeout_sec=max(0.,min(.001,(until-monotonic_ns())/1e9)))
                data=json.dumps(dict(pid=os.getpid(),request=sequence,captured_ns=monotonic_ns(),
                    clock=journal.tail_clock,clock_invalid=journal.tail_clock_invalid,
                    revision=journal.tail_fault_revision,contacts=list(journal.contacts),
                    faults=list(journal.tail_fault_records)),separators=(',',':'),allow_nan=False).encode()
                if len(data)>MAX_PACKET:
                    raise ValueError('tail snapshot exceeds the transport bound')
                channel.send(data)
    except (ExternalShutdownException,ShutdownException):
        pass
    finally:
        exe.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    if len(sys.argv)!=6 or sys.argv[1]!='--worker' or int(sys.argv[2])<=2:
        raise SystemExit('contact tail worker requires its inherited local descriptor')
    run_worker(int(sys.argv[2]),sys.argv[3],sys.argv[4],sys.argv[5])
