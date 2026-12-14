"""Stop and resume only the verified oblique bridge of this diagnostic launch."""
import os
from pathlib import Path
import re
import signal
import time

import rclpy

from approach_rgbd_observation import stamp

def bridge_pid(log):
    owners = re.findall(
        r'^\[(parameter_bridge-\d+)\].*\[readonly_side_metric_bridge\]: '
        r'Creating GZ->ROS Bridge: \[/side_metric/points ',log,re.MULTILINE)
    if len(owners)!=1:
        raise ValueError('expected one isolated oblique bridge')
    pids = re.findall(r'^\[INFO\] \['+re.escape(owners[0])+r'\]: process started with pid \[(\d+)\]',
                      log,re.MULTILINE)
    if len(pids)!=1:
        raise ValueError('expected one oblique bridge process identity')
    return int(pids[0])


def verify_outage(online,cameras,launch,log):
    if online.lease.state!='CANDIDATE' or launch.poll() is not None:
        raise ValueError('depth outage requires an active candidate and owned launch')
    pid = bridge_pid(log.read_text())
    proc = Path('/proc')/str(pid)
    descriptor = os.pidfd_open(pid)
    now = lambda:online.node.get_clock().now().nanoseconds
    try:
        cmd = (proc/'cmdline').read_bytes().split(b'\0')
        if (os.getpgid(pid)!=launch.pid or os.getsid(pid)!=launch.pid
                or Path(os.readlink(proc/'exe')).name!='parameter_bridge'
                or not any(arg.startswith(b'/side_metric/points@') for arg in cmd)
                or any(arg.startswith(b'/near_top_metric/points@') for arg in cmd)):
            raise ValueError('refusing to signal a process outside the owned oblique bridge')
        signal.pidfd_send_signal(descriptor,signal.SIGSTOP)
        try:
            deadline = time.monotonic()+.15
            while (proc/'stat').read_text().rsplit(')',1)[1].split()[0]!='T':
                if time.monotonic()>=deadline:
                    raise ValueError('oblique bridge did not stop')
                time.sleep(.002)
            floor = now()
            online.record('bridge_stopped',floor)
            arrivals = [[],[]]
            deadline = time.monotonic()+2.
            while online.lease.state=='CANDIDATE' and time.monotonic()<deadline:
                rclpy.spin_once(online.node,timeout_sec=.02)
                for camera,rows in zip(cameras,arrivals,strict=True):
                    rows.extend(stamp(msg) for msg,_,_ in camera.take_arrivals() if stamp(msg)>floor)
                online.tick()
            if (online.lease.state!='REVOKED' or now()<=floor or arrivals[0] or not arrivals[1]
                    or (proc/'stat').read_text().rsplit(')',1)[1].split()[0]!='T'):
                raise ValueError('outage did not show an isolated stream loss and revocation')
            online.record('outage_observed',now(),fresh_oblique_ns=arrivals[0],
                          fresh_near_top_ns=arrivals[1])
        finally:
            signal.pidfd_send_signal(descriptor,signal.SIGCONT)
        resume = now()
        deadline = time.monotonic()+2.
        while time.monotonic()<deadline:
            rclpy.spin_once(online.node,timeout_sec=.02)
            fresh = [stamp(msg) for msg,_,_ in cameras[0].take_arrivals() if stamp(msg)>resume]
            if fresh:
                online.record('bridge_resumed',now(),fresh_oblique_ns=fresh,resume_floor_ns=resume)
                return
        raise ValueError('resumed bridge did not deliver fresh oblique depth')
    finally:
        os.close(descriptor)
