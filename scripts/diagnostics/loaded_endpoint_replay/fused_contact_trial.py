"""One Gazebo closure after measured negative-Y recenter; never dispatch an arm or lift goal."""
import time

from audit_fused_arrival import run as audit_arrival
from execute_live_transit import scene,scene_authority
from inspect_endpoint_sensors import atomic,require
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.start_scene_admission import joint_record
from preview_fused_recenter import calibrated_frames,contained,observed_boxes


def admission(now,ros,source,received,joint,checked,q,lower,upper,envelope):
    require(0<=ros-source<=250_000_000 and 0<=now-received<=.25 and
            0<=ros-joint['stamp_ns']<=250_000_000 and 0<=now-joint['received_monotonic_s']<=.25,
            'visual/contact candidate or joint feedback expired')
    require(contained(lower,upper,envelope),'close refresh outside measured arrival envelope')
    actual=dict(zip(joint['names'],joint['positions'],strict=True))
    require(all(abs(actual[n]-checked[n])<.0001 and abs(actual[n]-q[n])<.0001 for n in ARM) and
            all(abs(actual[n]-.04)<.00005 for n in ('panda_finger_joint1','panda_finger_joint2')),
            'arm or fingers changed since arrival checks')
    return dict(ros_ns=ros,expires_ns=source+250_000_000,wall_since_candidate_ns=round((now-received)*1e9),
                joint_stamp_ns=joint['stamp_ns'],source_stamp_ns=source)


def close(out,binary,motion,probe,node,recorder,obs,latest,authority,budget):
    budget()
    audited=audit_arrival(out,binary,out/'before_close_sweep',arrival=motion)
    require(audited['passes']==audited['cases']==81,'arrival closure sweep refused')
    calibrated=calibrated_frames(out)
    # Prime the verified overhead cache from the same arrival, never from a different run.
    arrived,_,_,_=observed_boxes(out,'recenter_arrival',calibrated)
    j=arrived[-1]['observation']['joint'];checked=dict(zip(j['names'],j['positions'],strict=True))
    require(scene_authority(scene(node))==authority and probe.client.server_is_ready(),'scene or controller changed')
    fresh,floor=recorder.collect(out,'close_refresh',obs,latest,motion['final']['positions'],1,ingress_ns=100_000_000)
    frames,sides,tops,faces=observed_boxes(out,'close_refresh',calibrated)
    f,=frames;b,=sides;t,=tops;s,=faces;row,=fresh;paired=row['joint']
    stamp=min(f['rgb_stamp_ns'],f['cloud_stamp_ns'],s['stamp_ns'])
    require(s['valid'] and t['state']=='bounded' and stamp>floor and
            b['overhead_publication_ns']==f['publication_stamp_ns'] and abs(b['stamp_ns']-f['rgb_stamp_ns'])<=70_000_000 and
            abs(b['stamp_ns']-f['cloud_stamp_ns'])<=50_000_000,'unpaired contact candidate')
    lower=[t['lower_xy_m'][0],max(t['lower_xy_m'][1],s['lower_y_m']),t['z_center_m']-t['z_half_m']]
    upper=[t['upper_xy_m'][0],min(t['upper_xy_m'][1],s['upper_y_m']),t['z_center_m']+t['z_half_m']]
    envelope=dict(lower_m=motion['arrival_lower_m'],upper_m=motion['arrival_upper_m'])
    q=dict(zip(paired['names'],paired['positions'],strict=True))
    atomic(out/'close_candidate.json',dict(lower_m=lower,upper_m=upper,checked=envelope,paired_joint=paired,
                                            stamp_ns=stamp,receipt=row['receipt_monotonic_s'],compute_s=budget()))
    def check():
        require(scene_authority(scene(node))==authority,'scene changed before closure')
        msg,at=latest['joint_observation'];now=time.monotonic();ros=node.get_clock().now().nanoseconds
        joint=joint_record(msg,ros*1e-9,now-at,steady_now_s=now,check_home=False)
        receipt=admission(now,ros,stamp,row['receipt_monotonic_s'],joint,checked,q,lower,upper,envelope)
        receipt['compute_at_send_s']=budget()
        return receipt
    verified=probe.close_checked(out,q,check)
    require(verified,'Gazebo did not verify the bilateral contact and measured opening')
    return dict(bilateral_contact_verified=True,lift_commanded=False,compute_s=budget())
