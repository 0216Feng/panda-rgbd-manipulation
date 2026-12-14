"""Recount simultaneous target/finger contacts independently of the pipeline success flag."""
import argparse
from math import dist,isfinite
from pathlib import Path

from gazebo_closure_probe import FINGERS,contact_fingers
from inspect_endpoint_sensors import ROOT,atomic,read,require,digest
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.shared_hand_execution import JOINTS


def audit(root):
    plan=read(root/'plan.json');result=read(root/'result.json');log=(root/'launch.log').read_text()
    arm=log.count('[panda_arm_controller]: Received new action goal')
    hand=log.count('[panda_hand_controller]: Received new action goal')
    require(plan['close_after_recenter'] and not result['qualification'] and (arm,hand)==(3,1)
            and arm+hand==result['controller_goals'] and result['observed_hand_goals']==hand,'unexpected controller inventory')
    geom=read(root/'before_close_sweep/result.json');cand=read(root/'close_candidate.json')
    send=read(root/'gazebo_close_dispatch.json');end=read(root/'gazebo_close_result.json')
    goal=read(root/'gazebo_close_goal.json')['trajectory']
    require(geom['passes']==geom['cases']==81 and geom['capture_sha256']==digest(root/'recenter_arrival/frames.json') and
            goal['joint_names']==JOINTS and len(goal['points'])==2 and goal['points'][-1]['positions']==[.024,.024] and
            send['simulation_only'] and 0<=send['ros_ns']-cand['stamp_ns']<=250_000_000 and
            0<=send['ros_ns']-send['joint_stamp_ns']<=250_000_000 and 0<=send['wall_since_candidate_ns']<=250_000_000 and
            send['compute_at_send_s']<40 and not end['lift_commanded'],'invalid one-shot closure admission')
    stamps={r['stamp_ns'] for r in end['contacts'] if contact_fingers(r['contacts'])==FINGERS}
    require(all(send['ros_ns']<s<=end['observed_ros_ns'] and end['observed_ros_ns']-s<=200_000_000 for s in stamps)
            and len(stamps)==end['bilateral_samples'],'unpaired or stale contact readback')
    fingers=end['finger_positions_m']
    verified=(len(stamps)>=3 and (end['action_status'],end['action_error'])==(4,0) and end['fresh_joint_feedback']
              and len(fingers)==2 and all(isfinite(v) and abs(v-.024)<=.004 for v in fingers))
    require(verified==end['contact_verified'],'contact verdict differs')
    stream=read(root/'object_observer.json')
    require(not stream['used_for_control'] and stream['transport']['permanent_fault'] is None,'unusable independent pose record')
    ref=max((r for r in stream['rows'] if r['ros_ns']<=send['ros_ns']),key=lambda r:r['ros_ns'])
    rows=[r for r in stream['rows'] if ref['ros_ns']<=r['ros_ns']<=end['observed_ros_ns']]
    require(len(rows)>=2 and max([send['ros_ns']-ref['ros_ns'],end['observed_ros_ns']-rows[-1]['ros_ns'],
                *(b['ros_ns']-a['ros_ns'] for a,b in zip(rows,rows[1:]))])<=150_000_000,'incomplete motion scoring window')
    return dict(source_sha256=digest(root/'result.json'),contacts_sha256=digest(root/'gazebo_close_result.json'),
                arm_goals=arm,hand_goals=hand,contact_verified=verified,bilateral_stamps=len(stamps),
                fingers_m=fingers,physical_grasp=False,lift_verified=False,qualification=False,
                object_samples=len(rows),translation_m=max(dist(r['pose']['position'].values(),ref['pose']['position'].values()) for r in rows),
                rotation_rad=max(rotation_distance(r['pose'],ref['pose']) for r in rows))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();root=a.run.resolve();out=a.output.resolve()
    require(root.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(root) and not out.exists(),'fresh local audit only')
    report=audit(root);atomic(out,report);print(report)
