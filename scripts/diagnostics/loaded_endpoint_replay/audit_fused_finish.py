"""Regrade one complete simulated workcell run from acquired poses, contact pairs, command and Home feedback."""
import argparse
from math import degrees,dist
from pathlib import Path
import sys
import yaml
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory
from moveit_msgs.msg import RobotTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict
from audit_fused_placement import audit as descent_audit
from audit_fresh_outside_chain import load_cdr
from check_bounded_connection import parse
from check_measured_release import read_open,OPEN,STEPS
from execute_loaded_release import observed_support,placement
from execute_loaded_retreat import evidence_reason
from gazebo_closure_probe import contact_fingers,FINGERS
from gazebo_probe_lift import measure_lift
from gazebo_loaded_transfer import transfer_matches
from home_joint_readback import evaluate
from inspect_endpoint_sensors import ROOT,atomic,read,digest,require
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.shared_hand_execution import JOINTS
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.start_scene_admission import HOME,POSITION_LIMITS


def contact_window(row):
    require(all(0<=row['observed_ns']-c['stamp_ns']<=200_000_000 for c in row['contacts']),'stale support')
    table,fingers=observed_support(row['contacts'])
    require(table==row['table_stamps'] and fingers==row.get('finger_contact_samples',row.get('finger_contacts')) and
            table>=3 and not fingers,'missing support or lingering contact')
    return table


def interval_ledger(r):
    spans=[]
    for op in [r['execution'],r['open_execution'],r['recenter_execution'],r['physical_lift'],r['physical_transfer'],*r['placement_stages']]:
        spans.append((op['issued_monotonic_s'],op['terminal_monotonic_s']))
    for op in r['suffix'].values():spans.append((op['wait_started_monotonic_s'],op['terminal_monotonic_s']))
    begin=r['task_started_monotonic_s'];end=begin+r['complete_workcell']['wall_s']
    spans.sort();require(all(begin<=a<b<=end for a,b in spans) and all(a[1]<=b[0] for a,b in zip(spans,spans[1:])),'overlapping waits')
    excluded=sum(b-a for a,b in spans);consumed=end-begin-excluded
    require(abs(consumed-r['suffix']['home_hand']['compute_s'])<.02 and consumed<=r['complete_workcell']['compute_s']<40
            and r['complete_workcell']['compute_s']+excluded<240,'computation or coordinator ledger differs')
    return dict(measured_wall_to_home_s=end-begin,excluded_s=excluded,compute_to_home_s=consumed,
                compute_after_checker_shutdown_s=r['complete_workcell']['compute_s'])


def audit(root):
    r=read(root/'result.json');plan=read(root/'plan.json');trace=read(root/'object_observer.json')
    require(plan['finish_workcell'] and r['passed'] and not r['errors'] and r['qualification'] is False and
            r['controller_goals']==17 and r['observed_hand_goals']==3 and all(r['suffix'][k]['verified'] for k in ('release','retreat','home','home_hand')),
            'expected completed development task')
    require(read(root/'cleanup.json')['graceful_launch_exit'] and not read(root/'cleanup.json')['residual_owned_group'] and
            trace['transport']['permanent_fault'] is None,'unclean exit or invalid pose stream')
    descent=descent_audit(root,suffix=True);require(descent['physical_descent_verified'],'missing descent')
    physical=read(root/'gazebo_close_result.json');dispatch=read(root/'gazebo_close_dispatch.json')['ros_ns']
    count=len({row['stamp_ns'] for row in physical['contacts'] if contact_fingers(row['contacts'])==FINGERS and
               dispatch<row['stamp_ns']<=physical['observed_ros_ns'] and physical['observed_ros_ns']-row['stamp_ns']<=200_000_000})
    require(count==physical['bilateral_samples'] and count>=3 and physical['action_status']==4 and physical['action_error']==0
            and all(abs(f-.024)<=.004 for f in physical['finger_positions_m']),'close not verified')
    from workcell_fk import module_for
    cfg=root/'generated/matched_params.yaml';endpoint_fk=module_for(read(root/'generated/result.json'))
    fk=endpoint_fk.EndpointFk(yaml.safe_load(cfg.read_text())['payload_prediction_server']['ros__parameters']['robot_description'])
    by_seq={x['sequence']:x for x in trace['rows']};loaded={}
    for label,folder,filename in [('lift','before_lift_sweep','checked_trajectory.cdr'),('transfer','before_transfer_sweep','command.cdr')]:
        op=r['physical_'+label];checked=read(root/folder/'result.json');p=root/folder/filename
        require(op['reached'] and (op['terminal_status'],op['moveit_code'])==(4,1) and
                checked['passes']==1 and checked['enclosing'] and checked['family_size']==27 and digest(p)==op['spline_sha256'] and
                op['command_sha256']==trajectory_digest(RobotTrajectory(joint_trajectory=load_cdr(p,JointTrajectory))),'unbound loaded action')
        samples=[x for x in trace['rows'] if op['reference_sequence']<=x['sequence']<=op['endpoint_sequence']]
        first=by_seq[op['reference_sequence']]['pose'];last=by_seq[op['endpoint_sequence']]['pose']
        delta=[last['position'][k]-first['position'][k] for k in 'xyz']
        angle=max(rotation_distance(s['pose'],first) for s in samples)
        a,b=[fk.pose([op[field][k] for k in ARM])[:3] for field in ('start_joints','final_joints')]
        hand=[y-x for x,y in zip(a,b)]
        stamps=read(root/f'{label}_contact_stamps.json');ts=stamps['bilateral_ns']
        require(ts==sorted(set(ts)) and stamps['command_sha256']==op['command_sha256'] and
                max([samples[-1]['ros_ns']-ts[-1],*(y-x for x,y in zip(ts,ts[1:]))])<=200_000_000 and
                max(y['ros_ns']-x['ros_ns'] for x,y in zip(samples,samples[1:]))<=200_000_000 and angle<=.08727,'load trace gap or tilt')
        passed=measure_lift(hand,delta,op['final_bilateral_stamps']) if label=='lift' else transfer_matches(
            hand,delta,dist(b,op['desired_hand_m']),angle,op['final_bilateral_stamps']) and dist([last['position'][k] for k in 'xy'],[.5,-.3])<=.002
        require(passed,'load did not follow hand');loaded[label]=dict(delta_m=delta,peak_deg=degrees(angle))
    opening=root/'release_preflight/live_release_check';gate=read(opening/'result.json')
    ids=[str(i*100+j) for i in range(3) for j in range(STEPS+1)]
    checks=read_open((opening/'opening.log').read_text(),ids)
    require(checks==gate['rows'] and not any(s['unexpected_collision'] for s in checks.values()) and
            all(not checks[str(i*100+STEPS)]['strict_collision'] for i in range(3)) and
            all(digest(opening/f'{i}.cdr')==gate['requests_sha256'][i] for i in ids),'opening geometry differs')
    goal=read(root/'gazebo_release_goal.json');w=goal['goal']['trajectory'];released=read(root/'gazebo_release_result.json')
    rows=released['rows'];ref=rows[-1]['object']['pose']
    require(w['joint_names']==JOINTS and w['points'][-1]['positions']==[OPEN,OPEN] and goal['preflight_sha256']==digest(opening/'result.json')
            and len(rows)==5 and (released['action_status'],released['controller_error'])==(4,0),'invalid opening')
    support=[];first=rows[0]['object']['pose']
    for row in rows:
        pose=row['object']['pose'];support.append(contact_window(row))
        require(by_seq[row['object']['sequence']]['pose']==pose and placement(pose)['settled_geometry_passed'] and
                all(abs(row['joints'][j]-OPEN)<=.004 for j in JOINTS) and max(abs(row['joints'][j]-goal['dispatch_joints'][j]) for j in ARM)<=.001 and
                dist(first['position'].values(),pose['position'].values())<=.0008 and rotation_distance(first,pose)<=.0174533,'release did not settle')
    motions={}
    for name in ('retreat','home'):
        d=root/f'live_{name}_preview';p=d/'0-spline.cdr';jt=load_cdr(p,JointTrajectory);check={ '0':dict(submitted_points=len(jt.points))}
        parse((d/'strict.log').read_text(),check);goal=read(root/f'gazebo_{name}_goal.json');terminal=read(root/f'gazebo_{name}_terminal.json')
        require(check['0']['passed'] and check['0']['sampled_clearance_m']>=.005 and
                goal['source_sha256']==digest(p) and goal['goal']['trajectory']['joint_trajectory']==message_to_ordereddict(jt) and
                (terminal['status'],terminal['error'],terminal['reason'])==(4,1,None),'uncertified supported motion')
        witnesses=read(root/f'gazebo_{name}_trace.json')['rows'];end=read(root/f'gazebo_{name}_result.json')
        table,fin=observed_support(end['contacts'])
        require(witnesses and all(not evidence_reason(ref,x['pose'],x['fingers']) for x in witnesses) and
                table>=3 and not fin and placement(end['object']['pose'])['settled_geometry_passed'] and
                max(abs(end['joints'][j]-v) for j,v in zip(ARM,jt.points[-1].positions,strict=True))<=.001,'support or arm endpoint differs')
        motions[name]=dict(samples=len(witnesses),clearance_m=check['0']['sampled_clearance_m'],table_stamps=table)
    validation=read(root/'gazebo_home_validation.json');final=[]
    require(validation['status']==4 and validation['controller_error']==0 and len(validation['rows'])==3,'missing Home hand response')
    for row in validation['rows']:
        joints,refused=evaluate(row['joint_readback'])
        require(refused is None and joints==row['joints'] and contact_window(row)>=3 and not evidence_reason(ref,row['object']['pose'],0)
                and placement(row['object']['pose'])['settled_geometry_passed'],'canonical Home readback failed')
        err=[abs(v-q) for v,q in zip(joints['positions'],HOME,strict=True)]
        require(all(e<=lim for e,lim in zip(err,POSITION_LIMITS,strict=True)),'Home joint limits failed');final.append(err)
    settled=placement(validation['rows'][-1]['object']['pose'])
    return dict(source_sha256=digest(root/'result.json'),commands=r['controller_goals'],loaded=loaded,
                stages_verified=len(descent['stages']),support_stamps=support,settled_error_m=settled['center_error_m'],
                upright_deg=degrees(settled['tilt_rad']),motions=motions,canonical_home_samples=len(final),
                worst_home_joint_errors=[max(values) for values in zip(*final)],budget=interval_ledger(r),
                qualification=False,development_workcell_verified=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();root=a.source.resolve();out=a.out.resolve()
    require(root.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(root) and not out.exists(),'fresh local audit required')
    report=audit(root);atomic(out,report);print(report)
