"""Bind the fresh branch, plan, trajectory sent and stationary simulator feedback."""
import argparse
from math import dist
from pathlib import Path
from types import SimpleNamespace
import sys
import yaml
from scipy.spatial.transform import Rotation
from moveit_msgs.action import MoveGroup,ExecuteTrajectory
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.capture_log import readback_errors
from panda_manipulation.start_scene_admission import replay_readback
from panda_manipulation.shared_arm_timing import POLICY,response_timing_errors,trajectory_digest
from panda_manipulation.resumable_experiment import atomic
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from audit_nominal_clearance_deadline import ROOT,read,require,digest
from check_live_transit import ARM,validated_path
from audit_fresh_outside_chain import load_cdr
from check_standoff import arm,hand_goal
from approach_rgbd_observation import evaluate
from live_outside_pregrasp import view,final_age_check
from run import octets


def audit(folder):
    result=read(folder/'result.json');plan=read(folder/'plan.json');g=folder/'generated'
    ex=result['execution'];e=read(g/'result.json');log=(folder/'launch.log').read_bytes()
    require(not result['physical_grasp'] and not result['qualification'] and plan['execute'] and
            plan['world_sha256']==digest(folder/'world.sdf') and result['shutdown']['verified'] and
            not readback_errors(result['log'],log),'run identity or shutdown not verified')
    op=result.get('open_execution',{});count=1+int(op.get('sent',False))
    require(count<=plan['controller_limit']<=2 and (not op or plan.get('execute_open_approach')) and
            result['controller_goals']==log.count(b'[panda_arm_controller]: Received new action goal')==count and
            log.count(b'Received new action goal')==count and log.count(b'owned_execute_trajectory_v1 ready')==1 and
            ex['sent'] and ex['accepted'] and ex['reached'] and (ex['status'],ex['moveit_code'])==(4,1),'one successful arm action required')
    initial,planning=[replay_readback(read(folder/k)) for k in ('initial.json','planning_start.json')]
    require(e['live_observation_sha256']==digest(folder/'reference.json') and e['live_admission_sha256']==digest(folder/'initial.json')
            and initial['active_scene']['signature']==planning['active_scene']['signature']
            and initial['robot_description_sha256']==planning['robot_description_sha256']==e['robot_description_sha256'],
            'scene or model binding differs')
    ref,view2,gate=[read(folder/k) for k in ('reference.json','planning_observation.json','dispatch_gate.json')]
    joint=gate['joint'];row=gate['observation']
    require(0<gate['elapsed_s']<plan['maximum_computation_s']==40. and
            view(row,joint,round(joint['ros_now_s']*1e9),joint['observed_monotonic_s'],view2)==gate['skews'] and
            dist(row['position_m'],ref['position_m'])<=.002 and dist(view2['position_m'],ref['position_m'])<=.002
            and [e['observed_target']['position'][k] for k in 'xyz']==ref['position_m'],'visual guard differs')
    if 'after_gate_write' in ex:
        last=ex['after_gate_write'];final_age_check(row,joint,view2,last['ros_ns'],last['monotonic_s'])
        require(gate['elapsed_s']<=last['elapsed_s']<40. and last['monotonic_s']<=ex['issued_monotonic_s'],'final deadline differs')
    case=e['cases']['45'];pick,_=case['local_pair']
    pre=load_cdr(g/'outside_45'/('sections-'+pick)/'1-80.cdr')
    goal=read(folder/'plan_request.json')
    require(goal['planning_options']['plan_only'] is True and goal['planning_options']['replan'] is False and
            case['pick_sections'][pick]['approach']['passed'] and pick in case['pick']['passed'],'branch or plan mode differs')
    start=goal['request']['start_state']['joint_state']
    goals,=goal['request']['goal_constraints'];constraints=goals['joint_constraints']
    target=[x['position'] for x in constraints]
    require([x['joint_name'] for x in constraints]==list(ARM) and target==arm(pre).tolist() and
            all(x['tolerance_above']==x['tolerance_below']==.0005 for x in constraints) and
            start['name']==planning['joint_state']['names'] and start['position']==planning['joint_state']['positions'],'plan changed start or goal')
    raw=read(folder/'plan_response.json');reply=MoveGroup.Result();set_message_fields(reply,octets(raw['result']))
    require(validated_path(SimpleNamespace(status=raw['status'],result=reply),start['position'][:7],target)==result['plan'],'plan result differs')
    cmd=ExecuteTrajectory.Goal();set_message_fields(cmd,read(folder/'execution_request.json'))
    timed=RetimeArmTrajectory.Response();set_message_fields(timed,octets(read(folder/'retime.json')))
    request=RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='READY_WORLD',trajectory=reply.planned_trajectory,
                                        command_clearance_policy='phase_world_clearance_v1')
    require(not response_timing_errors(request,timed) and cmd.controller_names==['panda_arm_controller'] and
            timed.trajectory==cmd.trajectory and trajectory_digest(cmd.trajectory)==ex['trajectory_sha256'] and
            timed.clearance_samples==timed.validated_samples and timed.minimum_world_clearance_m==ex['clearance_m']>=.005,
            'retiming, clearance or dispatch identity differs')
    end=ex['final'];q=[end['positions'][k] for k in ARM]
    require(max(abs(a-b) for a,b in zip(q,target,strict=True))==ex['maximum_target_error_rad']<=.005 and
            all(abs(end['positions'][k]-.04)<.00005 for k in ('panda_finger_joint1','panda_finger_joint2'))
            and end['stamp_s']>ex['start']['stamp_s'],'end feedback differs')
    fk_dir=ROOT/'artifacts/runs/coupled_clearance_fk_20261118';library,=fk_dir.glob('endpoint_fk*.so')
    require(digest(library)==e['fk_sha256'],'FK implementation changed')
    sys.path.insert(0,str(fk_dir));import endpoint_fk
    params=yaml.safe_load((g/'matched_params.yaml').read_text())['payload_prediction_server']['ros__parameters']
    fk=endpoint_fk.EndpointFk(params['robot_description']);actual=fk.pose(q);wanted=hand_goal(pre)
    xyz=dist(actual[:3],wanted[:3]);angle=(Rotation.from_quat(actual[3:]).inv()*Rotation.from_quat(wanted[3:])).magnitude()
    require(xyz<=.001 and angle<=.01,'pre-grasp FK missed registered endpoint bounds')
    summary=dict(source_commit=plan['commit'],capture_sha256=digest(folder/'result.json'),controller_goals=count,gripper_goals=0,
        trajectory_sha256=ex['trajectory_sha256'],sampled_clearance_m=ex['clearance_m'],clearance_samples=timed.clearance_samples,
        max_target_error_rad=ex['maximum_target_error_rad'],measured_hand_position_error_m=xyz,measured_hand_angle_rad=angle,
        elapsed_before_dispatch_s=gate['elapsed_s'],skews_ns=gate['skews'],physical_grasp=False,qualification=False)
    if plan.get('observe_arrival'):
        report=read(folder/'arrival_view.json')
        recomputed=evaluate(ref,report['samples'],report['settled_ros_ns'])
        require(report['settled_ros_ns']>=round(end['stamp_s']*1e9) and report['reference']==ref and
                recomputed==report and report['compatible']==result['arrival_visible'],'arrival view verdict changed')
        summary.update(visible=report['compatible'],post_frames=len(report['samples']),
                       center_errors_m=[s['delta_m'] for s in report['samples']],area_ratios=[s['area_ratio'] for s in report['samples']])
    if plan.get('preview_open_approach') and 'open_approach' in result:
        from moveit_msgs.srv import GetCartesianPath
        from panda_manipulation.payload_contact_session import scene_snapshot
        from panda_manipulation.execution_scene_readback import snapshot_errors
        incomplete_score=(result['errors']==["NameError: name 'ARM' is not defined"] and not result['passed'] and
                          op.get('reached') is True and not (folder/'object_observations.json').exists())
        require(summary['visible'] and (result['passed'] and not result['errors'] or incomplete_score),'unsafe open approach preview')
        proof=result['open_approach'];req=GetCartesianPath.Request();ans=GetCartesianPath.Response()
        set_message_fields(req,octets(read(folder/'open_path_request.json')))
        set_message_fields(ans,octets(read(folder/'open_path_reply.json')))
        tr=RetimeArmTrajectory.Response();set_message_fields(tr,octets(read(folder/'open_retime.json')))
        timing=RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='READY_WORLD',command_clearance_policy='phase_world_clearance_v1',trajectory=ans.solution)
        j=req.start_state.joint_state;qq=dict(zip(j.name,j.position,strict=True))
        require(req.avoid_collisions and len(req.waypoints)==80 and req.max_step==.001 and qq==proof['actual_start']['positions']
                and not req.start_state.attached_collision_objects and req.header.frame_id=='panda_link0' and req.link_name=='panda_hand'
                and ans.fraction==1. and ans.error_code.val==1 and not response_timing_errors(timing,tr)
                and not snapshot_errors(scene_snapshot(timed.source_scope),scene_snapshot(tr.source_scope))
                and proof['timed_sha256']==trajectory_digest(tr.trajectory)
                and proof['clearance_m']==tr.minimum_world_clearance_m>=.005 and proof['commanded'] is False
                and not (folder/'approach_execution_request.json').exists() and proof['elapsed_computation_s']<40.,
                'open approach preview not bound to scene, measured start or retimed path')
        q_end=dict(zip(tr.trajectory.joint_trajectory.joint_names,tr.trajectory.joint_trajectory.points[-1].positions,strict=True))
        hand=fk.pose([q_end[k] for k in ARM]);grasp=hand_goal(load_cdr(g/'outside_45'/(pick+'.cdr')))
        require(abs(dist(hand[:3],grasp[:3])-proof['end_error_m'])<1e-7 and proof['end_error_m']<=.001 and
                (Rotation.from_quat(hand[3:]).inv()*Rotation.from_quat(grasp[3:])).magnitude()<=.01,'planned FK differs')
        summary.update(open_approach=proof)
        if plan.get('vertical_checker_sha256'):
            from preview_open_outside import open_axis,vertical_line
            bisector=plan.get('bisector',False)
            points=tr.trajectory.joint_trajectory.points
            require(plan['vertical_checker_sha256']==e['vertical_checker_sha256'] and e['approach_frame']==('bisector' if bisector else 'base_vertical')
                    and case['pick_sections'][pick]['approach']['length_limit_rad']==.5
                    and all(abs(a-b-.08*d)<1e-8 for a,b,d in zip(wanted[:3],grasp[:3],open_axis(grasp,bisector)))
                    and proof['vertical_geometry']==vertical_line([fk.pose(list(p.positions)) for p in points],grasp,bisector=bisector),
                    'vertical pre-grasp or actual retimed line differs')
            if op.get('sent'):
                from panda_manipulation.attachment_calibration import rotation_distance
                second=ExecuteTrajectory.Goal();set_message_fields(second,read(folder/'vertical_execution_request.json'))
                last_retime=RetimeArmTrajectory.Response();set_message_fields(last_retime,octets(read(folder/'vertical_retime.json')))
                gate2=read(folder/'vertical_gate.json');clock=op['after_gate_write']
                final_age_check(gate2['observation'],gate2['joint'],report['samples'][-1],clock['ros_ns'],clock['monotonic_s'])
                require(gate2['elapsed_s']<=clock['elapsed_s']<40 and clock['monotonic_s']<=op['issued_monotonic_s']
                        and dist(gate2['observation']['position_m'],ref['position_m'])<=.002 and
                        second.controller_names==['panda_arm_controller'] and second.trajectory==tr.trajectory==last_retime.trajectory and
                        not response_timing_errors(timing,last_retime) and last_retime.minimum_world_clearance_m==op['clearance_m']
                        and last_retime.validated_samples==last_retime.clearance_samples>0
                        and not snapshot_errors(scene_snapshot(tr.source_scope),scene_snapshot(last_retime.source_scope)) and
                        op['reached'] and op['accepted'] and (op['status'],op['moveit_code'])==(4,1) and
                        op['trajectory_sha256']==proof['timed_sha256'] and op['clearance_m']>=.005,'open approach dispatch differs')
                hand=fk.pose([op['final']['positions'][k] for k in ARM])
                fk_error=dist(hand[:3],grasp[:3])
                require(fk_error<=.001 and (incomplete_score or fk_error==op['hand_position_error_m']) and
                        (Rotation.from_quat(hand[3:]).inv()*Rotation.from_quat(grasp[3:])).magnitude()<=.01 and
                        all(abs(op['final']['positions'][k]-.04)<.00005 for k in ('panda_finger_joint1','panda_finger_joint2')),
                        'measured open hand endpoint differs')
                if incomplete_score:
                    return dict(summary,open_executed=True,open_endpoint_error_m=fk_error,terminal='FAILED',
                                reason=result['errors'][0],target_motion_verified=False)
                trace=read(folder/'object_observations.json');rows=trace['rows'];first=rows[0]['pose']
                from panda_manipulation.loaded_transfer_watch import acquisition_receipt_skew,gazebo_world_binding
                oracle=read(folder/'object_observer.json');source_frame=gazebo_world_binding(folder/'world.sdf')['frame_id']
                by_seq={r['sequence']:r for r in oracle['rows']}
                require(oracle['used_for_control'] is False and oracle['transport']['permanent_fault'] is None and
                        all(r==by_seq[r['sequence']] and abs(acquisition_receipt_skew(r,source_frame))<=150_000_000 for r in rows),
                        'object samples not bound to the independent observer')
                excursion=max(dist(first['position'].values(),r['pose']['position'].values()) for r in rows)
                turn=max(rotation_distance(first,r['pose']) for r in rows)
                require(rows[0]['ros_ns']<=trace['start_ros_ns']==clock['ros_ns']<trace['end_ros_ns']==round(op['final']['stamp_s']*1e9)<rows[-1]['ros_ns']
                        and all(0<b['ros_ns']-a['ros_ns']<=150_000_000 for a,b in zip(rows,rows[1:])) and
                        excursion==op['target_excursion_m']<=.002 and turn==op['target_excursion_rad']<=.017453292519943295,
                        'object movement or clock coverage differs')
                summary.update(open_executed=True,open_endpoint_error_m=op['hand_position_error_m'],
                               open_max_joint_error_rad=op['maximum_target_error_rad'],object_samples=len(rows),
                               object_excursion_m=excursion,object_excursion_rad=turn)
                if 'observed_after_open' in op:
                    contact=read(folder/'open_endpoint_view.json')
                    require(contact['reference']==ref and contact['settled_ros_ns']>=round(op['final']['stamp_s']*1e9) and
                            evaluate(ref,contact['samples'],contact['settled_ros_ns'])==contact and contact['compatible']==op['observed_after_open'],
                            'open endpoint observation differs')
                    summary.update(open_endpoint_visible=contact['compatible'],open_endpoint_frames=len(contact['samples']))
                    summary['open_center_errors_m']=[s['delta_m'] for s in contact['samples']]
                    summary['open_area_ratios']=[s['area_ratio'] for s in contact['samples']]
    elif not plan.get('observe_arrival'):require(result['passed'] and not result['errors'],'unexpected terminal failure')
    if plan.get('preview_open_approach') and 'open_approach' not in result:
        require(not result['passed'] and result['errors'] and not (folder/'approach_execution_request.json').exists(),
                'absent approach prediction promoted')
        summary['preview_refusal']=result['errors']
        if result['errors']==['ValueError: Cartesian approach exceeds joint length limit']:
            from moveit_msgs.srv import GetCartesianPath
            req=GetCartesianPath.Request();ans=GetCartesianPath.Response()
            set_message_fields(req,octets(read(folder/'open_path_request.json')));set_message_fields(ans,octets(read(folder/'open_path_reply.json')))
            jt=ans.solution.joint_trajectory
            length=sum(dist(a.positions,b.positions) for a,b in zip(jt.points,jt.points[1:]))
            require(req.avoid_collisions and req.max_step==.001 and len(req.waypoints)==80 and ans.fraction==1. and
                    ans.error_code.val==1 and list(jt.joint_names)==list(ARM) and length>.5 and
                    not (folder/'open_retime.json').exists(),'wrong geometric refusal')
            summary.update(approach_fraction=ans.fraction,approach_length_rad=length,
                           approach_chord_rad=dist(jt.points[0].positions,jt.points[-1].positions))
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();folder=a.run.resolve();out=a.out.resolve()
    require(folder.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(folder) and not out.exists(),'fresh audit required')
    value=audit(folder);atomic(out,value);print(value)
