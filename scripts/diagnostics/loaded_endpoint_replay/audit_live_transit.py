"""Independently replay plan-only request/result bindings."""
import argparse
import json
from math import dist
from pathlib import Path
from types import SimpleNamespace

from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.start_scene_admission import paired_admission_errors, replay_readback
from panda_manipulation.shared_arm_timing import POLICY, response_timing_errors, trajectory_digest
from panda_manipulation.attachment_calibration import rotation_distance

from audit_vertical import digest, read
from check_live_transit import ARM, validated_path
from run import octets


def inspect(run, survey, edge_audit):
    plan, result = (read(run / name) for name in ('plan.json', 'result.json'))
    assert digest(survey) == plan['survey_sha256'] and digest(edge_audit) == plan['original_audit_sha256']
    assert result['expected'] == len(plan['goals'])
    assert not any(result[k] for k in ('physical_grasp','qualification'))
    executed = result.get('execution', {})
    assert result['commands'] is executed.get('sent', False)
    approach = executed.get('approach', {})
    backoff = executed.get('backoff', {})
    assert result['approach_executed'] is approach.get('sent', False)
    log = (run / 'launch.log').read_text()
    if not result['commands']:
        assert not any(x in log for x in ('Received new action goal','Executing trajectory'))
    cleanup = read(run / 'cleanup.json')
    assert cleanup['residual_owned_group'] is False
    assert cleanup['gazebo_stop_service']['acknowledged'] and cleanup['gazebo_stop_service']['clean_exit_observed']
    archived = read(survey)['pipeline_result']['start_scene_admission']
    bound = {}
    for i, summary in enumerate(result['rows'],1):
        paths = {key: run / f'{key}-{i}.json' for key in ('admission','goal','reply')}
        admit = replay_readback(read(paths['admission']))
        binding = run/'side_world_binding.json'
        comparison = archived
        if binding.exists():
            camera = read(binding)
            assert camera['source_sha256'] == archived['world_sha256']
            assert camera['derived_sha256'] == digest(run/'side_metric_world.sdf')
            assert camera['collision_geometry_unchanged'] and not camera['used_for_control']
            top = run/'near_top_binding.json'
            if top.exists():
                second = read(top)
                assert second['source_sha256'] == camera['derived_sha256']
                assert second['derived_sha256'] == digest(run/'dual_camera_world.sdf')
                assert second['collision_geometry_unchanged'] and not second['used_for_control']
                camera = second
            assert camera['derived_sha256'] == admit['world_sha256']
            assert admit['expected_geometry'] == archived['expected_geometry']
            comparison = dict(archived,world_sha256=camera['derived_sha256'])
        assert not paired_admission_errors(comparison,admit)
        goal, reply = read(paths['goal']), read(paths['reply'])
        assert goal['planning_options']['plan_only'] is True and goal['planning_options']['replan'] is False
        scene = goal['planning_options']['planning_scene_diff']
        obj, = scene['world']['collision_objects']
        assert scene['is_diff'] and obj['header']['frame_id'] == 'panda_link0' and obj['id'] == 'target_cube'
        start = goal['request']['start_state']['joint_state']
        assert start['name'] == admit['joint_state']['names'] and start['position'] == admit['joint_state']['positions']
        expected = plan['goals'][i-1]
        constraints = goal['request']['goal_constraints'][0]['joint_constraints']
        assert [x['joint_name'] for x in constraints] == list(ARM)
        assert [x['position'] for x in constraints] == expected['joints']
        assert summary['aliases'] == expected['aliases'] and 0 <= summary['joint_drift_rad'] <= .005
        value = MoveGroup.Result()
        set_message_fields(value, octets(reply['result']))
        index = dict(zip(start['name'],start['position']))
        regraded = validated_path(SimpleNamespace(status=reply['status'], result=value),
                                  [index[k] for k in ARM],expected['joints'])
        assert all(summary[key] == value for key,value in regraded.items())
        bound[str(i)] = {key: digest(path) for key,path in paths.items()}
    assert result['passed'] == sum(r['plan_passed'] for r in result['rows'])
    if result['commands']:
        assert plan['execute_pregrasp_sim'] and len(result['rows']) == 1 and len(plan['goals']) == 1
        cmd = ExecuteTrajectory.Goal()
        set_message_fields(cmd, read(run / 'execution_request.json'))
        retimed = RetimeArmTrajectory.Response()
        set_message_fields(retimed, octets(read(run / 'retime.json')))
        expected_timing = RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='READY_WORLD')
        assert not response_timing_errors(expected_timing,retimed)
        assert cmd.controller_names == ['panda_arm_controller'] and cmd.trajectory == retimed.trajectory
        assert executed['trajectory_sha256'] == trajectory_digest(cmd.trajectory)
        assert executed['clearance_m'] == retimed.minimum_world_clearance_m >= .005
        assert log.count('owned_execute_trajectory_v1 ready') == 1
        assert log.count('[panda_arm_controller]: Received new action goal') == (
            1 + result['approach_executed'] + backoff.get('sent',False))
        assert '[panda_hand_controller]: Received new action goal' not in log
        target = plan['goals'][0]['joints']
        if executed['reached']:
            assert executed['accepted'] and (executed['status'],executed['moveit_code']) == (4,1)
            end = executed['final']['positions']
            assert executed['maximum_target_error_rad'] == max(abs(end[k]-q) for k,q in zip(ARM,target)) <= .005
        bound['execution'] = {name: digest(run / name) for name in ('execution_request.json','retime.json')}
    if (run / 'approach_plan_reply.json').exists():
        raw, reply = (read(run / name) for name in ('approach_plan_request.json','approach_plan_reply.json'))
        assert raw['avoid_collisions'] and raw['max_step'] == .001
        assert raw['header']['frame_id'] == 'panda_link0' and raw['link_name'] == 'panda_hand'
        bound['approach_plan'] = {name: digest(run / name) for name in (
            'approach_plan_request.json','approach_plan_reply.json')}
        if result['approach_executed']:
            assert reply['error_code']['val'] == 1 and reply['fraction'] == 1.
            cmd = ExecuteTrajectory.Goal()
            retimed = RetimeArmTrajectory.Response()
            set_message_fields(cmd, read(run / 'approach_execution_request.json'))
            set_message_fields(retimed, octets(read(run / 'approach_retime.json')))
            assert not response_timing_errors(
                RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='READY_WORLD'),retimed)
            assert cmd.controller_names == ['panda_arm_controller'] and cmd.trajectory == retimed.trajectory
            assert approach['trajectory_sha256'] == trajectory_digest(cmd.trajectory)
            assert approach['clearance_m'] == retimed.minimum_world_clearance_m >= .005
            if approach['reached']:
                assert (approach['status'],approach['moveit_code']) == (4,1)
                assert approach['maximum_target_error_rad'] <= .005
            path = run / 'approach_fk_retimed.json'
            if path.exists():
                fk = read(path)
                assert fk['trajectory_sha256'] == approach['trajectory_sha256']
                assert len(fk['samples']) == len(cmd.trajectory.joint_trajectory.points)
                assert all(0. <= x['position_error_m'] <= .001 and 0. <= x['rotation_error_rad'] <= .01
                           for x in fk['samples'])
                assert all(a['progress']-b['progress'] <= .002 for a,b in zip(fk['samples'],fk['samples'][1:]))
                bound['approach_fk_sha256'] = digest(path)
            if 'gazebo_after' in approach:
                a,b = (approach[k] for k in ('gazebo_before','gazebo_after'))
                assert a['received_monotonic_s'] < b['received_monotonic_s']
                assert approach['gazebo_translation_m'] == dist(
                    *[[x['pose']['position'][k] for k in 'xyz'] for x in (a,b)])
                assert approach['gazebo_rotation_rad'] == rotation_distance(a['pose'],b['pose'])
            window_path = run / 'rgbd_post_approach.json'
            if window_path.exists():
                from approach_rgbd_observation import evaluate
                window = read(window_path)
                reference = read(run/'rgbd_reference.json')
                assert window['reference'] == reference
                planned = read(run/'goal-1.json')['planning_options']['planning_scene_diff']['world']['collision_objects'][0]
                assert reference['position_m'] == [planned['pose']['position'][k] for k in 'xyz']
                persisted = evaluate(reference,window['samples'],window['settled_ros_ns'])
                assert all(window[k] == value for k,value in persisted.items())
                assert not window['used_for_control']
                bound['rgbd_observation'] = {name: digest(run / name) for name in (
                    'rgbd_reference.json','rgbd_post_approach.json')}
            bound['approach_execution'] = {name: digest(run / name) for name in (
                'approach_execution_request.json','approach_retime.json')}
    if backoff:
        assert plan['backoff_sim'] and approach['reached'] and backoff['closure_authorized'] is False
        proposal = read(run/'backoff_input.json')['joint_trajectory']
        original = read(run/'approach_execution_request.json')['trajectory']['joint_trajectory']
        assert proposal['joint_names'] == original['joint_names']
        assert [x['positions'] for x in proposal['points']] == [x['positions'] for x in reversed(original['points'])]
        assert read(run/'backoff_uncertainty.json')['id'] == 'rgbd_backoff_uncertain_box'
        names = ['backoff_input.json','backoff_uncertainty.json','backoff_retime.json']
        if backoff['sent']:
            cmd = ExecuteTrajectory.Goal()
            retimed = RetimeArmTrajectory.Response()
            set_message_fields(cmd, read(run/'backoff_execution_request.json'))
            set_message_fields(retimed, octets(read(run/'backoff_retime.json')))
            assert not response_timing_errors(
                RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='READY_WORLD'),retimed)
            assert cmd.controller_names == ['panda_arm_controller'] and cmd.trajectory == retimed.trajectory
            assert backoff['trajectory_sha256'] == trajectory_digest(cmd.trajectory)
            assert backoff['clearance_m'] == retimed.minimum_world_clearance_m >= .005
            fk = read(run/'backoff_fk_retimed.json')
            assert fk['trajectory_sha256'] == backoff['trajectory_sha256']
            assert all(0. <= x['position_error_m'] <= .001 and 0. <= x['rotation_error_rad'] <= .01 for x in fk['samples'])
            window = read(run/'rgbd_post_backoff.json')
            from approach_rgbd_observation import evaluate
            assert window == evaluate(window['reference'],window['samples'],window['settled_ros_ns'])
            assert not window['used_for_control'] and backoff['visual_recovered'] == window['compatible']
            names += ['backoff_fk_retimed.json','backoff_execution_request.json','rgbd_post_backoff.json']
        bound['backoff'] = {name:digest(run/name) for name in names if (run/name).exists()}
    return dict(plan={k:v for k,v in plan.items() if k != 'runtime'},result=result,
                trial_hashes=bound, launch_sha256=digest(run/'launch.log'),
                physical_success=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','survey','edge-audit','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    report = inspect(args.run,args.survey,args.edge_audit)
    with args.output.open('x') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print(report['result'])
