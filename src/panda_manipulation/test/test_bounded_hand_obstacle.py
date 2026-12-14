from copy import deepcopy

import pytest

import run_bounded_hand_obstacle as cli
import run_postplan_hold_obstacle as previous
from panda_manipulation import bounded_obstacle_qualification as bounded, execution_profiles as profiles
from panda_manipulation.rgbd_bridge_partition import POLICY as BRIDGE_POLICY
from test_goal_scene_regression import COMMIT, RUNTIME, collector


def runtime():
    clock = dict(policy=bounded.CLOCK_POLICY, qualification=False, library='/build/libcontroller_manager.so',
                 sha256='1'*64, files={'/build/profile.json':'2'*64, '/build/libcontroller_manager.so':'1'*64})
    hand = dict(model_limits_verified=True, library_paths={'controller':'/lib/controller.so','pid':'/lib/pid.so'},
                files_sha256={'/lib/controller.so':'3'*64, '/lib/pid.so':'4'*64},
                package_versions={'joint_trajectory_controller':'4.39.0', 'control_toolbox':'4.10.0'})
    bridge = dict(policy=BRIDGE_POLICY, source_sha256='5'*64, control=['/clock'], rgbd=['/camera/image_raw'])
    return dict(RUNTIME, **{bounded.RUNTIME_KEY:bounded.runtime_record('/build/profile.json',clock,hand,bridge)})


def test_sealed_plan_does_not_borrow_previous_qualification_or_resume_with_another_clock(tmp_path):
    run_id = '1'*32
    old = previous.plan(COMMIT,'obstacle','qualification',run_id,RUNTIME)
    new = cli.plan(COMMIT,'obstacle','qualification',run_id,runtime())
    p = new['body']['acquisition_plan']
    assert old['body']['acquisition_plan']['body']['tasks']==p['body']['tasks']
    assert old['plan_id']!=new['plan_id']
    with pytest.raises(ValueError):
        bounded.registry.initial_journal(old['body']['acquisition_plan'])
    for source in p['body']['sources']:
        scene = source['scene_id']
        assert collector.planned_source_binding(p,scene,COMMIT)==bounded.registry.source_capture_binding(p,scene)
    store = cli.Session.create(tmp_path/'new',new)
    assert store.summary()['task_unrun']==6 and not store.summary()['centered_qualification_passed']
    with pytest.raises(ValueError):
        previous.Session(store.root)
    changed=deepcopy(new)
    changed['body']['runtime'][bounded.RUNTIME_KEY]['profile_path']='/another/profile.json'
    with pytest.raises(ValueError):
        cli.validate(changed)
    with pytest.raises(SystemExit):
        cli.main(['--resume','--controller-clock-profile','another','--output-dir',str(store.root)])


@pytest.mark.parametrize('backend',('python','native'))
def test_commands_preserve_budget_and_only_enable_registered_transport(backend):
    before=['worker','--grasp-selection-policy','upright_cost_bias_v1',
            '--gripper-execution-policy','shared_hand_execution_v1','--timeout-s','240']
    new=bounded.registry.task_command(before,backend,runtime=runtime())
    assert new[new.index('--timeout-s')+1]=='240'
    assert new[new.index('--gripper-execution-policy')+1]==bounded.HAND_POLICY
    assert new[new.index('--controller-clock-profile')+1]=='/build/profile.json'
    assert '--separate-rgbd-bridge' in new and '--slow-checked-carry' not in new
    assert all((flag in new)==(backend=='python') for flag in bounded.PYTHON_FLAGS)
    assert ('--native-postplan-hold' in new)==(backend=='native')
    assert 'controller-clock-profile' not in before


@pytest.mark.parametrize('backend',('python','native'))
def test_requires_both_actual_maps_and_exact_bridge_routes(backend):
    import json
    frozen=runtime()[bounded.RUNTIME_KEY]
    config=dict(gripper_execution_policy=bounded.HAND_POLICY,controller_clock_diagnostic=frozen['clock'],
                rgbd_bridge_partition=frozen['bridge'],bounded_hand_installed_inputs=frozen['hand'])
    task=dict(gripper_execution_policy=bounded.HAND_POLICY)
    if backend=='python':
        config.update(bounded.PYTHON_CONFIG)
        task.update(bounded.PYTHON_CONFIG,hand_effort_runtime=dict(input_identity=frozen['hand']))
    libraries={role:dict(device=1,inode=2,path=path,sha256=frozen['hand']['files_sha256'][path])
               for role,path in frozen['hand']['library_paths'].items()}
    maps=dict(controller_clock=dict(mapped_paths=[frozen['clock']['library']],sha256='1'*64,device=1,inode=2),
              bounded_hand=libraries)
    result=dict(selected_sensor_runtime=dict(observed_sdk=dict(diagnostic_maps=maps)),
                observed_rgbd_bridge_partition=dict(gazebo_bridge=['/clock'],gazebo_rgbd_bridge=['/camera/image_raw']))
    lines=['PANDA_GZ_BRIDGE_PARTITION '+json.dumps(frozen['bridge']),
           '[gazebo_bridge]: Creating GZ->ROS Bridge: [/clock (A) -> /clock (B)]',
           '[gazebo_rgbd_bridge]: Creating GZ->ROS Bridge: [/camera/image_raw (A) -> /camera/image_raw (B)]']
    assert not bounded.replay_runtime(backend,config,task,result,lines,frozen)
    task['arm_timing_events']=[dict(fixed_lift_time_law={})]
    assert bounded.replay_runtime(backend,config,task,result,lines,frozen)
    del task['arm_timing_events']
    config['sdk_render_worker_profile']='llvmpipe_workers_8'
    assert bounded.replay_runtime(backend,config,task,result,lines,frozen)
    assert bounded.replay_runtime(backend,config,task,result,lines,frozen,worker_profile='llvmpipe_workers_8')
    sdk=result['selected_sensor_runtime']['observed_sdk']
    sdk['identity']={'pid':123}
    sdk['raster_workers']=dict(profile='llvmpipe_workers_8',sdk_pid=123,read_only=True,
        environment=['LP_NUM_THREADS=8'],threads={str(100+n):f'llvmpipe-{n}' for n in range(8)})
    assert not bounded.replay_runtime(backend,config,task,result,lines,frozen,worker_profile='llvmpipe_workers_8')
    sdk['raster_workers']['sdk_pid']=124
    assert bounded.replay_runtime(backend,config,task,result,lines,frozen,worker_profile='llvmpipe_workers_8')
    del sdk['raster_workers']
    del config['sdk_render_worker_profile']
    config['hand_release_waveform']='quintic_release_v1'
    runtime_key='hand_effort_runtime' if backend=='python' else 'native_bounded_hand_runtime'
    task.setdefault(runtime_key,{})['release_waveform']='quintic_release_v1'
    assert bounded.replay_runtime(backend,config,task,result,lines,frozen)
    assert not bounded.replay_runtime(backend,config,task,result,lines,frozen,release_waveform='quintic_release_v1')
    del task[runtime_key]['release_waveform']
    del config['hand_release_waveform']
    assert bounded.replay_runtime(backend,config,task,result,lines[:-1],frozen)
    assert profiles.readback_errors(config,task,backend,profiles.FULL_RESET,registered_centered=True)
    libraries['pid']['sha256']='6'*64
    assert bounded.replay_runtime(backend,config,task,result,lines,frozen)


def test_original_producer_log_must_agree_with_the_verdict():
    terminal=dict(final_state='SUCCESS',run_uuid='1'*32)
    log=['[gazebo_pick_pipeline]: {"final_state":"WAITING"}',
         '[gazebo_pick_pipeline]: {"final_state":"SUCCESS","run_uuid":"'+terminal['run_uuid']+'"}']
    assert not bounded.replay_terminal('python',terminal,log)
    assert bounded.replay_terminal('python',dict(terminal,run_uuid='2'*32),log)
    assert bounded.replay_terminal('python',terminal,log[:1])


def test_quintic_profile_has_a_new_source_purpose_and_keeps_all_six_slots(tmp_path):
    profile=runtime()
    linear=cli.plan(COMMIT,'obstacle','qualification','e'*32,profile)
    quintic=cli.quintic_plan(COMMIT,'obstacle','qualification','e'*32,profile)
    base=quintic['body']['acquisition_plan']
    assert base['body']['tasks']==linear['body']['acquisition_plan']['body']['tasks']
    assert quintic['plan_id']!=linear['plan_id']
    store=cli.QuinticSession.create(tmp_path/'quintic',quintic)
    assert store.summary()['task_unrun']==6
    assert not store.summary()['centered_qualification_passed']
    with pytest.raises(ValueError):cli.Session(store.root)
    with pytest.raises(ValueError):bounded.quintic_registry.initial_journal(linear['body']['acquisition_plan'])
    scene=base['body']['sources'][0]['scene_id']
    assert collector.planned_source_binding(base,scene,COMMIT)==bounded.quintic_registry.source_capture_binding(base,scene)
    cmd=['worker','--grasp-selection-policy','upright_cost_bias_v1',
         '--gripper-execution-policy','shared_hand_execution_v1','--timeout-s','240']
    for backend in ('native','python'):
        original=bounded.registry.task_command(cmd,backend,runtime=profile)
        selected=bounded.quintic_registry.task_command(cmd,backend,runtime=profile)
        assert selected==original+['--hand-release-waveform','quintic_release_v1']


def test_eight_workers_are_a_different_qualification(tmp_path):
    profile=runtime()
    old=cli.quintic_plan(COMMIT,'obstacle','qualification','e'*32,profile)
    new=cli.eight_worker_plan(COMMIT,'obstacle','qualification','e'*32,profile)
    assert new['plan_id']!=old['plan_id']
    p=new['body']['acquisition_plan']
    s=p['body']['sources'][0]['scene_id']
    assert collector.planned_source_binding(p,s,COMMIT)==bounded.eight_worker_registry.source_capture_binding(p,s)
    store=cli.EightWorkerSession.create(tmp_path/'workers',new)
    assert store.summary()['task_unrun']==6
    with pytest.raises(ValueError):cli.QuinticSession(store.root)
    with pytest.raises(ValueError):bounded.eight_worker_registry.initial_journal(old['body']['acquisition_plan'])
