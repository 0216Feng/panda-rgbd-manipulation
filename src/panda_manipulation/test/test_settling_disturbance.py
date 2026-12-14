from copy import deepcopy
import json
from math import nan
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.settling_disturbance import (
    PROFILE,HAND_PROFILE,SPEC,LIMITS,Pulse,fresh_trigger,require_profile,report,report_errors,launch_fixture,
    hand_force_projection,spec)
from panda_manipulation.payload_settling_reset import POLICY,ResetSettlingWindow
from test_payload_settling import row


def marker(wall=10.,stamp=1000000000):
    return dict(step='payload_settling',mode='observing',settling_policy=POLICY,
        transaction=1,started_monotonic_s=wall,stamp_ns=stamp)


def test_pulse_applies_once_and_clears_at_declared_simulated_duration():
    pulse=Pulse(PROFILE);original=marker();assert pulse.arm(original,10.,1000000000)
    assert not pulse.arm(original,10.,1000000000)
    assert pulse.tick(10.24,1240000000) is None
    assert pulse.tick(10.25,1250000000)=='APPLY'
    assert pulse.tick(10.29,1290000000) is None
    assert pulse.tick(10.30,1300000000)=='CLEAR'
    assert pulse.latest['reason']=='duration' and pulse.tick(10.4,1400000000) is None
    assert original==marker() and pulse.latest['measurement_modified'] is False
    assert LIMITS['maximum_trigger_age_s']+LIMITS['maximum_apply_wall_delay_s']+LIMITS['maximum_force_wall_s']<1.


@pytest.mark.parametrize('fault',['stale_wall','future_wall','stale_sim','future_sim','bool_transaction',
    'transaction','policy','mode','nan','bool_stamp'])
def test_old_or_relabelled_start_marker_cannot_arm_the_fixture(fault):
    value=marker();wall=10.;stamp=1000000000
    if fault=='stale_wall':wall=10.151
    elif fault=='future_wall':wall=9.99
    elif fault=='stale_sim':stamp=1151000000
    elif fault=='future_sim':stamp=984000000
    elif fault=='bool_transaction':value['transaction']=True
    elif fault=='transaction':value['transaction']=2
    elif fault=='policy':value['settling_policy']='shared_payload_settling_v1'
    elif fault=='mode':value['mode']='executing'
    elif fault=='nan':value['started_monotonic_s']=nan
    else:value['stamp_ns']=True
    assert not fresh_trigger(value,wall,stamp) and not Pulse(PROFILE).arm(value,wall,stamp)


@pytest.mark.parametrize('fault',['pause','zero','reordered','shutdown'])
def test_applied_force_is_cleared_even_without_simulation_time_progress(fault):
    pulse=Pulse(PROFILE);pulse.arm(marker(),10.,1000000000);pulse.tick(10.25,1250000000)
    if fault=='pause':action=pulse.tick(10.46,1250000000)
    elif fault=='zero':action=pulse.tick(10.26,0)
    elif fault=='reordered':action=pulse.tick(10.26,1200000000)
    else:action=pulse.shutdown(10.26,1250000000)
    assert action=='CLEAR' and pulse.state=='CLEARED' and pulse.latest['reason']!='duration'


def test_force_is_not_applied_after_a_delayed_or_paused_trigger():
    pulse=Pulse(PROFILE);pulse.arm(marker(),10.,1000000000)
    assert pulse.tick(10.51,1000000000)=='ABORT'
    assert pulse.state=='ABORTED' and pulse.applied_wall is None
    assert pulse.tick(11.,2000000000) is None


@pytest.mark.parametrize('policy,conflict', [('none',False),('shared_payload_settling_v1',False),(POLICY,True)])
def test_profile_cannot_be_mixed_with_other_faults_or_legacy_observers(policy,conflict):
    with pytest.raises(ValueError):require_profile(PROFILE,policy,conflict)
    require_profile('none',policy,conflict)


def evidence():
    pulse=Pulse(PROFILE);pulse.arm(marker(0.,1000000000),0.,1000000000)
    events=[deepcopy(pulse.latest)]
    pulse.tick(.25,1250000000);events.append(deepcopy(pulse.latest))
    pulse.tick(.30,1300000000);events.append(deepcopy(pulse.latest))
    window=ResetSettlingWindow(0.)
    for i in range(21):
        sample,feedback,at=row(i*.05)
        if i==5:feedback['velocities'][7]=.003
        window.add(sample,feedback,at)
    task=dict(final_state='SUCCESS',payload_settling_policy=POLICY,payload_settling_events=[window.event()])
    lines=['[settling_disturbance_injector] '+json.dumps(e) for e in events]
    return events,task,lines


def test_command_lifecycle_and_actual_reset_are_separate_evidence():
    events,task,lines=evidence()
    value=report(lines,task,PROFILE)
    assert value['injection_verified'] and value['reset_then_admitted'] and not report_errors(value)
    assert value['causal_improvement_proven'] is False
    window=ResetSettlingWindow(0.)
    for i in range(21):window.add(*row(i*.05))
    task['payload_settling_events']=[window.event()]
    value=report(lines,task,PROFILE)
    assert value['injection_verified'] and not value['reset_then_admitted'] and report_errors(value)


@pytest.mark.parametrize('fault',['missing_clear','force','flags','reason','late','trigger','window','promote'])
def test_report_refuses_missing_or_relabelled_physical_fault_provenance(fault):
    events,task,_=evidence()
    if fault=='missing_clear':events.pop()
    elif fault=='force':events[1]['spec']['force_n'][0]=1.
    elif fault=='flags':events[1]['measurement_modified']=True
    elif fault=='reason':events[-1]['reason']='shutdown'
    elif fault=='late':events[1]['monotonic_s']=.6
    elif fault=='trigger':events[1]['trigger']['transaction']=2
    elif fault=='window':task['payload_settling_events'][0]['started_monotonic_s']=.01
    else:task['payload_settling_events'][0]['observations'][5]['ready']=True
    lines=['[settling_disturbance_injector] '+json.dumps(e) for e in events]
    assert report_errors(report(lines,task,PROFILE))


def test_launch_fixture_is_default_off_and_requires_isolated_v2():
    from launch import LaunchContext
    context=LaunchContext();assert launch_fixture(context)==[]
    context.launch_configurations.update(settling_disturbance_profile=PROFILE,payload_settling_policy=POLICY)
    assert len(launch_fixture(context))==1
    context.launch_configurations['recovery_probe_disturbance']='true'
    with pytest.raises(ValueError):launch_fixture(context)


@pytest.mark.parametrize('yaw,expected',[(0.,[0.,-.25,0.]),(90.,[.25,0.,0.])])
def test_hand_projection_keeps_magnitude_and_normalizes_closing_direction(yaw,expected):
    from math import radians,pi
    from panda_manipulation.geometry import quaternion_from_euler
    q=quaternion_from_euler(pi,0.,radians(yaw)).as_dict()
    value=hand_force_projection(HAND_PROFILE,'world','panda_hand',q,1230000000,1250000000)
    assert value['force_world_n']==pytest.approx(expected,abs=1e-14)
    assert sum(v*v for v in value['force_world_n'])==pytest.approx(.25**2)
    assert value['force_in_hand_n']==[0.,.25,0.] and value['translation_applied'] is False
    assert spec(PROFILE)==SPEC and 'force_frame' not in spec(PROFILE)


@pytest.mark.parametrize('fault',['stale','future','zero','frame','child','nan','nonunit'])
def test_hand_projection_refuses_stale_missing_or_wrong_tf(fault):
    parent,child,stamp,q='world','panda_hand',1250000000,dict(x=1.,y=0.,z=0.,w=0.)
    if fault=='stale':stamp=1000000000
    elif fault=='future':stamp=1270000000
    elif fault=='zero':stamp=0
    elif fault=='frame':parent='panda_link0'
    elif fault=='child':child='panda_link8'
    elif fault=='nan':q['x']=nan
    else:q['x']=.9
    with pytest.raises(ValueError):hand_force_projection(HAND_PROFILE,parent,child,q,stamp,1250000000)


def hand_evidence():
    pulse=Pulse(HAND_PROFILE);pulse.arm(marker(0.,1000000000),0.,1000000000)
    events=[deepcopy(pulse.latest)];events[0].update(force_projection=None,commanded_force_world_n=None,commanded_force_frame=None)
    pulse.tick(.25,1250000000);events.append(deepcopy(pulse.latest))
    pulse.tick(.3,1300000000);events.append(deepcopy(pulse.latest))
    projected=hand_force_projection(HAND_PROFILE,'world','panda_hand',dict(x=1.,y=0.,z=0.,w=0.),1240000000,1250000000)
    for e in events[1:]:e.update(force_projection=deepcopy(projected),commanded_force_world_n=projected['force_world_n'][:],commanded_force_frame='world')
    _,task,_=evidence()
    return events,task


@pytest.mark.parametrize('fault',[None,'command','rotation','stamp','clear_projection'])
def test_hand_report_binds_actual_command_to_raw_tf_without_relabeling_world_profile(fault):
    events,task=hand_evidence()
    if fault=='command':events[1]['commanded_force_world_n'][0]=.25
    elif fault=='rotation':events[1]['force_projection']['rotation']['x']=.8
    elif fault=='stamp':events[1]['force_projection']['transform_stamp_ns']=1000000000
    elif fault=='clear_projection':events[2]['force_projection']=None
    lines=['[settling_disturbance_injector] '+json.dumps(e) for e in events]
    assert bool(report_errors(report(lines,task,HAND_PROFILE))) is (fault is not None)


def test_native_command_requires_guarded_mode_and_forwards_exact_profile(tmp_path):
    import sys
    from pathlib import Path
    sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
    import run_mtc_gazebo_smoke as native
    with pytest.raises(ValueError):native.launch_command(tmp_path,settling_disturbance_profile=PROFILE)
    command=native.launch_command(tmp_path,native_services=True,owned_execute_trajectory=True,
        native_payload_calibration_policy='native_measured_attachment_pose_suffix_v2',
        physical_trace_path=str(tmp_path/'trace.json'),payload_settling_policy=POLICY,
        settling_disturbance_profile=PROFILE)
    assert command.count('settling_disturbance_profile:='+PROFILE)==1
    assert command.count('payload_settling_policy:='+POLICY)==1


@pytest.mark.parametrize('backend',['python','native'])
def test_collectors_reject_unguarded_fault_before_launch(monkeypatch,tmp_path,backend):
    import sys
    import subprocess
    from pathlib import Path
    sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
    monkeypatch.setattr(subprocess,'Popen',lambda *args,**kwargs:pytest.fail('unguarded fault launched a process'))
    arguments=['--output-dir',str(tmp_path/'capture'),'--payload-settling-policy',POLICY,
        '--settling-disturbance-profile',PROFILE]
    with pytest.raises(SystemExit) as error:
        if backend=='native':
            import run_mtc_gazebo_smoke as native
            native.main(arguments)
        else:
            import run_shared_hand_python_smoke as python
            monkeypatch.setattr(sys,'argv',['smoke']+arguments);python.main()
    assert error.value.code==2 and not (tmp_path/'capture').exists()


@pytest.mark.parametrize('profile,mode',[(p,m) for p in (PROFILE,HAND_PROFILE) for m in ('duration','pause','shutdown')]
    +[(HAND_PROFILE,'tf_missing'),(HAND_PROFILE,'tf_stale')])
def test_actual_injector_adapter_sends_only_the_bounded_wrench_and_clear(monkeypatch,mode,profile):
    import rclpy
    from builtin_interfaces.msg import Time
    from std_msgs.msg import String
    from panda_manipulation import physical_disturbance_injector as module
    wall=[10.];stamp=[1000000000];applied=[];cleared=[];events=[]
    monkeypatch.setattr(module.time,'monotonic',lambda:wall[0])
    class Now:
        @property
        def nanoseconds(self):return stamp[0]
        def to_msg(self):return Time(sec=stamp[0]//1000000000,nanosec=stamp[0]%1000000000)
    def inspect(node):
        node.get_clock=lambda:NS(now=Now)
        node.wrench_publisher=NS(publish=applied.append)
        node.clear_publisher=NS(publish=cleared.append)
        node.event_publisher=NS(publish=lambda msg:events.append(json.loads(msg.data)))
        if profile==HAND_PROFILE:
            from geometry_msgs.msg import TransformStamped
            transform=TransformStamped();transform.header.frame_id='world';transform.child_frame_id='panda_hand'
            transform.header.stamp=Time(sec=1,nanosec=250000000)
            transform.transform.rotation.x=1.;transform.transform.rotation.w=0.
            def lookup(*args):
                if mode=='tf_missing':raise RuntimeError('missing transform')
                if mode=='tf_stale':transform.header.stamp=Time(sec=1,nanosec=0)
                return transform
            node.tf_buffer=NS(lookup_transform=lookup)
        node.on_demo_state(String(data=json.dumps(marker())))
        wall[0]=10.25;stamp[0]=1250000000;node.update()
        if mode!='shutdown':
            wall[0]=10.30 if mode=='duration' else 10.46
            stamp[0]=1300000000 if mode=='duration' else 1250000000
            node.update()
    monkeypatch.setattr(rclpy,'spin',inspect)
    force=spec(profile)['force_n']
    module.main(args=['--ros-args','-p','use_sim_time:=true','-p','trigger_step:=payload_settling',
        '-p','settling_disturbance_profile:='+profile,'-p','trigger_delay_s:=0.25',
        '-p','duration_s:=0.05','-p','force_x_n:='+str(force[0]),'-p','force_y_n:='+str(force[1]),'-p','force_z_n:='+str(force[2]),
        '-p','force_frame:='+spec(profile).get('force_frame','world')])
    if mode.startswith('tf_'):
        assert not applied and not cleared and [e['state'] for e in events]==['ARMED','ABORTED']
        assert events[-1]['reason'].startswith('hand_projection: ')
        return
    assert len(applied)==len(cleared)==1 and applied[0].entity.name==cleared[0].name=='target_cube'
    actual=[getattr(applied[0].wrench.force,k) for k in ('x','y','z')]
    assert actual==pytest.approx([.25,0.,0.] if profile==PROFILE else [0.,-.25,0.],abs=1e-14)
    if profile==HAND_PROFILE:assert applied[0].header.frame_id=='world'
    assert [e['state'] for e in events]==['ARMED','APPLIED','CLEARED']
    assert events[-1]['reason']==('duration' if mode=='duration' else 'force_wall_deadline' if mode=='pause' else 'shutdown')
