"""Simulation intervention contracts/commands, never measured recovery evidence."""
import ast
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import pytest
from panda_manipulation import calibration_refresh_stress as stress,native_refresh_stress_diagnostic as protocol
from panda_manipulation import physical_disturbance_injector as injector,resumable_experiment as flow
from test_native_refresh_diagnostic import COMMIT,RUNTIME,source_grade as natural_source_grade
ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT/'scripts'))
import run_native_refresh_stress_diagnostic as cli
import run_native_refresh_diagnostic as natural
import capture_controlled_rgbd_snapshot as capture


def trigger():return dict(step='native_calibration_suffix',mode='observing',refresh_policy=stress.REFRESH,
    phase='ATTACHED_LIFT',model_applied=False,transaction=1,started_monotonic_s=10.,stamp_ns=1000000000)


@pytest.mark.parametrize('profile',stress.PROFILES)
def test_real_bounded_pulse_engine_only_accepts_first_unapplied_fresh_checkpoint(profile):
    pulse=stress.Pulse(profile);assert pulse.arm(trigger(),10.01,1010000000)
    assert pulse.tick(10.02,1020000000)=='APPLY'
    assert pulse.tick(10.08,1080000000)=='CLEAR'
    assert pulse.latest['controlled_intervention'] is True and pulse.latest['physical_motion_proven'] is False
    assert not pulse.arm(trigger(),10.09,1090000000)


@pytest.mark.parametrize('fault',('stale','future','second','applied','wrong_policy','wrong_phase','bad_stamp'))
def test_invalid_checkpoint_never_arms(fault):
    value=trigger()
    if fault=='stale':value['started_monotonic_s']=9.
    elif fault=='future':value['stamp_ns']=2000000000
    elif fault=='second':value['transaction']=2
    elif fault=='applied':value['model_applied']=True
    elif fault=='wrong_policy':value['refresh_policy']='none'
    elif fault=='wrong_phase':value['phase']='RELEASED'
    else:value['stamp_ns']=True
    assert not stress.Pulse(stress.PROFILES[0]).arm(value,10.01,1010000000)


@pytest.mark.parametrize('case',('paused','reordered','shutdown'))
def test_wall_lease_clock_rollback_and_shutdown_clear_persistent_torque(case):
    pulse=stress.Pulse(stress.PROFILES[0]);pulse.arm(trigger(),10.01,1010000000);pulse.tick(10.02,1020000000)
    action=(pulse.tick(10.3,1020000000) if case=='paused' else pulse.tick(10.03,1000000000)
            if case=='reordered' else pulse.shutdown(10.03,1030000000))
    assert action=='CLEAR' and pulse.state=='CLEARED'


def lifecycle():
    profile=stress.PROFILES[0];pulse=stress.Pulse(profile);pulse.arm(trigger(),10.01,1010000000)
    events=[dict(deepcopy(pulse.latest),commanded_torque_world_nm=None,commanded_force_world_n=None,commanded_force_frame=None)]
    pulse.tick(10.02,1020000000);events.append(dict(deepcopy(pulse.latest),commanded_torque_world_nm=stress.spec(profile)['torque_nm'],
        commanded_force_world_n=[0.,0.,0.],commanded_force_frame='world'))
    pulse.tick(10.08,1080000000);events.append(dict(deepcopy(pulse.latest),commanded_torque_world_nm=stress.spec(profile)['torque_nm'],
        commanded_force_world_n=[0.,0.,0.],commanded_force_frame='world'))
    return events


@pytest.mark.parametrize('fault',('none','torque','target','trigger','uncleared','duration','provenance','frame','actual_checkpoint'))
def test_independent_command_lifecycle_cannot_claim_motion_or_hide_wrong_intervention(fault):
    events=lifecycle();task={'calibration_stress_checkpoints':[trigger()]}
    if fault=='torque':events[1]['commanded_torque_world_nm'][1]=.1
    elif fault=='target':events[1]['spec']['target']='panda'
    elif fault=='trigger':events[0]['trigger']['transaction']=2
    elif fault=='uncleared':events.pop()
    elif fault=='duration':events[-1]['reason']='force_wall_deadline'
    elif fault=='provenance':events[1]['unmodified_operation']=True
    elif fault=='frame':events[1]['commanded_force_frame']='panda_hand'
    elif fault=='actual_checkpoint':task['calibration_stress_checkpoints']=[]
    value=stress.report(['[native_refresh_stress_injector] '+json.dumps(e) for e in events],task,stress.PROFILES[0])
    assert value['command_lifecycle_verified'] is (fault=='none')
    assert value['physical_refresh_proven'] is value['qualification_input_allowed'] is False


def test_actual_wrench_message_contains_declared_torque_and_only_target_cube():
    tree=ast.parse(Path(injector.__file__).read_text());method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='apply_wrench')
    class Entity:
        MODEL=2
        def __init__(self,**kw):self.__dict__.update(kw)
    def message():return NS(header=NS(),wrench=NS(force=NS(),torque=NS()))
    namespace=dict(Entity=Entity,EntityWrench=message)
    exec(compile(ast.Module(body=[method],type_ignores=[]),'injector','exec'),namespace)
    sent=[];node=NS(force_frame='world',force_projection=None,force=(0.,0.,0.),torque=(0.,.005,0.),
        target_model_name='target_cube',calibration_stress_profile=stress.PROFILES[0],wrench_publisher=NS(publish=sent.append))
    namespace['apply_wrench'](node,NS(to_msg=lambda:NS()))
    assert len(sent)==1 and sent[0].entity.name=='target_cube' and sent[0].header.frame_id=='world'
    assert sent[0].wrench.torque.y==.005 and sent[0].wrench.force.y==0.


def test_intervention_matrix_is_fixed_isolated_and_source_corpus_is_not_relabelled(tmp_path):
    frozen=protocol.plan(COMMIT,'1'*32)
    assert [r['stress_profile'] for r in frozen['body']['tasks']]==list(stress.PROFILES)
    store=cli.Session.create(tmp_path/'stress',cli.plan(COMMIT,'1'*32,RUNTIME));store.begin_segment(RUNTIME)
    for row in store.rows['sources']:
        output=store.begin('sources',row['scene_id']);output.mkdir(parents=True);flow.atomic(output/'fixture.json',dict(unit_fixture=True))
        value=natural_source_grade(NS(base=store.base['body']['parent_diagnostic_plan']),row)
        value['input_binding']['acquisition_binding']=protocol.source_capture_binding(store.base,row['scene_id'])
        store.terminal('RECORDED',verdict=value,return_code=0)
    journal=store.project();before=deepcopy(journal);corpus=protocol.make_corpus(store.base,journal,RUNTIME)
    assert journal==before and all(v['acquisition_binding']['controlled_intervention'] for v in corpus['body']['inputs'])
    assert capture.planned_source_binding(store.base,store.rows['sources'][0]['scene_id'],COMMIT)['unmodified_operation'] is False
    with pytest.raises(ValueError):natural.Session(store.root)
