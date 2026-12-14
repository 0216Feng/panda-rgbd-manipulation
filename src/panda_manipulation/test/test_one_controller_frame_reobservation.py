"""Exercise the negative-Y 4 ms consumer lead without a controller or ROS graph."""

from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

import test_descent_clock_reobservation as original
from panda_manipulation import outside_scene_handoff as scene
from panda_manipulation.start_scene_admission import NAMES


FIRST = 63_996_000_000
FIRST_CLOCK = 63_997_000_000
FUTURE = 64_004_000_000
FUTURE_CLOCK = 64_000_000_000
FRESH = 64_008_000_000


def prepared(monkeypatch):
    monkeypatch.setattr(original,'STEP','cartesian_place_descent_stage_4_of_6')
    monkeypatch.setattr(original,'FIRST',FIRST)
    monkeypatch.setattr(original,'FIRST_CLOCK',FIRST_CLOCK)
    fix=original.make_handoff(monkeypatch)
    fix.node.enable_held_dispatch=fix.node.fixed_pad_diagnostic=True
    fix.replay.update(enable_held_dispatch=True,fixed_pad_diagnostic=True)
    return fix


def lead(fix,stamp=FUTURE,ros=FUTURE_CLOCK):
    fix.feedback(stamp,ros,.080448850,.0790)
    fix.tick_once()


def replacement(fix,*,stamp=FRESH,now=64_009_000_000,wall=.104,position=0.0):
    fix.feedback(stamp,now,wall,wall-.001,position=position)
    fix.tick_once()


def match(fix,producer='/move_group'):
    watermark=fix.client.watermarks[-1]
    model=dict(full=True,model='panda',static_hash=scene.identity([]),scope=fix.owner,names=NAMES,
               positions=[0.]*9,stamp_ns=0)
    fix.client.futures[-1].reply=NS(scene=model,valid=True,reason='',producer=producer,origin_servers=1,
        standard_servers=1,monitored_topic='/joint_states',requested_stamp_ns=watermark,ros_start_ns=watermark+1,
        ros_end_ns=watermark+2,monitor_before_ns=watermark,monitor_after_ns=watermark+1,synchronized=True,
        wall_s=.001,joint_names=NAMES,monitor_before=[0.]*9,monitor_after=[0.]*9,cache_before=[0.]*9)
    fix.feedback(64_012_000_000,64_013_000_000,.128,.125)
    fix.tick_once()


def test_one_controller_frame_is_discarded_then_one_fresh_scene_read_can_pass(monkeypatch):
    fix=prepared(monkeypatch)
    lead(fix)
    assert fix.event['scene_reads'][0]['status']==scene.LOCAL_CLOCK_DISCARDED
    assert fix.client.removed==fix.client.futures[:1] and not fix.ready and not fix.errors
    fix.client.futures[0].reply=NS(valid=True)
    fix.tick.wall+=.006
    fix.tick_once()
    assert fix.client.watermarks==[FIRST] and not fix.ready
    replacement(fix)
    assert fix.client.watermarks==[FIRST,FRESH] and not fix.ready
    match(fix)
    assert len(fix.ready)==1 and fix.event['commands']==0 and not fix.errors
    assert fix.event['accepted']['stamp_ns']>FUTURE and fix.event['elapsed_s']<.150
    scene.replay_scene(fix.event,fix.replay,strict_clock_followup=True)
    altered=deepcopy(fix.event)
    altered['scene_reads'][0]['discarded_clock']['controller_frame_binding']['period_ns']*=2
    with pytest.raises(ValueError,match='controller'):
        scene.replay_scene(altered,fix.replay,strict_clock_followup=True)
    altered['scene_reads'][0]['discarded_clock']['controller_frame_binding']['period_ns']=4_000_000.0
    with pytest.raises(ValueError,match='controller'):
        scene.replay_scene(altered,fix.replay,strict_clock_followup=True)
    with pytest.raises(ValueError,match='outside qualified held descent'):
        scene.replay_scene(fix.event,dict(fix.replay,enable_held_dispatch=False),strict_clock_followup=True)


@pytest.mark.parametrize('fault',['deadline','same_stamp','owner','scene','position','second_future'])
def test_controller_frame_path_cannot_bypass_original_guards(monkeypatch,fault):
    fix=prepared(monkeypatch)
    lead(fix)
    assert fix.event['scene_reads'][0]['status']==scene.LOCAL_CLOCK_DISCARDED
    if fault=='scene':
        fix.node.held_dispatch_inputs.scene_revision+=1
    if fault=='owner':
        fix.node.payload_contact_session.events[-1]['sequence']+=1
    replacement(fix,stamp=FUTURE if fault=='same_stamp' else FRESH,
                now=FUTURE if fault=='second_future' else 64_009_000_000,
                wall=.151 if fault=='deadline' else .104,position=.006 if fault=='position' else 0.)
    assert fix.event['status']=='REFUSED' and fix.errors and not fix.ready
    assert fix.client.watermarks==[FIRST] and fix.event['commands']==0


@pytest.mark.parametrize('fault',['two_ticks','two_frames','not_guarded','controller_elsewhere'])
def test_only_the_bound_feedback_frame_enables_the_extra_discard(monkeypatch,fault):
    fix=prepared(monkeypatch)
    if fault=='not_guarded':
        fix.node.enable_held_dispatch=False
    if fault=='controller_elsewhere' and hasattr(scene,'_installed_controller_frame_binding'):
        monkeypatch.setattr(scene,'_installed_controller_frame_binding',lambda:None)
    lead(fix,stamp=FUTURE+4_000_000 if fault=='two_frames' else FUTURE-2_000_000 if fault=='two_ticks' else FUTURE)
    assert fix.event['status']=='REFUSED' and fix.errors and not fix.ready
    assert fix.client.watermarks==[FIRST] and fix.event['scene_reads'][0]['status']=='PENDING'


def test_nominal_rate_without_the_exact_installed_binding_is_not_enough(monkeypatch,tmp_path):
    from ament_index_python import packages

    config=tmp_path/'config'
    config.mkdir()
    (config/'gazebo_controllers.yaml').write_text(
        'controller_manager:\n  ros__parameters:\n    update_rate: 250\n',encoding='utf-8')
    monkeypatch.setattr(packages,'get_package_share_directory',lambda _:str(tmp_path))
    assert scene._installed_controller_frame_binding() is None
