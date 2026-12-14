from copy import deepcopy

import pytest

from capture_controlled_rgbd_snapshot import planned_source_binding
from panda_manipulation import bounded_obstacle_qualification as bounded
from panda_manipulation import regression_scene,execution_profiles
from panda_manipulation.finger_contact_geometry import FLAT,STOCK,fixed_pad_scope,pad_source_binding


SOURCE='b'*40
RUN='1'*32
R=bounded.pad_qualification_registry


@pytest.mark.parametrize(('family','n'), [('obstacle',6),('fixed',2),('random',6)])
def test_registry_freezes_a_distinct_source_for_every_declared_pair(family,n):
    frozen=R.plan(SOURCE,family,'qualification',RUN)
    b=frozen['body']
    assert len(b['tasks'])==n and len(b['sources'])==n//2
    assert b['stock_workcell']['finger_contact_profile']==FLAT
    stock=(bounded.eight_worker_registry if family=='obstacle' else bounded.eight_worker_nominal_registry)
    old=stock.plan(SOURCE,family,'qualification',RUN)
    assert old['plan_id']!=frozen['plan_id']
    for row in b['sources']:
        scene=row['scene_id']
        snap=planned_source_binding(frozen,scene,SOURCE)
        assert snap['policy']==R.POLICY and snap['candidate']=='outside_stock_pivot40_v1'
        args=dict(scene=scene,guarded=True,lift_time='off',hand=bounded.HAND_POLICY,release=bounded.QUINTIC_RELEASE)
        assert fixed_pad_scope(True,FLAT,**args,binding=snap)==FLAT
        assert fixed_pad_scope(False,STOCK,**args,binding=snap)==STOCK
        for wrong in (planned_source_binding(old,scene,SOURCE),dict(snap,mode='cohort'),dict(snap,scene_id='unknown')):
            with pytest.raises(ValueError):fixed_pad_scope(True,FLAT,**args,binding=wrong)
        with pytest.raises(ValueError,match='RGB-D source'):
            pad_source_binding({'body':{'acquisition_binding':snap,'source_commit':'c'*40}})
    with pytest.raises(ValueError):R.initial_journal(old)
    with pytest.raises(ValueError):R.plan(SOURCE,family,'cohort',RUN)


@pytest.mark.parametrize('backend', ['native','python'])
def test_only_pad_backend_commands_get_the_new_geometry_for_qualification(backend):
    p=R.plan(SOURCE,'obstacle','qualification',RUN)
    scene=p['body']['sources'][0]['scene_id']
    cmd=regression_scene.command(backend,scene,'/tmp/out','/tmp/snapshot.json','python3')
    cmd=execution_profiles.command(cmd,backend,execution_profiles.FULL_RESET)
    runtime={bounded.RUNTIME_KEY:{'profile_path':'/tmp/clock.json'},bounded.PAD_MODEL_KEY:'d'*64}
    old=bounded.eight_worker_registry.task_command(deepcopy(cmd),backend,runtime=runtime)
    new=R.task_command(deepcopy(cmd),backend,runtime=runtime)
    assert new[:len(old)]==old and len(new)==len(old)+3
    expected=['--peer-flat-pad-urdf-sha256','d'*64] if backend=='native' else ['--finger-contact-profile',FLAT]
    assert new[-3:]==expected+['--fixed-pad-diagnostic']
    with pytest.raises(ValueError,match='frozen installed model'):
        R.task_command(cmd,backend,runtime={bounded.RUNTIME_KEY:{'profile_path':'/tmp/clock.json'}})
