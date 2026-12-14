import pytest

import panda_manipulation.held_grip_comparison as pair


def command():
    return ['python','smoke.py','--output-dir','old','--gripper-execution-policy',pair.STOCK,
            '--controlled-target-snapshot-file','unchanged','--controller-clock-profile','fixed',
            '--held-gc-boundary','--timeout-s','240']


def test_effort_member_only_changes_hand_policy_and_output():
    base=command()
    effort=pair.effort_command(base,'new')
    assert [(i,x,y) for i,(x,y) in enumerate(zip(base,effort,strict=True)) if x!=y]==[
        (3,'old','new'),(5,pair.STOCK,pair.EFFORT)]


@pytest.mark.parametrize('flag',['--controlled-target-snapshot-file','--controller-clock-profile','--held-gc-boundary'])
def test_effort_member_rejects_unbound_comparison(flag):
    base=command()
    base.remove(flag)
    with pytest.raises(ValueError,match='paired command'):
        pair.effort_command(base,'new')


def test_audit_preserves_failed_member_and_rejects_different_world(tmp_path,monkeypatch):
    stock,effort=tmp_path/'stock',tmp_path/'effort'
    for directory in (stock,effort):
        directory.mkdir();(directory/'world.sdf').write_bytes(b'world')
    calls=[]
    def member(directory,snapshot_id,clock_sha,policy):
        calls.append((directory,snapshot_id,clock_sha,policy))
        return dict(replay_errors=[],terminal='FAILED' if policy==pair.STOCK else 'SUCCESS')
    monkeypatch.setattr(pair,'read_member',member)
    result=pair.audit_pair(stock,effort,'same-snapshot','same-clock')
    assert result['stock']['terminal']=='FAILED' and result['effort']['terminal']=='SUCCESS'
    assert result['replay_consistent'] and result['formal_slots']==0
    assert calls==[(stock,'same-snapshot','same-clock',pair.STOCK),
                   (effort,'same-snapshot','same-clock',pair.EFFORT)]
    (effort/'world.sdf').write_bytes(b'changed')
    with pytest.raises(ValueError,match='byte-identical'):
        pair.audit_pair(stock,effort,'same-snapshot','same-clock')
