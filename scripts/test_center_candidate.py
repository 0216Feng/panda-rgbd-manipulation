import sys
from pathlib import Path

from run_explicit_goal_suite import main
from run_center_candidate import SCENE, task_command,retry_summary
from panda_manipulation import regression_scene, execution_profiles


def test_candidate_keeps_registered_command_except_declared_selection(tmp_path):
    base=execution_profiles.command(regression_scene.command('python',SCENE,tmp_path/'ranked',
        tmp_path/'input/snapshot.json',sys.executable),'python',execution_profiles.FULL_RESET)
    cmd=task_command(tmp_path)
    base[base.index('--grasp-selection-policy')+1]='first_complete_suffix_v1'
    assert cmd[:len(base)]==base
    assert cmd[cmd.index('--placement-goal-xy')+1:cmd.index('--placement-goal-xy')+3]==['0.5','-0.3']
    assert cmd.count('--enable-scene-ranked-pregrasp')==cmd.count('--enable-flat-transfer-spline-projection')==1
    assert not any('bridge' in arg or 'ik-prior' in arg for arg in cmd)
    assert '--enable-projection-replan' not in cmd
    assert task_command(tmp_path,projection_replan=True)==cmd+['--enable-projection-replan']
    assert task_command(tmp_path,acceleration_repair=True)==cmd+['--enable-acceleration-repair']
    assert task_command(tmp_path,first_pass=True)==cmd+['--enable-first-pass-reference']
    import pytest
    with pytest.raises(ValueError):task_command(tmp_path,first_pass=True,acceleration_repair=True)


def test_plan_only_never_starts_world(capsys):
    dest=Path('artifacts/runs/test_center_candidate_preview')
    assert main(['center-candidate','--output-dir',str(dest)])==0
    assert '"formal_qualification_awarded":false' in capsys.readouterr().out
    assert not dest.exists()


def test_matched_peer_is_explicit_and_does_not_dispatch_in_preview(capsys):
    import json
    import pytest
    dest=Path('artifacts/runs/test_matched_native_preview')
    base=['obstacle-candidate','--scene','obstacle.positive_y_barrier.01','--output-dir',str(dest),'--matched-native-peer']
    with pytest.raises(SystemExit):main(base)
    assert main(base+['--select-reference'])==0
    report=json.loads(capsys.readouterr().out)
    assert report['matched_native_peer'] and not report['formal_qualification_awarded'] and not dest.exists()


def test_first_pass_success_or_stop_is_not_evidence_of_a_successful_retry():
    task=dict(final_state='SUCCESS',enable_projection_replan=True,arm_timing_events=[])
    assert not retry_summary(task)['admitted']
    task.update(final_state='FAILED',arm_timing_events=[dict(projection_refused_reference={},
        projection_replan_rejection='owner changed')])
    result=retry_summary(task)
    assert not result['admitted'] and not result['alternative_sent']
    assert result['refusals']==1 and result['rejections']==['owner changed']


def test_positive_y_preview_changes_scene_without_changing_the_goal(capsys):
    import json
    scene_id='obstacle.positive_y_barrier.01'
    assert main(['obstacle-candidate','--scene',scene_id,'--projection-replan','--output-dir',
                 'artifacts/runs/test_positive_y_preview'])==0
    preview=json.loads(capsys.readouterr().out)
    assert preview['candidate']=='obstacle_ranked_projection_replan_v1'
    cmd=preview['command']
    assert cmd[cmd.index('--regression-scene')+1]==scene_id
    assert cmd[cmd.index('--placement-goal-xy')+1:cmd.index('--placement-goal-xy')+3]==['0.5','-0.3']
