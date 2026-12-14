import pytest

from panda_manipulation import bounded_obstacle_qualification as bounded,prospective_scene_regression as old_scene
from panda_manipulation.regression_cohorts import matrix
from test_bounded_hand_obstacle import COMMIT,collector,runtime
import run_bounded_hand_obstacle as cli

REF=dict(directory='/qualification',plan_id='a'*64,head_event_id='b'*64)


@pytest.mark.parametrize('family,mode,sources,tasks',[
    ('fixed','qualification',1,2),('random','qualification',3,6),
    ('fixed','cohort',10,20),('random','cohort',30,60),
])
def test_nominal_preserves_exact_original_matrix_with_purpose_bound_sources(tmp_path,family,mode,sources,tasks):
    kwargs={'qualification':REF} if mode=='cohort' else {}
    plan=cli.nominal_plan(COMMIT,family,mode,'a'*32,runtime(),**kwargs)
    store=cli.EightWorkerNominalSession.create(tmp_path/'run',plan)
    assert (store.summary()['planned_sources'],store.summary()['task_unrun'])==(sources,tasks)
    names={row['scene_id'] for row in store.base['body']['sources']}
    expected=[row for row in matrix(family) if row['case_id'].rsplit('.',1)[0] in names]
    assert [{k:v for k,v in row.items() if k!='scene_id'} for row in store.base['body']['tasks']]==expected
    for sid in names:
        assert collector.planned_source_binding(store.base,sid,COMMIT)==(
            bounded.eight_worker_nominal_registry.source_capture_binding(store.base,sid))
    if family=='random':
        assert {row['scenario'] for row in store.base['body']['sources']}=={'negative_y','center_y','positive_y'}
    assert not store.summary()['nominal_qualification_passed']
    with pytest.raises(ValueError):cli.EightWorkerSession(store.root)
    with pytest.raises(ValueError):bounded.eight_worker_registry.initial_journal(store.base)


def test_legacy_prospective_cannot_create_random_and_nominal_does_not_create_obstacle():
    with pytest.raises(ValueError):old_scene.plan(COMMIT,'random')
    with pytest.raises(ValueError):cli.nominal_plan(COMMIT,'obstacle','qualification','a'*32,runtime())


@pytest.mark.parametrize('family',('fixed','random'))
def test_nominal_uses_original_per_backend_and_stratum_thresholds(family):
    registry=bounded.eight_worker_nominal_registry
    plan=registry.plan(COMMIT,family,'cohort','a'*32)
    journal=registry.initial_journal(plan)
    journal['corpus_id']='0'*64
    for source in journal['sources']:
        source.update(status='RECORDED',verdict=dict(passed=True,integrity_verified=True,
            input_binding=dict(acquisition_binding=registry.source_capture_binding(plan,source['scene_id']))))
    for task in journal['tasks']:
        task.update(status='RECORDED',verdict=dict(passed=task['repetition']!=1,
                    integrity_verified=True,controller_failure=False))
    summary=registry.summary(plan,journal)
    assert summary['prospective_suite_limits_met']
    assert all(row['successes']==(9 if family=='fixed' else 27) for row in summary['backends'].values())
    if family=='random':
        affected=[t for t in journal['tasks'] if t['backend']=='native']
        for t in affected:
            t['verdict']['passed']=t['scenario']!='negative_y' or t['repetition']>3
        status=registry.summary(plan,journal)
        assert status['backends']['native']['successes']==27 and not status['prospective_suite_limits_met']
