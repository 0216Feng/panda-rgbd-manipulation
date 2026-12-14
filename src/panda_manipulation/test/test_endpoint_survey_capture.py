from copy import deepcopy

import pytest
from panda_manipulation import endpoint_survey as survey
import check_endpoint_survey as capture


def fixture(monkeypatch):
    full=dict(passed=False,integrity_verified=True,task_terminal_verified=True,controller_failure=False,
        task_state='FAILED',original_capture_state='FAILED',metrics=dict(lift_delta_m=None,place_error_m=None,final_tilt_deg=None),
        errors=['original capture/task did not pass'])
    task=dict(failure_reason=survey.STOP,endpoint_survey_completed=True,endpoint_survey_reports=[])
    calls=[]
    monkeypatch.setattr(capture.reader,'grade_capture',lambda *a,**kw:(calls.append(kw) or deepcopy(full)))
    monkeypatch.setattr(capture.reader,'read',lambda path:dict(pipeline_result=deepcopy(task)))
    monkeypatch.setattr(capture.survey,'readback_errors',lambda task:[])
    return full,task,calls


def grade():
    return capture.grade_capture('unused','a'*40,{},expected_runtime={},scene_context={},return_code=1,placement_goal_xy=[.5,-.3])


def test_observation_completion_preserves_failed_full_task_and_requires_explicit_reader_admission(monkeypatch):
    full,_,calls=fixture(monkeypatch);value=grade()
    assert value['observation_verified'] and not value['manipulation_passed'] and not value['qualification']
    assert value['original_task_verdict']==full and full['passed'] is False
    assert calls[0]['allow_endpoint_survey'] is True
    assert calls[0]['allow_private_loaded'] is True and calls[0]['allow_open_reverse'] is True


@pytest.mark.parametrize('damage',['integrity','terminal','controller','task_pass','state','capture_state','reason','incomplete','metrics','readback'])
def test_observation_grader_does_not_relabel_missing_or_invalid_evidence(monkeypatch,damage):
    full,task,_=fixture(monkeypatch)
    if damage=='integrity':full['integrity_verified']=False
    elif damage=='terminal':full['task_terminal_verified']=False
    elif damage=='controller':full['controller_failure']=True
    elif damage=='task_pass':full['passed']=True
    elif damage=='state':full['task_state']='SUCCESS'
    elif damage=='capture_state':full['original_capture_state']='SUCCESS'
    elif damage=='reason':task['failure_reason']='actual failure'
    elif damage=='incomplete':task['endpoint_survey_completed']=False
    elif damage=='metrics':full['metrics']['lift_delta_m']=0.
    else:monkeypatch.setattr(capture.survey,'readback_errors',lambda task:['bad source/geometry evidence'])
    value=grade()
    assert not value['observation_verified'] and value['errors'] and not value['manipulation_passed']


@pytest.mark.parametrize('reports',[None,[None],[{}],[dict(candidate_id='id',inventory_index=0,attempts=[None])]])
def test_malformed_summary_rows_cannot_crash_or_be_classified_as_complete_observations(monkeypatch,reports):
    _,task,_=fixture(monkeypatch);task['endpoint_survey_reports']=reports
    value=grade()
    assert not value['observation_verified'] and value['errors']
