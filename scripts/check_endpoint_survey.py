#!/usr/bin/env python3
"""Read-only observation grading; never converts a failed physical task to success."""
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
import run_fixed_regression as reader
from panda_manipulation import endpoint_survey as survey,execution_profiles as profiles


def grade_capture(base,commit,snapshot,*,expected_runtime,scene_context,return_code,placement_goal_xy):
    base=Path(base)
    full=reader.grade_capture(base,'python',commit,snapshot,return_code=return_code,
        expected_runtime=expected_runtime,scene_context=scene_context,execution_profile=profiles.FULL_RESET,
        placement_goal_xy=placement_goal_xy,allow_open_reverse=True,allow_private_loaded=True,allow_endpoint_survey=True)
    errors=[];task={}
    try:
        task=reader.read(base/'result.json')['pipeline_result']
        errors.extend(survey.readback_errors(task))
        if full['integrity_verified'] is not True:errors.append('underlying source/world/runtime/cleanup integrity failed')
        if full['task_terminal_verified'] is not True:errors.append('original task terminal not verified')
        if full['controller_failure'] is not False:errors.append('controller failure observed')
        if (full['passed'] is not False or full['task_state']!='FAILED' or full['original_capture_state']!='FAILED'
                or task['failure_reason']!=survey.STOP or task['endpoint_survey_completed'] is not True):
            errors.append('complete observation must retain the original non-manipulating FAILED task')
        if any(value is not None for value in full['metrics'].values()):
            errors.append('read-only survey unexpectedly claims physical task metrics')
    except (OSError,ValueError,KeyError,TypeError,AttributeError) as error:errors.append('survey capture: '+str(error))
    if not isinstance(task,dict):task={}
    faces=[];reports=task.get('endpoint_survey_reports',[])
    if not isinstance(reports,list):
        errors.append('survey summary reports malformed');reports=[]
    for face in reports:
        if (not isinstance(face,dict) or not isinstance(face.get('attempts'),list)
                or any(not isinstance(a,dict) for a in face['attempts'])
                or 'candidate_id' not in face or 'inventory_index' not in face):
            errors.append('survey summary face malformed');continue
        faces.append(dict(candidate_id=face['candidate_id'],inventory_index=face['inventory_index'],
            attempts=len(face['attempts']),endpoint_valid=any(a.get('endpoint_valid') is True for a in face['attempts'])))
    return dict(observation_verified=not errors,observation_complete=task.get('endpoint_survey_completed') is True,
        manipulation_passed=False,qualification=False,stable_acceptance_completed=False,
        faces=faces,errors=errors,original_task_verdict=full)
