"""One fresh negative-Y source for the unchanged read-only V4 endpoint survey."""
from . import goal_scene_regression as parent
from .endpoint_survey import CONTACT_POLICY, contract

POLICY = 'python_negative_y_contact_endpoint_source_v1'
SCENE = 'obstacle.negative_y_barrier.01'


def plan(commit, run_id):
    cohort = parent.plan(commit, 'obstacle', 'qualification', run_id)
    source, = [row for row in cohort['body']['sources'] if row['scene_id'] == SCENE]
    return parent.envelope(dict(policy=POLICY, source_commit=commit, run_id=run_id,
        parent_plan=cohort, sources=[source], endpoint_survey_policy=CONTACT_POLICY,
        endpoint_survey_spec=contract(CONTACT_POLICY), qualification_input_allowed=False), 'plan_id')


def source_capture_binding(frozen, scene_id):
    body = frozen['body']
    if scene_id != SCENE or frozen != plan(body['source_commit'], body['run_id']):
        raise ValueError('negative-Y endpoint source declaration differs')
    return dict(parent.source_capture_binding(body['parent_plan'], scene_id),
        policy=POLICY, plan_id=frozen['plan_id'], mode='diagnostic', qualification_input_allowed=False,
        endpoint_survey_policy=CONTACT_POLICY, endpoint_survey_spec=contract(CONTACT_POLICY))
