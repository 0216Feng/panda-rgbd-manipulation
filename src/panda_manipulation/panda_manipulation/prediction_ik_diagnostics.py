"""Read-only single-goal IK callback evidence, separate from Cartesian evidence."""
from . import prediction_diagnostics as cartesian

POLICY = 'single_goal_ik_validity_observation_v1'
SCOPE = 'single_goal_ik_validity_callback_only'
QUALITY_SERVICE = '/evaluate_open_grasp_margin_ik'
QUALITY_RESPONSE = 'private open-grasp IK margin validated; not executed'
QUALITY_MINIMUM = .01
COUNTS = ('validity_checks', 'bound_rejections', 'collision_rejections')
DETAILS = ('first_collision_body_a', 'first_collision_body_b', 'collision_details_error',
           'first_collision_joint_names', 'first_collision_joint_positions')


def observation(response):
    value = dict(policy=POLICY, scope=SCOPE, available=response.ik_diagnostics_available)
    for key in COUNTS + DETAILS:
        raw = getattr(response, 'ik_' + key)
        value[key] = list(raw) if key.endswith(('joint_names', 'joint_positions')) else raw
    return value


def quality_margin_record(response):
    if not response.valid:
        return None
    from .pick_plan_pipeline import normalized_joint_limit_margin
    joints=response.solution.joint_state
    names=list(joints.name)
    positions=list(joints.position)
    values=dict(zip(names,positions))
    arm=[values[name] for name in cartesian.ARM]
    return dict(joint_names=list(cartesian.ARM),positions=arm,
                margin=normalized_joint_limit_margin(cartesian.ARM,arm))


def quality_margin_errors(event):
    from math import isfinite
    from .pick_plan_pipeline import normalized_joint_limit_margin
    try:
        if (event['service']!=QUALITY_SERVICE or event['mode']!=0 or event['phase']!='READY_WORLD'
                or event['source_phase']!='APPROACH_WORLD' or event['executed'] is not False
                or event['request']['source_phase']!=event['source_phase']
                or event['request']['phase']!=event['phase'] or event['request']['mode']!=0):
            raise ValueError('reverse-grasp IK quality scope differs')
        row=event['grasp_ik_quality_margin']
        if event['source_acquisition_report']['valid'] is False:
            if row is not None:
                raise ValueError('failed quality IK invented an endpoint')
            return []
        if (event['service_reason']!=QUALITY_RESPONSE or row['joint_names']!=list(cartesian.ARM)
                or len(row['positions'])!=7 or any(type(q) not in (int,float) or not isfinite(q) for q in row['positions'])
                or row['margin']!=normalized_joint_limit_margin(row['joint_names'],row['positions'])
                or not QUALITY_MINIMUM<=row['margin']<=1.):
            raise ValueError('IK result does not satisfy original conservative margin')
        return []
    except (ValueError,KeyError,TypeError,AttributeError) as error:
        return ['private grasp IK quality: '+str(error)]


def errors(value, mode, audit=None):
    if not isinstance(value, dict) or value.get('policy') != POLICY or value.get('scope') != SCOPE:
        return ['private IK diagnostics: policy or scope differs']
    if audit is not None:
        expected = mode == 0 and (audit.get('valid') is True or audit.get('failure_stage') in ('ik','ik_consistency'))
        if value.get('available') is not expected:
            return ['private IK diagnostics: availability differs from actual solver stage']
    # Both callbacks use the same bounded validity observer; keep their mode labels distinct.
    normalized = dict(value, policy=cartesian.POLICY, scope=cartesian.SCOPE)
    mapped_mode = 1 if type(mode) is int and mode == 0 else -1
    return [error.replace('private Cartesian diagnostics:', 'private IK diagnostics:')
            for error in cartesian.errors(normalized, mapped_mode)]
